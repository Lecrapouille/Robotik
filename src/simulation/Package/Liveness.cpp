// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/Liveness.hpp"

#include "RobotIK/Autonomy/Grafcet/GrafcetController.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

// Only this file and EventGraph.cpp of Package include TimedPetriNetEditor.
#include "PetriNet/Grafcet.hpp"
#include "PetriNet/GrafcetEngine.hpp"
#include "PetriNet/PetriNet.hpp"

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <unordered_map>

namespace robotik
{

//! Evolutions of the GRAFCET in one instant before it is called unstable.
static constexpr std::size_t MAX_EVOLUTIONS = 64U;
//! Free inputs whose values are all tried when looking for a blocking.
static constexpr std::size_t MAX_FREE = 12U;
//! Blockings kept in the report.
static constexpr std::size_t MAX_BLOCKINGS = 3U;

//! State of an action of a step, as one byte of a situation.
enum ActionState : std::uint8_t
{
    OFF = 0,     //!< The step is not active.
    WAITING = 1, //!< Requested: waits for its resources.
    RUNNING = 2, //!< Holds its resources.
    DONE = 3,    //!< Succeeded; the step is still active.
};

//! What an input of a receptivity reads.
enum class InputKind : std::uint8_t
{
    Done,    //!< done(S): an action of S succeeded.
    Running, //!< running(S): an action of S waits or runs.
    Failed,  //!< failed(S): never, the check assumes success.
    Free,    //!< an operator input or an observer: any value.
};

namespace
{

//! One step of one graph.
struct Step
{
    std::size_t graph = 0U;
    std::size_t id = 0U;
    std::string name; //!< "Robot:X2 (Wait M2)"
    bool initial = false;
    //! Actions of the step, as indexes in Model::actions.
    std::vector<std::size_t> actions;
};

//! One transition of one graph.
struct Transition
{
    std::string name; //!< "Robot T3 (done(Load))"
    std::string code; //!< The receptivity.
    std::vector<std::size_t> up;
    std::vector<std::size_t> down;
    tpne::Receptivity receptivity;
    //! Index of a free input standing for a receptivity with a time or an
    //! edge, or none.
    std::optional<std::size_t> pseudo;
};

//! One action of a step: a skill.
struct Action
{
    std::size_t step = 0U;
    std::string skill;
    std::vector<ResourceRequirement> needs;
};

//! What an input reads.
struct Input
{
    InputKind kind = InputKind::Free;
    std::string skill;
    std::size_t free = 0U; //!< Index of the free input.
};

//! The GRAFCET as the check reads it.
struct Model
{
    std::vector<Step> steps;
    std::vector<Transition> transitions;
    std::vector<Action> actions;
    //! Places that the receptivities read: one net per graph, places only.
    std::vector<tpne::Net> mirrors;
    std::map<std::pair<std::size_t, std::size_t>, std::size_t> step_of;
    //! Values of the inputs read by the receptivities; the map keeps the
    //! addresses the receptivities hold.
    std::map<std::string, int> values;
    std::map<std::string, Input> inputs;
    std::vector<std::string> free_names;
};

// ****************************************************************************
//! Gives the receptivities the steps and the inputs of the model.
// ****************************************************************************
class Literals final: public tpne::Receptivity::Resolver
{
public:

    // -----------------------------------------------------------------------------
    explicit Literals(Model& p_model) : m_model(p_model) {}

    // -----------------------------------------------------------------------------
    int const* input(std::string const& p_name) override
    {
        return &m_model.values.emplace(p_name, 0).first->second;
    }

    // -----------------------------------------------------------------------------
    tpne::Place const* step(std::string const& p_graph, size_t p_id) override
    {
        for (std::size_t g = 0U; g < m_model.mirrors.size(); ++g)
        {
            bool const own = p_graph.empty() && g == graph;
            if (own || (!p_graph.empty() && m_model.mirrors[g].name == p_graph))
            {
                return m_model.mirrors[g].findPlace(p_id);
            }
        }
        return nullptr;
    }

    //! Graph of the receptivity compiled now.
    std::size_t graph = 0U;

private:

    Model& m_model;
};

//! A situation: the steps (0 or 1), the actions (ActionState), the free
//! inputs (0 or 1), one byte each.
using Situation = std::string;

} // namespace

// -----------------------------------------------------------------------------
//! The skill named in "done(S)", or empty when @p p_name is not @p p_word(…).
static std::string argumentOf(std::string const& p_name,
                              std::string_view p_word)
{
    if (p_name.size() > p_word.size() + 2U && p_name.starts_with(p_word) &&
        p_name[p_word.size()] == '(' && p_name.back() == ')')
    {
        return p_name.substr(p_word.size() + 1U,
                             p_name.size() - p_word.size() - 2U);
    }
    return {};
}

// -----------------------------------------------------------------------------
//! Reads the graphs of the controller and the resources of their skills.
static Result<void> buildModel(SimulatedMission const& p_mission,
                               GrafcetController const& p_grafcet,
                               Model& p_model)
{
    std::vector<tpne::Net> const& graphs = p_grafcet.graphs();
    SkillScheduler const& skills = p_mission.skills();

    // The steps: each place of each GRAFCET, with the skills it runs and the
    // resources they take.
    p_model.mirrors.reserve(graphs.size()); // the receptivities keep addresses
    for (std::size_t g = 0U; g < graphs.size(); ++g)
    {
        tpne::Net const& net = graphs[g];
        std::vector<size_t> const& initial =
            p_grafcet.engine().initialMarking(net);
        tpne::Net& mirror = p_model.mirrors.emplace_back();
        mirror.name = net.name;
        for (std::size_t p = 0U; p < net.places().size(); ++p)
        {
            tpne::Place const& place = net.places()[p];
            mirror.addPlace(place.id, place.caption, 0U);
            Step step{ g,
                       place.id,
                       net.name + ":X" + std::to_string(place.id) + " (" +
                           place.caption + ")",
                       p < initial.size() && initial[p] > 0U,
                       {} };
            for (tpne::Action const& action : place.actions)
            {
                SkillId const id = skills.find(action.name);
                if (id == NO_SKILL)
                {
                    return failure(step.name + ": " + action.name +
                                   " is not a skill");
                }
                step.actions.push_back(p_model.actions.size());
                SkillSpec const& spec = skills.description(id);
                p_model.actions.push_back(
                    { p_model.steps.size(), action.name, spec.resources });
            }
            p_model.step_of[{ g, place.id }] = p_model.steps.size();
            p_model.steps.push_back(std::move(step));
        }
    }

    // The transitions: the steps before, the steps after, and the condition.
    Literals literals(p_model);
    for (std::size_t g = 0U; g < graphs.size(); ++g)
    {
        literals.graph = g;
        for (tpne::Transition const& from : graphs[g].transitions())
        {
            Transition& t = p_model.transitions.emplace_back();
            t.name = graphs[g].name + " T" + std::to_string(from.id) + " (" +
                     from.caption + ")";
            t.code = from.caption;
            for (tpne::Arc const& arc : graphs[g].arcsIn(from))
            {
                t.up.push_back(p_model.step_of.at({ g, arc.from.id }));
            }
            for (tpne::Arc const& arc : graphs[g].arcsOut(from))
            {
                t.down.push_back(p_model.step_of.at({ g, arc.to.id }));
            }

            // A condition that this check cannot compute is a free input: it
            // may be true or false at any time.
            bool supported = true;
            if (!t.code.empty())
            {
                (void)tpne::Receptivity::translate(t.code, "C", supported);
            }
            if (!supported)
            {
                // A time (3s/X2) or an edge: may become true.
                t.pseudo = p_model.free_names.size();
                p_model.free_names.push_back(t.code);
                continue;
            }
            if (!t.receptivity.compile(t.code, literals))
            {
                return failure(t.name + ": " + t.receptivity.error());
            }
        }
    }

    // What each input reads.
    for (auto const& [name, value] : p_model.values)
    {
        Input input;
        std::string const done = argumentOf(name, "done");
        std::string const running = argumentOf(name, "running");
        std::string const failed = argumentOf(name, "failed");
        if (!done.empty())
        {
            input = { InputKind::Done, done };
        }
        else if (!running.empty())
        {
            input = { InputKind::Running, running };
        }
        else if (!failed.empty())
        {
            input = { InputKind::Failed, failed };
        }
        else
        {
            input.free = p_model.free_names.size();
            p_model.free_names.push_back(name);
        }
        p_model.inputs[name] = std::move(input);
    }
    return success();
}

// ****************************************************************************
//! Explores the situations of a model.
// ****************************************************************************
class Explorer
{
public:

    // -----------------------------------------------------------------------------
    explicit Explorer(Model& p_model) : m_model(p_model)
    {
        m_actions = m_model.steps.size();
        m_free = m_actions + m_model.actions.size();
        m_fired.assign(m_model.transitions.size(), false);
    }

    // -----------------------------------------------------------------------------
    //! The situation at the start, made stable.
    Situation start(std::map<std::string, int> const& p_inputs,
                    std::string& p_log)
    {
        Situation s(m_free + m_model.free_names.size(), '\0');
        for (std::size_t i = 0U; i < m_model.steps.size(); ++i)
        {
            if (m_model.steps[i].initial)
            {
                s[i] = 1;
                for (std::size_t const a : m_model.steps[i].actions)
                {
                    s[m_actions + a] = WAITING;
                }
            }
        }
        for (std::size_t k = 0U; k < m_model.free_names.size(); ++k)
        {
            auto const found = p_inputs.find(m_model.free_names[k]);
            s[m_free + k] =
                (found != p_inputs.end() && found->second != 0) ? 1 : 0;
        }
        evolve(s, p_log, true);
        return s;
    }

    // -----------------------------------------------------------------------------
    //! The situations one event away from @p p_s, with what happened.
    std::vector<std::pair<Situation, std::string>> next(Situation const& p_s)
    {
        std::vector<std::pair<Situation, std::string>> out;
        for (std::size_t a = 0U; a < m_model.actions.size(); ++a)
        {
            auto const state = static_cast<std::uint8_t>(p_s[m_actions + a]);
            if (state == WAITING && canAcquire(p_s, a))
            {
                Situation s = p_s;
                s[m_actions + a] = RUNNING;
                std::string log = m_model.actions[a].skill + " starts";
                evolve(s, log, true);
                out.emplace_back(std::move(s), std::move(log));
            }
            else if (state == RUNNING)
            {
                Situation s = p_s;
                s[m_actions + a] = DONE;
                std::string log = m_model.actions[a].skill + " succeeds";
                evolve(s, log, true);
                out.emplace_back(std::move(s), std::move(log));
            }
        }
        for (std::size_t k = 0U; k < m_model.free_names.size(); ++k)
        {
            Situation s = p_s;
            s[m_free + k] = p_s[m_free + k] != 0 ? 0 : 1;
            std::string log = m_model.free_names[k] + " = " +
                              std::to_string(static_cast<int>(s[m_free + k]));
            evolve(s, log, true);
            out.emplace_back(std::move(s), std::move(log));
        }
        return out;
    }

    // -----------------------------------------------------------------------------
    //! The steps that wait forever in @p p_s, or nothing when it is not a
    //! blocking.
    std::vector<std::string> blocked(Situation const& p_s)
    {
        for (std::size_t a = 0U; a < m_model.actions.size(); ++a)
        {
            auto const state = static_cast<std::uint8_t>(p_s[m_actions + a]);
            if (state == RUNNING || (state == WAITING && canAcquire(p_s, a)))
            {
                return {};
            }
        }
        std::size_t const free = m_model.free_names.size();
        if (free > MAX_FREE)
        {
            return {};
        }
        // No value of the free inputs lets a transition fire.
        for (std::size_t values = 0U; values < (std::size_t{ 1 } << free);
             ++values)
        {
            Situation s = p_s;
            for (std::size_t k = 0U; k < free; ++k)
            {
                s[m_free + k] = ((values >> k) & 1U) != 0U ? 1 : 0;
            }
            load(s);
            for (Transition const& t : m_model.transitions)
            {
                if (firable(s, t))
                {
                    return {};
                }
            }
        }
        std::vector<std::string> waits;
        for (Transition const& t : m_model.transitions)
        {
            for (std::size_t const up : t.up)
            {
                if (p_s[up] != 0)
                {
                    waits.push_back(m_model.steps[up].name.substr(
                                        0U, m_model.steps[up].name.find(':')) +
                                    " waits in " +
                                    m_model.steps[up].name.substr(
                                        m_model.steps[up].name.find(':') + 1U) +
                                    " for " + t.code);
                    break;
                }
            }
        }
        return waits;
    }

    // -----------------------------------------------------------------------------
    //! The transitions fired at least once, by index.
    [[nodiscard]] std::vector<bool> const& fired() const
    {
        return m_fired;
    }

private:

    // -----------------------------------------------------------------------------
    //! True when the resources of action @p p_a are free in @p p_s: every
    //! one at once, as ResourceManager::acquire.
    bool canAcquire(Situation const& p_s, std::size_t p_a) const
    {
        for (ResourceRequirement const& need : m_model.actions[p_a].needs)
        {
            for (std::size_t b = 0U; b < m_model.actions.size(); ++b)
            {
                if (b == p_a ||
                    static_cast<std::uint8_t>(p_s[m_actions + b]) != RUNNING)
                {
                    continue;
                }
                for (ResourceRequirement const& held : m_model.actions[b].needs)
                {
                    if (held.id == need.id &&
                        (held.access == Access::Exclusive ||
                         need.access == Access::Exclusive))
                    {
                        return false;
                    }
                }
            }
        }
        return true;
    }

    // -----------------------------------------------------------------------------
    //! Gives the receptivities the steps and inputs of @p p_s.
    void load(Situation const& p_s)
    {
        for (std::size_t i = 0U; i < m_model.steps.size(); ++i)
        {
            Step const& step = m_model.steps[i];
            m_model.mirrors[step.graph].findPlace(step.id)->tokens =
                p_s[i] != 0 ? 1U : 0U;
        }
        for (auto& [name, value] : m_model.values)
        {
            Input const& input = m_model.inputs.at(name);
            value = 0;
            if (input.kind == InputKind::Free)
            {
                value = p_s[m_free + input.free];
                continue;
            }
            for (std::size_t a = 0U; a < m_model.actions.size(); ++a)
            {
                auto const state =
                    static_cast<std::uint8_t>(p_s[m_actions + a]);
                if (m_model.actions[a].skill == input.skill &&
                    ((input.kind == InputKind::Done && state == DONE) ||
                     (input.kind == InputKind::Running &&
                      (state == WAITING || state == RUNNING))))
                {
                    value = 1;
                }
            }
        }
    }

    // -----------------------------------------------------------------------------
    //! True when @p p_t can fire in @p p_s (loaded with @ref load).
    bool firable(Situation const& p_s, Transition const& p_t) const
    {
        if (p_t.up.empty())
        {
            return false;
        }
        for (std::size_t const up : p_t.up)
        {
            if (p_s[up] == 0)
            {
                return false;
            }
        }
        if (p_t.pseudo)
        {
            return p_s[m_free + *p_t.pseudo] != 0;
        }
        return p_t.code.empty() || p_t.receptivity.evaluate();
    }

    // -----------------------------------------------------------------------------
    //! The GRAFCET rules: fire every firable transition together, until
    //! nothing fires. The actions of a step that ends stop (a running skill
    //! is cancelled and frees its resources), those of a step that starts
    //! are requested.
    void evolve(Situation& p_s, std::string& p_log, bool p_record)
    {
        for (std::size_t round = 0U; round < MAX_EVOLUTIONS; ++round)
        {
            load(p_s);
            std::vector<std::size_t> fire;
            for (std::size_t t = 0U; t < m_model.transitions.size(); ++t)
            {
                if (firable(p_s, m_model.transitions[t]))
                {
                    fire.push_back(t);
                }
            }
            if (fire.empty())
            {
                return;
            }
            Situation const before = p_s;
            for (std::size_t const t : fire)
            {
                for (std::size_t const up : m_model.transitions[t].up)
                {
                    p_s[up] = 0;
                }
            }
            for (std::size_t const t : fire)
            {
                for (std::size_t const down : m_model.transitions[t].down)
                {
                    p_s[down] = 1;
                }
                if (p_record)
                {
                    m_fired[t] = true;
                }
                p_log += ", " + m_model.transitions[t].name;
            }
            for (std::size_t i = 0U; i < m_model.steps.size(); ++i)
            {
                if (before[i] == p_s[i])
                {
                    continue;
                }
                for (std::size_t const a : m_model.steps[i].actions)
                {
                    p_s[m_actions + a] = p_s[i] != 0 ? WAITING : OFF;
                }
            }
        }
        p_log += ", unstable";
    }

    Model& m_model;
    //! Offsets of the actions and the free inputs in a situation.
    std::size_t m_actions = 0U;
    std::size_t m_free = 0U;
    std::vector<bool> m_fired;
};

// -----------------------------------------------------------------------------
Result<LivenessReport> checkLiveness(SimulatedMission const& p_mission,
                                     std::size_t p_limit)
{
    GrafcetController const* grafcet = p_mission.getDiagnostics().grafcet;
    if (grafcet == nullptr)
    {
        return failure("the scenario has no GRAFCET: nothing to check");
    }
    // Model and explorer on the heap: the receptivities keep the addresses
    // of the model.
    auto model = std::make_unique<Model>();
    ROBOTIK_TRY(buildModel(p_mission, *grafcet, *model));
    Explorer explorer(*model);

    std::map<std::string, int> inputs;
    if (p_mission.getSpec().controller.grafcet)
    {
        inputs = p_mission.getSpec().controller.grafcet->inputs;
    }

    LivenessReport report;
    report.free_inputs = model->free_names;

    // Breadth first: the first blockings met are the shortest.
    std::unordered_map<Situation, std::size_t> seen;
    std::vector<std::pair<std::size_t, std::string>> parent; // (index, event)
    std::deque<Situation> queue;
    std::string log = "start";
    Situation const first = explorer.start(inputs, log);
    seen.emplace(first, 0U);
    parent.emplace_back(0U, log);
    queue.push_back(first);
    std::size_t index = 0U;
    while (!queue.empty())
    {
        Situation const s = std::move(queue.front());
        queue.pop_front();
        std::size_t const current = seen.at(s);

        // Blocked here: walk back to the start for the story that leads to
        // it.
        if (report.blockings.size() < MAX_BLOCKINGS)
        {
            std::vector<std::string> waits = explorer.blocked(s);
            if (!waits.empty())
            {
                LivenessReport::Blocking blocking;
                blocking.waits = std::move(waits);
                for (std::size_t i = current;; i = parent[i].first)
                {
                    blocking.trace.insert(blocking.trace.begin(),
                                          parent[i].second);
                    if (i == 0U)
                    {
                        break;
                    }
                }
                report.blockings.push_back(std::move(blocking));
            }
        }

        // Every situation one event away that was not met yet.
        for (auto& [next, event] : explorer.next(s))
        {
            if (seen.contains(next))
            {
                continue;
            }
            if (seen.size() >= p_limit)
            {
                report.complete = false;
                break;
            }
            seen.emplace(next, ++index);
            parent.emplace_back(current, std::move(event));
            queue.push_back(std::move(next));
        }
        if (!report.complete)
        {
            break;
        }
    }

    // A transition that never fired is probably a mistake too.
    report.situations = seen.size();
    for (std::size_t t = 0U; t < model->transitions.size(); ++t)
    {
        if (!explorer.fired()[t])
        {
            report.never_fired.push_back(model->transitions[t].name);
        }
    }
    return report;
}

} // namespace robotik
