// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Mission/MissionDialog.hpp"

#include "RobotIK/Autonomy/Dialog/Describe.hpp"
#include "RobotIK/Autonomy/Dialog/DomainTools.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"

#include <algorithm>
#include <cctype>
#include <iterator>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <variant>

namespace robotik
{

namespace
{

// ****************************************************************************
//! The skill Reply: runs while the language model thinks. The delay of the
//! model is then a skill like the others (timeline, events, execution
//! graph), and the world goes on meanwhile. It reserves nothing: the robot
//! may move while it thinks. It reads what the dialog wrote, never the
//! truth: whether the model thinks, and why its last request failed.
// ****************************************************************************
class ReplySkill final: public Skill
{
public:

    // -------------------------------------------------------------------------
    //! @param p_thinking True while the model thinks.
    //! @param p_error Why the last request failed; empty: it did not.
    // -------------------------------------------------------------------------
    ReplySkill(bool const& p_thinking, std::string const& p_error)
        : m_thinking(p_thinking), m_error(p_error)
    {
    }

    // -------------------------------------------------------------------------
    Status tick(RobotContext& /*p_context*/, Seconds /*p_dt*/) override
    {
        if (m_thinking)
        {
            return Status::RUNNING;
        }
        if (!m_error.empty())
        {
            return fail("model_error", m_error);
        }
        return Status::SUCCESS;
    }

private:

    bool const& m_thinking;
    std::string const& m_error;
};

} // namespace

// -----------------------------------------------------------------------------
//! The text of a file, or a load error naming it.
static std::string readText(std::filesystem::path const& p_file)
{
    std::ifstream in(p_file);
    if (!in)
    {
        throw std::runtime_error("dialog: cannot read '" + p_file.string() +
                                 "'");
    }
    std::ostringstream text;
    text << in.rdbuf();
    return text.str();
}

// -----------------------------------------------------------------------------
MissionDialog::MissionDialog(DialogSpec p_spec) : m_spec(std::move(p_spec)) {}

MissionDialog::~MissionDialog() = default;

// -----------------------------------------------------------------------------
void MissionDialog::useModel(std::unique_ptr<LanguageModel> p_model)
{
    if (p_model == nullptr)
    {
        throw std::logic_error("MissionDialog::useModel: null model");
    }
    if (m_conversation != nullptr)
    {
        throw std::logic_error("MissionDialog::useModel: the mission is "
                               "built; give the model in ScenarioLogic::setup");
    }
    m_model = std::move(p_model);
}

// -----------------------------------------------------------------------------
void MissionDialog::start(Mission& p_mission)
{
    MissionSpec const& spec = p_mission.getSpec();
    RobotTeam& team = p_mission.team();

    // --- The robot that listens and speaks. ---------------------------------
    m_robot = m_spec.robot;
    if (m_robot.empty())
    {
        if (team.robots().size() != 1U)
        {
            throw std::runtime_error("dialog: the world has several robots; "
                                     "name the one that talks (robot:)");
        }
        m_robot = team.robots().front()->getId();
    }
    Robot& robot = team.requireRobot(m_robot);
    m_microphone = robot.getSensors().findFirst<Microphone>();
    m_voice = robot.getActuators().findFirst<Speaker>();
    if (m_microphone == nullptr || m_voice == nullptr)
    {
        throw std::runtime_error("dialog: the robot '" + m_robot +
                                 "' needs a microphone and a speaker");
    }

    // --- What the robot knows of the world: ids, kinds, words. --------------
    for (PlanningEntity const& entity : p_mission.getEntities())
    {
        m_entities.emplace_back(entity.id, entity.kind);
        if (!entity.words.empty())
        {
            m_words[entity.id] = entity.words;
        }
    }

    // --- Goals made from the domain. -----------------------------------------
    if (spec.controller.planner)
    {
        m_start = *spec.controller.planner;
        m_base = *spec.controller.planner;
        m_base->goal.clear();
        m_base->goal_pddl.clear();
        std::string const text = readText(m_base->domain);
        Result<DomainSchema> schema = parseDomain(text);
        if (!schema)
        {
            throw std::runtime_error("dialog: " + schema.error());
        }
        m_domain = schema.take();
    }
    // --- What a person may ask: decided in C++, never in the scenario. -----
    std::vector<std::string> const goals =
        spec.role ? servedGoals(p_mission)
                  : p_mission.planning().getOffered();
    if (!goals.empty())
    {
        if (!m_domain)
        {
            throw std::runtime_error(
                "dialog: the scenario logic offers goals "
                "(PlanningDomain::offer) but the scenario has no planner "
                "(controller: planner:)");
        }
        Result<void> bound = bindGoals(m_tools, *m_domain, goals);
        if (!bound)
        {
            throw std::runtime_error("dialog: " + bound.error());
        }
    }
    if (spec.role)
    {
        // A fact is used by the next plans of the role.
        Result<void> const bound =
            bindFacts(m_tools, *m_domain, p_mission.planning().getAsked());
        if (!bound)
        {
            throw std::runtime_error("dialog: " + bound.error());
        }
    }
    bindSkills(p_mission.skills());
    if (m_tools.countTools() == 0U)
    {
        throw std::runtime_error(
            "dialog: nothing a person may ask: give a skill a description "
            "(SkillSpec::description), offer a goal (PlanningDomain::offer) "
            "or bind a tool (MissionDialog::tools)");
    }

    // --- Values never asked (defaults:). -------------------------------------
    ObjectsByType const known = objects(p_mission);
    for (Literal const& served :
         spec.role ? spec.role->serve : std::vector<Literal>{})
    {
        // (in ?cube box): the bin of this role is always the box.
        std::vector<ParamSpec> const params =
            paramsOf(m_domain->predicates.at(served.atom.predicate));
        for (std::size_t i = 0U; i < params.size(); ++i)
        {
            std::string const& arg = served.atom.args[i];
            if (arg.starts_with('?'))
            {
                continue;
            }
            Result<void> const set = m_tools.setConstant(
                std::string(GOAL_TOOL_PREFIX) + served.atom.predicate,
                params[i].name,
                idOf(arg),
                known);
            if (!set)
            {
                throw std::runtime_error("mission.serve: " + toString(served) +
                                         ": " + set.error());
            }
        }
    }
    for (auto const& [tool, values] : m_spec.defaults)
    {
        std::string name = std::string(GOAL_TOOL_PREFIX) + tool;
        if (m_tools.findSpec(name) == nullptr)
        {
            name = tool;
        }
        for (auto const& [param, value] : values)
        {
            Result<void> const set =
                m_tools.setFallback(name, param, value, known);
            if (!set)
            {
                throw std::runtime_error("dialog.defaults." + tool + ": " +
                                         set.error());
            }
        }
    }

    // --- The model. ----------------------------------------------------------
    // The model of the logic (useModel), else the script, else the
    // provider the program offers (addLanguageModelProvider).
    if (m_model == nullptr)
    {
        if (m_spec.llm.provider == SCRIPTED_PROVIDER)
        {
            m_model = std::make_unique<ScriptedLanguageModel>(m_spec.script);
        }
        else
        {
            Result<std::unique_ptr<LanguageModel>> opened =
                openLanguageModel(m_spec.llm);
            if (!opened)
            {
                throw std::runtime_error("dialog: " + opened.error());
            }
            m_model = opened.take();
        }
    }

    Conversation::Settings settings;
    if (!m_spec.system.empty())
    {
        settings.system = m_spec.system;
    }
    m_conversation =
        std::make_unique<Conversation>(m_tools, *m_model, std::move(settings));

    // --- The skill Reply: the delay of the model, as a skill. ---------------
    m_think = p_mission.skills().add(
        SkillSpec{ .name = std::string(REPLY_SKILL),
                   .wait = false,
                   .robot = m_robot },
        std::make_unique<ReplySkill>(m_thinking, m_model_error));
}

// -----------------------------------------------------------------------------
std::string MissionDialog::idOf(std::string const& p_name) const
{
    for (auto const& [id, kind] : m_entities)
    {
        if (!kind.empty() && lowerCase(id) == p_name)
        {
            return id;
        }
    }
    return p_name;
}

// -----------------------------------------------------------------------------
//! The name of a skill without the robot that drives it: @c Home for
//! @c left.Home.
static std::string_view shortName(SkillSpec const& p_spec)
{
    std::string_view name = p_spec.name;
    if (!p_spec.robot.empty() && name.size() > p_spec.robot.size() &&
        name.starts_with(p_spec.robot) && name[p_spec.robot.size()] == '.')
    {
        name.remove_prefix(p_spec.robot.size() + 1U);
    }
    return name;
}

// -----------------------------------------------------------------------------
//! The name a model calls for a skill: @c home for @c Home, or empty when
//! the name holds a sign a tool name cannot hold (@c Transit(red_cube)).
static std::string toolName(std::string_view p_skill)
{
    std::string name;
    for (char const c : p_skill)
    {
        auto const u = static_cast<unsigned char>(c);
        if (std::isalnum(u) == 0 && c != '_')
        {
            return {};
        }
        name += static_cast<char>(std::tolower(u));
    }
    return name;
}

// -----------------------------------------------------------------------------
void MissionDialog::bindSkills(SkillScheduler const& p_skills)
{
    // One tool per short name: with several robots, "home" runs Home on
    // each robot that has it (MissionDialog::launch).
    struct Offer
    {
        std::string skill;
        std::string description;
        std::vector<std::string> keywords;
    };
    std::vector<std::pair<std::string, Offer>> offers;
    for (SkillId id = 0; id < p_skills.size(); ++id)
    {
        SkillSpec const& spec = p_skills.description(id);
        if (spec.description.empty())
        {
            if (!spec.keywords.empty())
            {
                throw std::logic_error("SkillSpec: the skill '" + spec.name +
                                       "' has keywords but no description");
            }
            continue;
        }
        std::string_view const skill = shortName(spec);
        std::string const tool = toolName(skill);
        if (tool.empty())
        {
            throw std::logic_error(
                "SkillSpec: the skill '" + spec.name +
                "' has a description, but a person cannot ask for a skill "
                "whose name holds arguments: bind a tool instead");
        }
        auto found = std::ranges::find_if(
            offers, [&tool](auto const& p_offer) noexcept { return p_offer.first == tool; });
        if (found == offers.end())
        {
            offers.emplace_back(
                tool, Offer{ std::string(skill), spec.description, {} });
            found = std::prev(offers.end());
        }
        for (std::string const& word : spec.keywords)
        {
            found->second.keywords.push_back(word);
        }
    }
    for (auto& [tool, offer] : offers)
    {
        if (m_tools.findSpec(tool) != nullptr)
        {
            throw std::runtime_error(
                "dialog: the skill '" + offer.skill +
                "' has a description and a tool '" + tool +
                "' is bound too: keep one of them");
        }
        m_tools.bind(tool,
                     offer.description,
                     [skill = offer.skill] { return Launch::skill(skill); });
        if (!offer.keywords.empty())
        {
            m_tools.keywords(tool, std::move(offer.keywords));
        }
    }
}

// -----------------------------------------------------------------------------
bool MissionDialog::isIdle(Mission const& p_mission) const
{
    if (m_conversation == nullptr || m_conversation->isThinking() ||
        m_conversation->hasUnread() || m_conversation->hasToSpeak() ||
        m_conversation->isWaitingForAnswer() || m_busy)
    {
        return false;
    }
    if (Agenda const* agenda = p_mission.getAgenda();
        agenda != nullptr && agenda->isWorking())
    {
        return false;
    }
    SkillScheduler const& skills = p_mission.skills();
    return std::ranges::none_of(
        m_launched,
        [&skills](SkillId p_id) noexcept
        {
            SkillState const state = skills.state(p_id);
            return state == SkillState::Waiting ||
                   state == SkillState::Running ||
                   state == SkillState::Stopping;
        });
}

// -----------------------------------------------------------------------------
bool MissionDialog::isWaitingForAnswer() const
{
    return m_conversation != nullptr && !m_conversation->isThinking() &&
           !m_conversation->hasUnread() &&
           m_conversation->isWaitingForAnswer();
}

// -----------------------------------------------------------------------------
void MissionDialog::reset()
{
    m_launched.clear();
    m_heard = 0U;
    m_speaker.clear();
    m_busy = false;
    m_questions.clear();
    m_asked_tool.clear();
    m_thinking = false;
    m_model_error.clear();
    if (m_conversation)
    {
        m_conversation->reset();
    }
}

// -----------------------------------------------------------------------------
bool MissionDialog::isThinking() const
{
    return m_conversation != nullptr && m_conversation->isThinking();
}

// -----------------------------------------------------------------------------
bool MissionDialog::isThinkingInWallTime() const
{
    return isThinking() && m_model != nullptr && !m_model->isInstant();
}

// -----------------------------------------------------------------------------
bool MissionDialog::isReady() const
{
    return m_model == nullptr || m_model->isReady();
}

// -----------------------------------------------------------------------------
ObjectsByType MissionDialog::objects(Mission const& /*p_mission*/) const
{
    if (!m_domain)
    {
        // No domain: each kind is its own type.
        ObjectsByType result;
        for (auto const& [id, kind] : m_entities)
        {
            if (!kind.empty())
            {
                result[kind].push_back(id);
            }
        }
        return result;
    }
    return objectsByType(*m_domain, m_entities);
}

// -----------------------------------------------------------------------------
std::vector<ToolSpec>
MissionDialog::getOfferedTools(Mission const& p_mission) const
{
    return m_tools.getSpecs(objects(p_mission));
}

// -----------------------------------------------------------------------------
std::string MissionDialog::describe(Mission const& p_mission) const
{
    DescribeInput input{ .context = p_mission.getCellContext() };
    input.entities = m_entities;
    input.words = &m_words;
    input.knowledge = p_mission.getKnowledge();
    input.skills = &p_mission.skills();
    input.planner = p_mission.planner();
    return robotik::describe(input);
}

// -----------------------------------------------------------------------------
void MissionDialog::say(Mission& p_mission,
                        std::string p_id,
                        std::string p_text,
                        std::vector<std::string> p_asks)
{
    if (p_text.empty())
    {
        return;
    }
    m_voice->say(Speaker::Sentence{ p_mission.team().time(),
                                    std::move(p_id),
                                    std::move(p_text),
                                    m_speaker,
                                    {},
                                    std::move(p_asks) });
}

// -----------------------------------------------------------------------------
void MissionDialog::step(Mission& p_mission)
{
    // --- New sentences of the microphone. ------------------------------------
    auto const heard = m_microphone->getHeard();
    if (heard.size() < m_heard)
    {
        m_heard = 0U; // The microphone restarted.
    }
    for (; m_heard < heard.size(); ++m_heard)
    {
        Microphone::Heard const& sentence = heard[m_heard];
        if (sentence.to.empty() || sentence.to == m_robot)
        {
            m_conversation->hear(sentence.speaker, sentence.text);
        }
    }

    // Somebody speaks while the robot waits for the answer of another person,
    // who may have left: it does not wait for ever.
    if (m_conversation->isWaitingForAnswer() && m_conversation->hasUnread() &&
        !m_conversation->isThinking() &&
        p_mission.team().time() - m_waiting_since > OTHERS_WAIT)
    {
        m_conversation->drop();
    }

    // --- One step of the exchange. --------------------------------------------
    ObjectsByType const known = objects(p_mission);
    Conversation::Step const next =
        m_conversation->update([&] { return describe(p_mission); }, known);
    // The robot answers the person of the request, whoever spoke last.
    if (!std::holds_alternative<Conversation::Idle>(next) &&
        !m_conversation->getSpeaker().empty())
    {
        m_speaker = m_conversation->getSpeaker();
    }
    // The model starts to think: the skill Reply runs until it answers.
    bool const thinking = m_conversation->isThinking();
    if (thinking && !m_thinking)
    {
        m_model_error.clear();
        p_mission.skills().request(m_think);
    }
    m_thinking = thinking;
    if (auto const* ask = std::get_if<Conversation::Ask>(&next))
    {
        m_waiting_since = p_mission.team().time();
        say(p_mission, "ask_" + ask->param, ask->question, { ask->param });
    }
    else if (auto const* words = std::get_if<Conversation::Say>(&next))
    {
        if (!words->to.empty())
        {
            m_speaker = words->to;
        }
        say(p_mission, words->code, words->text);
    }
    else if (auto const* stop = std::get_if<Conversation::GiveUp>(&next))
    {
        if (stop->code == "model_error")
        {
            m_model_error = stop->why; // Reply fails with it.
        }
        say(p_mission, stop->code, stop->why);
    }
    else if (auto const* call = std::get_if<Conversation::Call>(&next))
    {
        m_speaker = call->speaker;
        Result<Launch> launched =
            m_tools.call(call->tool, call->args, known, call->waived);
        if (!launched)
        {
            if (p_mission.getAgenda() != nullptr)
            {
                m_conversation->tell("refuse", "I cannot: " + launched.error());
            }
            else
            {
                say(p_mission, "refuse", launched.error());
            }
            watchQuestion(p_mission);
            return;
        }
        launch(p_mission, launched.value());
    }
    watchQuestion(p_mission);
}

// -----------------------------------------------------------------------------
//! The skill of that name, else the skill of that short name on each robot
//! that has it (left.Home, right.Home).
static std::vector<SkillId> skillsNamed(SkillScheduler const& p_skills,
                                        std::string const& p_name)
{
    if (SkillId const id = p_skills.find(p_name); id != NO_SKILL)
    {
        return { id };
    }
    std::vector<SkillId> ids;
    for (SkillId id = 0; id < p_skills.size(); ++id)
    {
        if (shortName(p_skills.description(id)) == p_name)
        {
            ids.push_back(id);
        }
    }
    return ids;
}

// -----------------------------------------------------------------------------
void MissionDialog::request(Mission& p_mission,
                            std::vector<SkillId> const& p_ids)
{
    for (SkillId const id : p_ids)
    {
        (void)p_mission.skills().request(id);
        if (std::ranges::find(m_launched, id) == m_launched.end())
        {
            m_launched.push_back(id);
        }
    }
}

// -----------------------------------------------------------------------------
bool MissionDialog::stop(Mission& p_mission, std::string const& p_skill)
{
    SkillScheduler const& skills = p_mission.skills();
    std::vector<SkillId> const ids = skillsNamed(skills, p_skill);
    if (std::ranges::none_of(ids,
                             [&skills](SkillId p_id)
                             { return skills.description(p_id).urgent; }))
    {
        return false;
    }
    // Stop means stop, whatever drives the robot: not the next goal of the
    // agenda, nor the next tick of a tree that asks for its skills again.
    if (Agenda* const agenda = p_mission.getAgenda())
    {
        agenda->stop();
    }
    else
    {
        p_mission.pauseController();
        m_busy = false;
    }
    request(p_mission, ids);
    return true;
}

// -----------------------------------------------------------------------------
void MissionDialog::launch(Mission& p_mission, Launch const& p_launch)
{
    switch (p_launch.kind)
    {
        case Launch::Kind::Say:
            say(p_mission, "say", p_launch.text);
            return;
        case Launch::Kind::Refuse:
            say(p_mission, "refuse", p_launch.text);
            return;
        case Launch::Kind::Skill:
        {
            if (stop(p_mission, p_launch.name))
            {
                say(p_mission, "acknowledge", m_spec.acknowledge);
                return;
            }
            if (!p_mission.getSpec().controller.behavior_tree.empty())
            {
                // Somebody wants something again after a stop: the tree
                // starts from its root.
                p_mission.resumeController();
                // The tree decides: it reads (memory tool_<skill>).
                p_mission.getBeliefs().remember("tool_" + p_launch.name, 1.0);
            }
            else
            {
                std::vector<SkillId> const ids =
                    skillsNamed(p_mission.skills(), p_launch.name);
                if (ids.empty())
                {
                    say(p_mission,
                        "refuse",
                        "I have no skill '" + p_launch.name + "'.");
                    return;
                }
                request(p_mission, ids);
            }
            say(p_mission, "acknowledge", m_spec.acknowledge);
            return;
        }
        case Launch::Kind::Learn:
            for (Literal const& fact : p_launch.goal)
            {
                p_mission.learn({ fact.atom.predicate,
                                  fact.atom.args,
                                  m_speaker,
                                  p_mission.team().time() });
            }
            say(p_mission, "acknowledge", m_spec.acknowledge);
            return;
        case Launch::Kind::Achieve:
        {
            if (p_mission.getAgenda() != nullptr)
            {
                enqueue(p_mission, p_launch);
                return;
            }
            if (!m_base)
            {
                say(p_mission, "refuse", "I have no planner.");
                return;
            }
            if (m_busy && m_spec.on_busy == DialogSpec::OnBusy::Refuse)
            {
                say(p_mission,
                    "busy",
                    "I am busy; ask me again when I am done.");
                return;
            }
            PlannerSpec goal = *m_base;
            goal.goal = p_launch.goal;
            goal.goal_pddl = p_launch.goal_pddl;
            p_mission.achieve(std::move(goal));
            m_busy = true;
            say(p_mission, "acknowledge", m_spec.acknowledge);
            return;
        }
    }
}

// -----------------------------------------------------------------------------
std::vector<std::string>
MissionDialog::servedGoals(Mission const& p_mission)
{
    std::vector<Literal> const& serve = p_mission.getSpec().role->serve;
    if (serve.empty())
    {
        return p_mission.planning().getOffered();
    }
    std::vector<std::string> goals;
    for (Literal const& served : serve)
    {
        goals.push_back(served.atom.predicate);
    }
    return goals;
}

// -----------------------------------------------------------------------------
void MissionDialog::enqueue(Mission& p_mission, Launch const& p_launch)
{
    Agenda& agenda = *p_mission.getAgenda();
    bool const busy = agenda.isBusy();
    if (busy && m_spec.on_busy == DialogSpec::OnBusy::Refuse)
    {
        say(p_mission, "busy", "I am busy; ask me again when I am done.");
        return;
    }
    if (busy && m_spec.on_busy == DialogSpec::OnBusy::Replace)
    {
        agenda.clear();
    }
    if (!agenda.add({ .goal = p_launch.goal,
                      .goal_pddl = p_launch.goal_pddl,
                      .speaker = m_speaker }))
    {
        say(p_mission, "busy", "I have too much to do; ask me again later.");
        return;
    }
    if (busy && m_spec.on_busy == DialogSpec::OnBusy::Queue)
    {
        m_conversation->tell("queued", "I will do it next.");
        return;
    }
    say(p_mission, "acknowledge", m_spec.acknowledge);
}

// -----------------------------------------------------------------------------
void MissionDialog::prepareQuestions(Mission const& p_mission,
                                     AgendaGoal const& p_goal)
{
    m_questions.clear();
    PlanExecutor const& executor = *p_mission.planner();
    std::vector<ObservedAtom> const observed =
        executor.observe(p_mission.getCellContext());
    // The objects of what is not done yet: no question about the others.
    std::vector<PlanningObject> concerned;
    for (Literal const& literal : p_goal.goal)
    {
        std::vector<PlanningObject> objects;
        for (std::string const& arg : literal.atom.args)
        {
            for (PlanningObject const& object : executor.objects())
            {
                if (object.name == lowerCase(arg))
                {
                    objects.push_back(object);
                }
            }
        }
        bool const done = std::ranges::any_of(
            observed,
            [&](ObservedAtom const& p_atom)
            {
                return p_atom.first.predicate == literal.atom.predicate &&
                       std::ranges::equal(p_atom.first.args,
                                          objects,
                                          {},
                                          {},
                                          &PlanningObject::id) &&
                       p_atom.second ==
                           (literal.positive ? Truth::True : Truth::False);
            });
        if (!done)
        {
            concerned.insert(concerned.end(), objects.begin(), objects.end());
        }
    }
    std::vector<AskRule> const& rules = p_mission.planning().getAsked();
    for (std::size_t r = 0U; r < rules.size(); ++r)
    {
        std::vector<std::string> const& types =
            m_domain->predicates.at(rules[r].predicate).types;
        // The first argument tells the question: one per object concerned.
        for (std::size_t first = 0U;
             first < (types.size() > 1U ? concerned.size() : 1U);
             ++first)
        {
            Question question{ r, {}, rules[r].predicate };
            for (std::size_t i = 0U; i + 1U < types.size(); ++i)
            {
                for (std::size_t k = i == 0U ? first : 0U;
                     k < (i == 0U ? first + 1U : concerned.size());
                     ++k)
                {
                    if (isA(*m_domain, concerned[k].type, types[i]) &&
                        std::ranges::find(question.known, concerned[k].id) ==
                            question.known.end())
                    {
                        question.known.push_back(concerned[k].id);
                        question.key += " " + concerned[k].id;
                        break;
                    }
                }
            }
            bool const complete = question.known.size() + 1U == types.size();
            bool const twice =
                std::ranges::find(p_goal.asked, question.key) !=
                    p_goal.asked.end() ||
                std::ranges::find(m_questions, question.key, &Question::key) !=
                    m_questions.end();
            if (complete && !twice)
            {
                m_questions.push_back(std::move(question));
            }
        }
    }
}

// -----------------------------------------------------------------------------
Beliefs MissionDialog::suppose(Mission const& p_mission,
                               Question const& p_question) const
{
    // Every answer at once: one search instead of one per place. When even
    // that gives no plan, no answer alone does.
    AskRule const& rule = p_mission.planning().getAsked()[p_question.rule];
    std::string const& type =
        m_domain->predicates.at(rule.predicate).types.back();
    Beliefs supposed = p_mission.getBeliefs();
    ObjectsByType const known = objects(p_mission);
    auto const values = known.find(type);
    if (values == known.end())
    {
        return supposed;
    }
    for (std::string const& value : values->second)
    {
        std::vector<std::string> args = p_question.known;
        args.push_back(value);
        supposed.suppose({ rule.predicate, args });
        if (rule.revise)
        {
            rule.revise(supposed, args);
        }
    }
    return supposed;
}

// -----------------------------------------------------------------------------
std::optional<std::string> MissionDialog::nextQuestion(Mission& p_mission,
                                                       AgendaGoal const& p_goal)
{
    PlanExecutor& planner = *p_mission.planner();
    CellContext const& now = p_mission.getCellContext();
    while (!m_questions.empty())
    {
        if (!planner.isProbing())
        {
            Beliefs supposed = suppose(p_mission, m_questions.front());
            planner.probe(CellContext{ .beliefs = supposed,
                                       .time = now.time,
                                       .dt = now.dt,
                                       .team = now.team,
                                       .devices = now.devices,
                                       .id = now.id,
                                       .time_of_day = now.time_of_day,
                                       .belief_frame = now.belief_frame });
        }
        std::optional<bool> const helps = planner.getProbe(now);
        if (!helps)
        {
            return std::nullopt;
        }
        Question const question = std::move(m_questions.front());
        m_questions.pop_front();
        if (!*helps)
        {
            continue;
        }
        AskRule const& rule = p_mission.planning().getAsked()[question.rule];
        std::vector<ParamSpec> const params =
            paramsOf(m_domain->predicates.at(rule.predicate));
        ToolArgs args;
        for (std::size_t i = 0U; i < question.known.size(); ++i)
        {
            args[params[i].name] = question.known[i];
        }
        if (!p_goal.speaker.empty())
        {
            m_speaker = p_goal.speaker;
        }
        m_conversation->ask(std::string(FACT_TOOL_PREFIX) + rule.predicate,
                            std::move(args),
                            params.back().name,
                            expand(rule.question, question.known),
                            m_speaker);
        m_asked_at = p_mission.team().time();
        m_asked_tool = std::string(FACT_TOOL_PREFIX) + rule.predicate;
        m_asked_for = p_goal.id;
        m_questions.clear();
        return question.key;
    }
    return std::string();
}

// -----------------------------------------------------------------------------
//! What the robot says of a goal it did not reach: the person must know
//! whether to help, to wait or to call somebody.
static char const* excuse(PlanFailure p_failure)
{
    switch (p_failure)
    {
        case PlanFailure::NoPlan:
            return "I cannot do it: I see no way to do it.";
        case PlanFailure::GaveUp:
            return "I could not do it: I did not find how in time.";
        case PlanFailure::BadSetup:
            return "I cannot do it: there is a mistake in my program.";
        case PlanFailure::Unstable:
            return "I could not do it: things change too fast around me.";
        case PlanFailure::None:
        case PlanFailure::Step:
            break;
    }
    return "I could not do it: something went wrong.";
}

// -----------------------------------------------------------------------------
void MissionDialog::concluded(AgendaGoal const& p_goal,
                              PlanFailure p_failure,
                              bool p_sure)
{
    bool const reached = p_failure == PlanFailure::None;
    // Nobody asked for the rest, nor for what the robot keeps true.
    if (p_goal.origin == AgendaGoal::Origin::Rest ||
        p_goal.origin == AgendaGoal::Origin::Keep ||
        (reached && !m_spec.narrate))
    {
        return;
    }
    // A failure is always told: a person does not wait for a robot that gave
    // up.
    m_conversation->tell(reached ? "done" : "failed",
                         p_sure    ? "It is done."
                         : reached ? "I did it, but I cannot see the result."
                                   : excuse(p_failure),
                         p_goal.speaker);
}

// -----------------------------------------------------------------------------
void MissionDialog::watchQuestion(Mission& p_mission)
{
    Agenda* agenda = p_mission.getAgenda();
    bool const waits = agenda != nullptr && agenda->isParked();
    if (!m_asked_tool.empty() &&
        (!waits || agenda->getCurrent()->id != m_asked_for))
    {
        // The goal is cancelled, replaced, or goes on without the answer:
        // nobody needs it any more.
        if (m_conversation->withdraw(m_asked_tool))
        {
            m_conversation->tell("withdrawn", "Never mind my question.");
        }
        m_asked_tool.clear();
    }
    if (!waits)
    {
        return;
    }
    bool const open =
        m_conversation->isThinking() || m_conversation->hasUnread() ||
        m_conversation->hasToSpeak() || m_conversation->isWaitingForAnswer();
    if (!open)
    {
        // The person does not know, or talked about something else: the
        // conversation said why it stops.
        agenda->end(false);
        return;
    }
    if (p_mission.team().time() - m_asked_at >
        p_mission.getSpec().role->patience)
    {
        AgendaGoal const goal = *agenda->getCurrent();
        m_conversation->drop();
        agenda->end(false);
        concluded(goal, PlanFailure::NoPlan);
    }
}

// -----------------------------------------------------------------------------
void MissionDialog::ended(Mission& p_mission, Status p_status)
{
    m_busy = false;
    if (!m_spec.narrate)
    {
        return;
    }
    if (p_status == Status::SUCCESS)
    {
        say(p_mission, "done", "Done.");
    }
    else
    {
        say(p_mission, "failed", "I could not do it.");
    }
}

} // namespace robotik
