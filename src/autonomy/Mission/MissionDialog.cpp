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
#include "runtime/Common/Text.hpp"

#include <algorithm>
#include <cctype>
#include <functional>
#include <iterator>
#include <stdexcept>
#include <utility>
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
//! Turns a failure of the start into the load error of the dialog.
static void require(Result<void> const& p_result, std::string const& p_where)
{
    if (!p_result)
    {
        throw std::runtime_error(p_where + p_result.error());
    }
}

// -----------------------------------------------------------------------------
void MissionDialog::start(Mission& p_mission)
{
    bindRobot(p_mission.team());
    // What a person may ask is decided in C++, never in the scenario.
    bindDomain(p_mission);
    bindSkills(p_mission.skills());
    if (m_tools.countTools() == 0U)
    {
        throw std::runtime_error(
            "dialog: nothing a person may ask: give a skill a description "
            "(SkillSpec::description), offer a goal (PlanningDomain::offer) "
            "or bind a tool (MissionDialog::tools)");
    }
    bindValues(p_mission);
    openModel();
    Conversation::Settings settings;
    if (!m_spec.system.empty())
    {
        settings.system = m_spec.system;
    }
    m_conversation =
        std::make_unique<Conversation>(m_tools, *m_model, std::move(settings));
    // The skill Reply: the delay of the model, as a skill.
    m_think = p_mission.skills().add(
        SkillSpec{
            .name = std::string(REPLY_SKILL), .wait = false, .robot = m_robot },
        std::make_unique<ReplySkill>(m_thinking, m_model_error));
}

// -----------------------------------------------------------------------------
void MissionDialog::bindRobot(RobotTeam& p_team)
{
    m_robot = m_spec.robot;
    if (m_robot.empty())
    {
        if (p_team.robots().size() != 1U)
        {
            throw std::runtime_error("dialog: the world has several robots; "
                                     "name the one that talks (robot:)");
        }
        m_robot = p_team.robots().front()->getId();
    }
    Robot& robot = p_team.requireRobot(m_robot);
    m_microphone = robot.getSensors().findFirst<Microphone>();
    m_voice = robot.getActuators().findFirst<Speaker>();
    if (m_microphone == nullptr || m_voice == nullptr)
    {
        throw std::runtime_error("dialog: the robot '" + m_robot +
                                 "' needs a microphone and a speaker");
    }
}

//! The tool of the answer to "which one?".
static constexpr std::string_view CHOICE_TOOL = "choose";
//! The same when the robot does not know whether they fit: "I do not know" is
//! then no answer.
static constexpr std::string_view IDENTIFY_TOOL = "identify";

//! The objects of this question, among those by type. No type has this name:
//! PDDL has no space in a name.
static constexpr std::string_view CANDIDATE = "object asked about";

// -----------------------------------------------------------------------------
void MissionDialog::bindDomain(Mission const& p_mission)
{
    // Every goal offered, unless the role names those it serves. None when a
    // behavior tree or a GRAFCET drives the robots.
    std::vector<std::string> goals;
    if (hasGoals(p_mission.getSpec()))
    {
        goals = p_mission.planning().getOffered();
    }
    if (std::vector<Literal> const& serve = p_mission.getSpec().role.serve;
        !serve.empty())
    {
        goals.clear();
        for (Literal const& served : serve)
        {
            goals.push_back(served.atom.predicate);
        }
    }
    if (Knowledge const* const knowledge = p_mission.getKnowledge())
    {
        DomainSchema const& domain = knowledge->getSchema();
        require(bindGoals(m_tools, domain, goals), "dialog: ");
        require(bindFacts(m_tools, domain, p_mission.planning().getAsked()),
                "dialog: ");
        for (std::string_view const tool : { CHOICE_TOOL, IDENTIFY_TOOL })
        {
            m_tools.bindChoice(
                std::string(tool),
                "The person says which object the robot must take, among those "
                "it asked about.",
                { .name = "object",
                  .description = "The object the person means",
                  .kind = std::string(CANDIDATE) },
                tool == CHOICE_TOOL);
        }
    }
}

// -----------------------------------------------------------------------------
void MissionDialog::bindValues(Mission const& p_mission)
{
    ObjectsByType const known = objects(p_mission);
    for (Literal const& served : p_mission.getSpec().role.serve)
    {
        // (in ?cube box): the bin of this role is always the box.
        Knowledge const& knowledge = *p_mission.getKnowledge();
        std::string const& name = served.atom.predicate;
        std::vector<ParamSpec> const params =
            paramsOf(knowledge.getSchema().predicates.at(name));
        std::vector<std::string> const ids = knowledge.ids(served.atom.args);
        for (std::size_t i = 0U; i < params.size(); ++i)
        {
            if (!ids[i].starts_with('?'))
            {
                require(
                    m_tools.setConstant(std::string(GOAL_TOOL_PREFIX) + name,
                                        params[i].name,
                                        ids[i],
                                        known),
                    "mission.serve: " + toString(served) + ": ");
            }
        }
    }
    for (auto const& [tool, values] : m_spec.defaults)
    {
        std::string const goal = std::string(GOAL_TOOL_PREFIX) + tool;
        for (auto const& [param, value] : values)
        {
            require(m_tools.setFallback(
                        m_tools.findSpec(goal) == nullptr ? tool : goal,
                        param,
                        value,
                        known),
                    "dialog.defaults." + tool + ": ");
        }
    }
}

// -----------------------------------------------------------------------------
void MissionDialog::openModel()
{
    // The model of the logic (useModel), else the script, else the provider
    // the program offers (addLanguageModelProvider).
    if (m_model != nullptr)
    {
        return;
    }
    if (m_spec.llm.provider == SCRIPTED_PROVIDER)
    {
        m_model = std::make_unique<ScriptedLanguageModel>(m_spec.script);
        return;
    }
    Result<std::unique_ptr<LanguageModel>> opened =
        openLanguageModel(m_spec.llm);
    if (!opened)
    {
        throw std::runtime_error("dialog: " + opened.error());
    }
    m_model = opened.take();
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
        auto found = std::ranges::find_if(offers,
                                          [&tool](auto const& p_offer) noexcept
                                          { return p_offer.first == tool; });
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
            throw std::runtime_error("dialog: the skill '" + offer.skill +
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
bool MissionDialog::isTalking() const
{
    return m_conversation != nullptr &&
           (m_conversation->isThinking() || m_conversation->hasUnread() ||
            m_conversation->hasToSpeak() || !m_unsaid.empty() ||
            m_conversation->isWaitingForAnswer());
}

// -----------------------------------------------------------------------------
bool MissionDialog::isIdle(Mission const& p_mission) const
{
    Agenda const* const agenda = p_mission.getDiagnostics().agenda;
    if (m_conversation == nullptr || isTalking() ||
        (agenda != nullptr && agenda->isWorking()))
    {
        return false;
    }
    SkillScheduler const& skills = p_mission.skills();
    return std::ranges::none_of(m_launched,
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
           !m_conversation->hasUnread() && m_conversation->isWaitingForAnswer();
}

// -----------------------------------------------------------------------------
void MissionDialog::reset()
{
    m_launched.clear();
    m_unsaid.clear();
    m_heard = 0U;
    m_speaker.clear();
    m_asked_tool.clear();
    m_candidates.clear();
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
ObjectsByType MissionDialog::objects(Mission const& p_mission) const
{
    if (Knowledge const* const knowledge = p_mission.getKnowledge())
    {
        ObjectsByType result =
            objectsByType(knowledge->getSchema(), p_mission.getEntities());
        result[std::string(CANDIDATE)] = m_candidates;
        return result;
    }
    // No domain: each kind is its own type.
    ObjectsByType result;
    for (PlanningEntity const& entity : p_mission.getEntities())
    {
        if (!entity.kind.empty())
        {
            result[entity.kind].push_back(entity.id);
        }
    }
    return result;
}

// -----------------------------------------------------------------------------
std::vector<ToolSpec>
MissionDialog::getOfferedTools(Mission const& p_mission) const
{
    std::vector<ToolSpec> specs = m_tools.getSpecs(objects(p_mission));
    std::erase_if(specs, std::mem_fn(&ToolSpec::answers_only));
    return specs;
}

// -----------------------------------------------------------------------------
std::string MissionDialog::describe(Mission const& p_mission) const
{
    return robotik::describe({ .context = p_mission.getCellContext(),
                               .entities = p_mission.getEntities(),
                               .knowledge = p_mission.getKnowledge(),
                               .skills = &p_mission.skills(),
                               .planner = p_mission.getDiagnostics().planner });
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
    m_unsaid.push_back(Speaker::Sentence{ p_mission.team().time(),
                                          std::move(p_id),
                                          std::move(p_text),
                                          m_speaker,
                                          {},
                                          std::move(p_asks) });
    speak(p_mission);
}

// -----------------------------------------------------------------------------
void MissionDialog::speak(Mission& p_mission)
{
    if (m_unsaid.empty() || !m_voice->isFree())
    {
        return;
    }
    for (Speaker::Sentence& sentence : m_unsaid)
    {
        sentence.time = p_mission.team().time();
        m_voice->say(std::move(sentence));
    }
    m_unsaid.clear();
}

// -----------------------------------------------------------------------------
void MissionDialog::step(Mission& p_mission)
{
    speak(p_mission);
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
            m_conversation->tell("refuse", "I cannot: " + launched.error());
            return;
        }
        launch(p_mission, launched.value());
    }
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
void MissionDialog::launch(Mission& p_mission, Launch const& p_launch)
{
    switch (p_launch.kind)
    {
        case Launch::Kind::Say:
            say(p_mission, "say", p_launch.text);
            break;
        case Launch::Kind::Refuse:
            say(p_mission, "refuse", p_launch.text);
            break;
        case Launch::Kind::Skill:
            launchSkill(p_mission, p_launch.name);
            break;
        case Launch::Kind::Choose:
            say(p_mission,
                "acknowledge",
                p_mission.choose(p_launch.name)
                    ? m_spec.acknowledge
                    : "I do not need to know it any more.");
            break;
        case Launch::Kind::Learn:
            for (Literal const& fact : p_launch.goal.literals)
            {
                p_mission.learn({ fact.atom.predicate,
                                  fact.atom.args,
                                  m_speaker,
                                  p_mission.team().time() });
            }
            say(p_mission, "acknowledge", m_spec.acknowledge);
            break;
        case Launch::Kind::Achieve:
            launchGoal(p_mission, p_launch.goal);
            break;
    }
}

// -----------------------------------------------------------------------------
void MissionDialog::launchSkill(Mission& p_mission, std::string const& p_name)
{
    SkillScheduler const& skills = p_mission.skills();
    std::vector<SkillId> const ids = skillsNamed(skills, p_name);
    bool const urgent = std::ranges::any_of(
        ids, [&](SkillId p_id) { return skills.description(p_id).urgent; });
    if (urgent)
    {
        // Stop means stop, whatever drives the robot: not the next goal of
        // the agenda, nor the next tick of a tree that asks for its skills
        // again.
        p_mission.stop();
    }
    else if (!p_mission.getSpec().controller.behavior_tree.empty())
    {
        // Somebody wants something again after a stop: the tree starts from
        // its root. The tree decides: it reads (memory tool_<skill>).
        p_mission.resume();
        p_mission.getBeliefs().remember("tool_" + p_name, 1.0);
        say(p_mission, "acknowledge", m_spec.acknowledge);
        return;
    }
    else if (ids.empty())
    {
        say(p_mission, "refuse", "I have no skill '" + p_name + "'.");
        return;
    }
    request(p_mission, ids);
    say(p_mission, "acknowledge", m_spec.acknowledge);
}

// -----------------------------------------------------------------------------
void MissionDialog::launchGoal(Mission& p_mission, Goal const& p_goal)
{
    using OnBusy = DialogSpec::OnBusy;
    Agenda const* const agenda = p_mission.getDiagnostics().agenda;
    if (agenda == nullptr)
    {
        say(p_mission, "refuse", "I have no planner.");
        return;
    }
    bool const busy = agenda->isBusy();
    if (busy && m_spec.on_busy == OnBusy::Refuse)
    {
        say(p_mission, "busy", "I am busy; ask me again when I am done.");
        return;
    }
    if (busy && m_spec.on_busy == OnBusy::Replace)
    {
        p_mission.cancel();
    }
    if (agenda->isFull())
    {
        say(p_mission, "busy", "I have too much to do; ask me again later.");
        return;
    }
    if (Result<GoalId> const taken = p_mission.submit(p_goal, m_speaker);
        !taken)
    {
        m_conversation->tell("refuse", "I cannot: " + taken.error());
        return;
    }
    if (busy && m_spec.on_busy == OnBusy::Queue)
    {
        m_conversation->tell("queued", "I will do it next.");
        return;
    }
    say(p_mission, "acknowledge", m_spec.acknowledge);
}

// -----------------------------------------------------------------------------
void MissionDialog::ask(AskRule const& p_rule,
                        std::vector<std::string> const& p_known,
                        std::string const& p_speaker)
{
    m_asked_tool = std::string(FACT_TOOL_PREFIX) + p_rule.predicate;
    std::vector<ParamSpec> const& params =
        m_tools.findSpec(m_asked_tool)->params;
    ToolArgs args;
    for (std::size_t i = 0U; i < p_known.size(); ++i)
    {
        args[params[i].name] = p_known[i];
    }
    if (!p_speaker.empty())
    {
        m_speaker = p_speaker;
    }
    m_conversation->ask(m_asked_tool,
                        std::move(args),
                        params.back().name,
                        expand(p_rule.question, p_known),
                        m_speaker);
}

// -----------------------------------------------------------------------------
void MissionDialog::askWhich(std::string const& p_type,
                             std::vector<std::string> p_objects,
                             std::string const& p_speaker,
                             bool p_sure)
{
    m_candidates = std::move(p_objects);
    m_asked_tool = p_sure ? CHOICE_TOOL : IDENTIFY_TOOL;
    if (!p_speaker.empty())
    {
        m_speaker = p_speaker;
    }
    m_conversation->ask(m_asked_tool,
                        {},
                        m_tools.findSpec(m_asked_tool)->params.front().name,
                        (p_sure ? "Which " : "I cannot tell which ") + p_type +
                            (p_sure ? ": " : " you mean. Is it ") +
                            choiceOf(m_candidates) + "?",
                        m_speaker);
}

// -----------------------------------------------------------------------------
void MissionDialog::withdrawQuestion()
{
    if (m_conversation->withdraw(std::exchange(m_asked_tool, {})))
    {
        m_conversation->tell("withdrawn", "Never mind my question.");
    }
}

// -----------------------------------------------------------------------------
void MissionDialog::dropQuestion()
{
    m_conversation->drop();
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
        case PlanFailure::NoObject:
            return "I cannot do it: I do not know which object you mean.";
        case PlanFailure::NotNow:
            return "I cannot do it: I do not see things as you said.";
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

} // namespace robotik
