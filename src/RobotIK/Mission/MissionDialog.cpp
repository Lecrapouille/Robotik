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
    if (robot.getSensors().findFirst<Microphone>() == nullptr ||
        robot.getActuators().findFirst<Speaker>() == nullptr)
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
    std::vector<std::string> const& goals = p_mission.planning().getOffered();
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
        m_conversation->hasUnread() || m_conversation->isWaitingForAnswer() ||
        m_busy)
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
    ObjectsByType const known = objects(p_mission);
    DescribeInput input{ .context = p_mission.getCellContext() };
    input.entities = m_entities;
    input.words = &m_words;
    input.objects = &known;
    input.planning = &p_mission.planning();
    input.domain = m_domain ? &*m_domain : nullptr;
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
    auto* voice = p_mission.team()
                      .requireRobot(m_robot)
                      .getActuators()
                      .findFirst<Speaker>();
    voice->say(Speaker::Sentence{ p_mission.team().time(),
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
    auto const* ear = std::as_const(p_mission.team())
                          .requireRobot(m_robot)
                          .getSensors()
                          .findFirst<Microphone>();
    std::span<Microphone::Heard const> const heard = ear->getHeard();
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
            m_speaker = sentence.speaker; // The robot answers that person.
        }
    }

    // --- One step of the exchange. --------------------------------------------
    ObjectsByType const known = objects(p_mission);
    Conversation::Step const next =
        m_conversation->update(describe(p_mission), known);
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
        say(p_mission, "ask_" + ask->param, ask->question, { ask->param });
    }
    else if (auto const* words = std::get_if<Conversation::Say>(&next))
    {
        say(p_mission, "say", words->text);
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
            say(p_mission, "refuse", launched.error());
            return;
        }
        launch(p_mission, launched.value());
    }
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
            if (!p_mission.getSpec().controller.behavior_tree.empty())
            {
                // The tree decides: it reads (memory tool_<skill>).
                p_mission.getBeliefs().remember("tool_" + p_launch.name, 1.0);
            }
            else
            {
                // The skill of that name, else the skill of that short
                // name on each robot that has it (left.Home, right.Home).
                std::vector<SkillId> ids;
                SkillScheduler& skills = p_mission.skills();
                if (SkillId const id = skills.find(p_launch.name);
                    id != NO_SKILL)
                {
                    ids.push_back(id);
                }
                else
                {
                    for (SkillId other = 0; other < skills.size(); ++other)
                    {
                        if (shortName(skills.description(other)) ==
                            p_launch.name)
                        {
                            ids.push_back(other);
                        }
                    }
                }
                if (ids.empty())
                {
                    say(p_mission,
                        "refuse",
                        "I have no skill '" + p_launch.name + "'.");
                    return;
                }
                for (SkillId const id : ids)
                {
                    (void)skills.request(id);
                    if (std::ranges::find(m_launched, id) == m_launched.end())
                    {
                        m_launched.push_back(id);
                    }
                }
            }
            say(p_mission, "acknowledge", m_spec.acknowledge);
            return;
        }
        case Launch::Kind::Achieve:
        {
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
