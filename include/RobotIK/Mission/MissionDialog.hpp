// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MissionDialog.hpp
//! A person talks to the robot during a mission. What the microphone of the
//! robot hears goes to a @ref robotik::Conversation; its questions and
//! answers go to the speaker of the robot; a complete request starts a skill
//! or a goal of the planner.
//!
//! Why in the mission and not in a skill: a conversation lasts many steps,
//! while skills start and stop. A language model can take seconds to
//! answer, so the dialog asks it and reads the reply in a later step; the
//! robot goes on moving meanwhile. Why only beliefs: the same dialog must
//! work on a real robot, where nobody knows the truth.
//!
//! @par Contract
//! - Promises: the language model sees the beliefs only
//!   (@ref robotik::describe), never the truth. With the scripted model the
//!   same scenario and seed give the same run.
//! - Expects: a scenario with a @c dialog: section (@ref robotik::DialogSpec),
//!   a robot with a microphone and a speaker. What a person may ask is
//!   decided in C++, in @c ScenarioLogic::setup: every skill with a
//!   @ref robotik::SkillSpec::description, every goal the logic offers
//!   (@ref robotik::PlanningDomain::offer) and every tool it binds
//!   (@ref robotik::MissionDialog::tools). The scenario cannot hide one.
//! - Errors: nothing to offer, an offered predicate unknown to the domain or
//!   without a planner, a default of an unknown tool, argument or object, a
//!   skill and a tool with the same name, or a model that cannot be made (a
//!   provider the program does not offer, no key) throw
//!   @c std::runtime_error when the mission is built.
//! - The model: the one the logic gave (@ref robotik::MissionDialog::useModel),
//!   else the script for the provider @c scripted, else the provider the
//!   program offers (@ref robotik::openLanguageModel). A plugin does not
//!   choose the transport: the host links robotik-llm-http.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Dialog/Conversation.hpp"
#include "RobotIK/Autonomy/Dialog/LanguageModel.hpp"
#include "RobotIK/Autonomy/Dialog/Tools.hpp"
#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "RobotIK/Autonomy/Planning/PlannerSpec.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Common/Status.hpp"
#include "RobotIK/Mission/Agenda.hpp"
#include "RobotIK/Mission/MissionSpec.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace robotik
{

class Mission;
class Microphone;
class Speaker;

//! Name of the skill that runs while the language model thinks: its delay
//! shows in the timeline and the events, as the time of any skill.
inline constexpr std::string_view REPLY_SKILL = "Reply";

// ****************************************************************************
//! The conversation of a mission with the people around its robot.
//!
//! Why: a request said in words ("take the red cube") becomes a skill or a
//! goal only when all its arguments are known; this class runs the
//! @ref Conversation step by step with the clock of the mission.
//!
//! How: each step it reads the new sentences of the microphone, gives the
//! model the beliefs as text, says the questions, and starts what a tool
//! returns (@ref Launch): a skill (@ref SkillScheduler::request, or a memory
//! fact @c tool_<skill> for a behavior tree), a goal (@ref Mission::achieve),
//! or words.
//!
//! With a role (@ref RoleSpec) the requests go to the @ref Agenda of the
//! mission: the robot does them one after the other. When no plan reaches a
//! goal, it asks a person for what it misses (@ref PlanningDomain::ask), and
//! tells how the goal ends.
//!
//! Limits: one robot listens; one request at a time without a role
//! (@ref DialogSpec::on_busy).
//! A finished goal does not end the run: the robot waits for the next
//! request. A scenario with @c user: lines ends when the last one is done
//! (@ref isIdle); else with @c stop_when or its timeout. With several
//! robots, a skill offered by its short name (@c Home) runs on each robot
//! that has it.
//!
//! @code
//! // A skill with a description is offered: the tool "home".
//! skills.add<HomeSkill>(robotik::SkillSpec{
//!     .name = "Home", .description = "Go back to the rest pose." });
//! // A goal of the domain: the tool "achieve_in".
//! p_mission.planning().offer("in");
//! // A business function, with its arguments.
//! p_mission.dialog().tools().bind("check_in", "Register a visitor.",
//!     [](std::string p_name) { return robotik::Launch::skill("CheckIn"); },
//!     robotik::Param{ .name = "name", .description = "Full name" });
//! @endcode
// ****************************************************************************
class MissionDialog: private compages::NotCopiable
{
    // The mission starts it once its logic is set up, then steps it.
    friend class Mission;
    friend class Supervisor;

public:

    //! How long the robot waits for the answer of a person while another one
    //! speaks to it.
    static constexpr Seconds OTHERS_WAIT{ 15.0 };

    // -------------------------------------------------------------------------
    //! @param p_spec The @c dialog: section of the scenario.
    // -------------------------------------------------------------------------
    explicit MissionDialog(DialogSpec p_spec);
    ~MissionDialog();

    // -------------------------------------------------------------------------
    //! @return The tools: bind the C++ ones in @c ScenarioLogic::setup.
    // -------------------------------------------------------------------------
    [[nodiscard]] DialogTools& tools()
    {
        return m_tools;
    }

    //! @copydoc tools()
    [[nodiscard]] DialogTools const& tools() const
    {
        return m_tools;
    }

    // -------------------------------------------------------------------------
    //! @return The person whose request is being answered, as the microphone
    //!   names them. A tool reads it to know for whom it works: the person
    //!   the robot looks at may be another one.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& getSpeaker() const
    {
        return m_speaker;
    }

    // -------------------------------------------------------------------------
    //! Gives the model to talk to, in place of the one of the spec: a model
    //! of the plugin itself (a test double, a model in the process). Not
    //! needed for an HTTP model: the dialog asks the provider the program
    //! offers. Call it in @c ScenarioLogic::setup.
    //! @param p_model The model; not null.
    // -------------------------------------------------------------------------
    void useModel(std::unique_ptr<LanguageModel> p_model);

    // -------------------------------------------------------------------------
    //! The beliefs as text, as the model reads them at this step.
    //! @param p_mission The mission of this dialog.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string describe(Mission const& p_mission) const;

    // -------------------------------------------------------------------------
    //! The tools offered to the person (every tool bound), as the model
    //! receives them
    //! (@c robotik-run @c --tools prints them).
    //! @param p_mission The mission of this dialog.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<ToolSpec>
    getOfferedTools(Mission const& p_mission) const;

    // -------------------------------------------------------------------------
    //! @return True while the model thinks: the skill @ref REPLY_SKILL runs,
    //!   and the world goes on (the time never stops for the model).
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isThinking() const;

    // -------------------------------------------------------------------------
    //! @return True while a model that runs outside the mission thinks (a
    //!   server, the network): its delay is wall time, whatever the clock of
    //!   the mission does. On a robot the clock is the wall clock, and there
    //!   is nothing to do. A simulation host that runs faster or slower than
    //!   the wall clock (robotik-run, a speed of the simulator) follows the
    //!   wall clock at x1 meanwhile: the run then shows the true delay of the
    //!   model, neither shorter nor longer. False for the scripted model,
    //!   which answers at once (a mock, as @c perception: @c truth).
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isThinkingInWallTime() const;

    // -------------------------------------------------------------------------
    //! @return False while the model loads (@ref LanguageModel::isReady). A
    //!   host waits for it before the first step, as a robot waits for its
    //!   model when it boots: the load is not part of the job.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isReady() const;

    // -------------------------------------------------------------------------
    //! @param p_mission The mission of this dialog.
    //! @return True when the robot has nothing in progress for a person: the
    //!   model does not think, no sentence waits, no question waits for its
    //!   reply, no goal and no skill of a request runs.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isIdle(Mission const& p_mission) const;

    // -------------------------------------------------------------------------
    //! @return True when the robot asked a question and waits for the reply
    //!   (the model does not think, every sentence heard is read).
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isWaitingForAnswer() const;

    // -------------------------------------------------------------------------
    //! @return The exchange with the model; null before the mission starts.
    // -------------------------------------------------------------------------
    [[nodiscard]] Conversation const* getConversation() const
    {
        return m_conversation.get();
    }

    // -------------------------------------------------------------------------
    //! @return The model; null before the mission starts.
    // -------------------------------------------------------------------------
    [[nodiscard]] LanguageModel const* getModel() const
    {
        return m_model.get();
    }

    // -------------------------------------------------------------------------
    //! @return The @c dialog: section.
    // -------------------------------------------------------------------------
    [[nodiscard]] DialogSpec const& getSpec() const
    {
        return m_spec;
    }

    // -------------------------------------------------------------------------
    //! @return The id of the robot that listens and speaks, known once the
    //!   mission started.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& getRobot() const
    {
        return m_robot;
    }

private:

    //! Binds the goal tools, chooses the model, starts the conversation.
    void start(Mission& p_mission);
    //! Reads, thinks, speaks, starts.
    void step(Mission& p_mission);
    //! Forgets the exchange (a new run).
    void reset();
    //! Binds a tool for each skill with a description.
    void bindSkills(SkillScheduler const& p_skills);
    //! A goal of a request ended.
    void ended(Mission& p_mission, Status p_status);
    //! A question the robot could ask to reach a goal.
    struct Question
    {
        std::size_t rule = 0U;          //!< Index in PlanningDomain::getAsked.
        std::vector<std::string> known; //!< Arguments known, as entity ids.
        std::string key{};              //!< "expected espresso".
    };

    //! Lists the questions about the objects of this goal, not asked yet:
    //! @ref nextQuestion then finds one worth asking.
    void prepareQuestions(Mission const& p_mission, AgendaGoal const& p_goal);
    //! Asks the first question whose answer would give a plan. A question no
    //! answer of which helps is not asked: a person is not disturbed for
    //! nothing.
    //! @return The key of the question asked; empty when none helps; nothing
    //!   while the planner searches.
    [[nodiscard]] std::optional<std::string>
    nextQuestion(Mission& p_mission, AgendaGoal const& p_goal);
    //! The beliefs of the robot if any answer to @p p_question came.
    [[nodiscard]] Beliefs suppose(Mission const& p_mission,
                                  Question const& p_question) const;
    //! A goal of the agenda ended: tells the person who asked for it.
    //! @param p_failure Why it is not reached; @c None when it is.
    //! @param p_sure The beliefs show that it is reached: a robot that
    //!   cannot see its work does not say that it is done.
    void concluded(AgendaGoal const& p_goal,
                   PlanFailure p_failure,
                   bool p_sure = false);
    //! Gives up the goal parked when no answer will come.
    void watchQuestion(Mission& p_mission);
    //! Goals offered that the role serves; all of them without @c serve.
    [[nodiscard]] static std::vector<std::string>
    servedGoals(Mission const& p_mission);
    //! Entity id of a PDDL object name (lower case).
    [[nodiscard]] std::string idOf(std::string const& p_name) const;
    //! Gives a request to the agenda.
    void enqueue(Mission& p_mission, Launch const& p_launch);
    //! Requests skills, and remembers that the dialog did.
    void request(Mission& p_mission, std::vector<SkillId> const& p_ids);
    //! Stops what drives the robot when the skill is an urgent one.
    //! @return False for another skill: nothing is done.
    [[nodiscard]] bool stop(Mission& p_mission, std::string const& p_skill);
    //! Starts what a tool returned.
    void launch(Mission& p_mission, Launch const& p_launch);
    //! The robot says words, to the person who asked.
    void say(Mission& p_mission, std::string p_id, std::string p_text,
             std::vector<std::string> p_asks = {});
    //! Objects the robot knows, by PDDL type.
    [[nodiscard]] ObjectsByType objects(Mission const& p_mission) const;

    DialogSpec m_spec;
    DialogTools m_tools;
    std::unique_ptr<LanguageModel> m_model;
    std::unique_ptr<Conversation> m_conversation;
    //! The planner of the scenario as written: restored by a reset.
    std::optional<PlannerSpec> m_start;
    //! The planner of the scenario, without goal: each request adds its own.
    std::optional<PlannerSpec> m_base;
    //! The planning domain, when the scenario has a planner.
    std::optional<DomainSchema> m_domain;
    //! Words by entity id.
    std::map<std::string, std::vector<std::string>, std::less<>> m_words;
    //! Skills a request started: the robot is idle when none runs.
    std::vector<SkillId> m_launched;
    //! Each entity id and its kind.
    std::vector<std::pair<std::string, std::string>> m_entities;
    //! The robot that listens and speaks.
    std::string m_robot;
    //! Devices owned by the robot and checked in start().
    Microphone const* m_microphone = nullptr;
    Speaker* m_voice = nullptr;
    //! Sentences of the microphone already read.
    std::size_t m_heard = 0U;
    //! Who asked the request in progress.
    std::string m_speaker;
    //! A goal of a request runs (without a role).
    bool m_busy = false;
    //! Questions not examined yet for the goal that failed.
    std::deque<Question> m_questions;
    //! Tool of the question of the robot that is open, or empty.
    std::string m_asked_tool;
    //! Goal that needs its answer.
    GoalId m_asked_for{};
    //! When the robot asked for a fact, on the clock of the mission.
    Seconds m_asked_at{};
    //! When the robot asked its last question, whoever it asked.
    Seconds m_waiting_since{};
    //! The skill Reply, added at the start.
    SkillId m_think{};
    //! The model thinks (what the skill Reply reads).
    bool m_thinking = false;
    //! Why the last request to the model failed; empty: it did not.
    std::string m_model_error;
};

} // namespace robotik
