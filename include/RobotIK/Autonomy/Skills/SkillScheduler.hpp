// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file SkillScheduler.hpp
//! Chooses which requested skills may run now, then updates them. It checks
//! device use, priorities and conditions before each skill starts.
//!
//! A planner or a behavior tree answers "what should be done"; the scheduler
//! answers "what can be done now": it checks resources, priorities and
//! preconditions, waits, preempts, cancels and stops skills whose resources
//! fail. State is stored per skill in parallel arrays indexed by @ref
//! robotik::SkillId.
//!
//! @par Contract
//! - Promises: a resource is held by one running skill at most; a skill whose
//!   resource fails stops at once with @c ResourceLost. Each request gets its
//!   own ticket (@ref robotik::RunId); a skill has one run at a time, the
//!   other requests wait in a queue. A preemption stops all the holders it
//!   needs or none. A cancelled or preempted run keeps its resources while
//!   it is @c Stopping (up to @c stop_timeout); @c reset, @c cancelAll() and
//!   an urgent skill do not wait. A preempted run that may wait starts again
//!   later. While a skill is called, it is the writer of the resources
//!   (@ref robotik::WriterScope). @c changed is emitted at each change of
//!   state (waiting, running, stopping, finished).
//! - Expects: one @c update per step; skill names are unique.
//! - Errors: a duplicated name throws @c std::invalid_argument; a skill driving
//!   an unknown robot throws @c std::runtime_error.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/Resources.hpp"
#include "RobotIK/Common/Signal.hpp"
#include "RobotIK/Autonomy/Skills/CellSkill.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"

#include <concepts>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

//! Index of a skill in its @ref SkillScheduler.
using SkillId = std::uint32_t;
//! No skill (e.g. not found).
inline constexpr SkillId NO_SKILL = 0xFFFFFFFFU;

// ****************************************************************************
//! Ticket of one request: which skill, and which of its runs.
//!
//! Each request for a skill receives its own ticket. A caller reads and cancels
//! only the run named by that ticket. A tree, a plan and an interface button
//! can therefore share one skill safely. Ticket numbers continue across resets,
//! so an old ticket cannot refer to a new run.
//!
//! @code
//! robotik::RunId const run = skills.request(home);
//! skills.update(context);
//! if (skills.state(run) == robotik::SkillState::Succeeded) { ... }
//! @endcode
// ****************************************************************************
struct RunId
{
    //! Skill asked for, or @ref NO_SKILL.
    SkillId skill = NO_SKILL;
    //! Number of the request for this skill (1 for the first one).
    std::uint32_t generation = 0U;

    //! Two tickets are equal when they name the same run.
    friend bool operator==(RunId const&, RunId const&) = default;
};

//! No run (a ticket not yet asked for).
inline constexpr RunId NO_RUN{};

// ****************************************************************************
//! Life cycle of one skill run.
// ****************************************************************************
enum class SkillState : std::uint8_t
{
    Idle,      //!< Never requested since the last reset.
    Waiting,   //!< Requested, not started (busy resource or precondition).
    Running,   //!< Holding its resources, ticked every update.
    Stopping,  //!< Cancelled or preempted, still holding its resources until
               //!< @ref Skill::stopping says the hardware is safe.
    Succeeded, //!< Last run reached its goal.
    Failed,    //!< Last run failed (see @ref SkillReason).
    Cancelled, //!< Last run was cancelled or preempted.
};

// ****************************************************************************
//! Why a skill waits, failed or was cancelled.
// ****************************************************************************
enum class SkillReason : std::uint8_t
{
    None,         //!< Nothing to explain.
    Busy,         //!< A resource is held by another skill.
    Unavailable,  //!< A resource failed before the start.
    Precondition, //!< A precondition is false.
    ResourceLost, //!< A resource failed while running.
    Preempted,    //!< A higher priority skill took a resource.
    Cancelled,    //!< Explicit @ref SkillScheduler::cancel.
    Failed,       //!< The skill itself returned @ref Status::FAILURE.
    Queued,       //!< Another run of the same skill is in progress.
    Preempting,   //!< Waits for the skills it preempted to stop.
};

// ----------------------------------------------------------------------------
//! Names a state, for logs and the user interface.
//! @param p_state State to name.
//! @return For example "RUNNING".
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(SkillState p_state);

// ----------------------------------------------------------------------------
//! Names a reason, for logs and the user interface.
//! @param p_reason Reason to name.
//! @return For example "preempted".
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(SkillReason p_reason);

// ****************************************************************************
//! One phase of a skill run, for timelines and logs.
//!
//! A skill that waits, then runs, keeps the waiting phase: the next phase is a
//! new entry. A running phase is updated in place until it ends.
//!
//! @code
//! for (robotik::SkillRun const& run : scheduler.trace())
//!     std::cout << scheduler.name(run.skill) << ' ' <<
//!     robotik::toString(run.state)
//!               << " [" << run.start.value() << ", " << run.end.value() <<
//!               "]\n";
//! @endcode
// ****************************************************************************
struct SkillRun
{
    //! Skill of the phase.
    SkillId skill = NO_SKILL;
    //! State during the phase.
    SkillState state = SkillState::Waiting;
    //! Why it waits, failed or was cancelled.
    SkillReason reason = SkillReason::None;
    //! Resource behind @ref reason, or @ref NO_RESOURCE.
    ResourceId blocker = NO_RESOURCE;
    //! Time of the request (first update after it).
    Seconds start{};
    //! Time of the last update of this run.
    Seconds end{};
    //! True when the stop of the run reached @ref SkillSpec::stop_timeout
    //! and was forced.
    bool forced = false;
    //! What the skill said when it failed (@c reason @c Failed); empty
    //! otherwise.
    SkillFailure failure{};
};

//! Makes a skill for these entities; null when it cannot serve them.
using SkillMaker = std::function<std::unique_ptr<Skill>(Args)>;

// ****************************************************************************
//! How a run ended, kept to answer @ref SkillScheduler::state(RunId) const.
// ****************************************************************************
struct RunEnd
{
    //! Run of the skill.
    std::uint32_t generation = 0U;
    //! End state.
    SkillState state = SkillState::Idle;
    //! Why it ended so.
    SkillReason reason = SkillReason::None;
    //! What the skill said when it failed (@c reason @c Failed).
    SkillFailure failure{};
};

// ****************************************************************************
//! Owns robot skills and decides which requests may run.
//!
//! The scheduler handles requests from trees, plans and tests with the same
//! rules. A request waits if a needed device is busy or a start condition is
//! false. A higher-priority skill can stop a lower-priority one if it is @c
//! cancellable. A failed device stops its skills with @c ResourceLost. These
//! rules prevent conflicting use of a resource and stop skills when required
//! devices fail.
//!
//! Call @ref update once per step: it stops the lost runs, admits the
//! requests by priority, then ticks the running skills. A state change
//! emits @ref changed; @ref trace keeps the phases for timelines and
//! reports. The scheduler does not choose what to do next (the tree or the
//! plan does), and it does not retry a failed skill. Its state is stored in
//! arrays indexed by @ref SkillId, found once by name with @ref find.
//!
//! @code
//! robotik::SkillScheduler skills(robot.getResources());
//! auto const home = skills.add<robotik::HomeSkill>(
//!     { .name = "Home", .resources = { robot.getResources().require("arm") } });
//! skills.request(home);
//! while (running) {
//!     skills.update(context);   // admit, preempt, tick
//!     robot.step(dt);
//! }
//! @endcode
// ****************************************************************************
class SkillScheduler
{
public:

    //! Ends of runs kept per skill for @ref state, @ref reason and
    //! @ref failure of a ticket: a tree or a plan asks within a few ticks of
    //! the end; an older ticket answers @c Idle.
    static constexpr std::size_t KEPT_ENDS = 16U;

    //! @param p_resources Resources the skills reserve. It must outlive the
    //!   scheduler.
    explicit SkillScheduler(ResourceManager& p_resources);
    ~SkillScheduler();

    // -------------------------------------------------------------------------
    //! Registers a skill.
    //! @param p_description Name, resources, priority and preconditions.
    //! @param p_skill The skill, now owned by the scheduler.
    //! @return The id of the skill.
    //! @throws std::invalid_argument on a duplicated name, an unknown
    //!   resource, or more than @ref ResourceLease::CAPACITY resources
    //!   (duplicates are merged first, see @ref normalize).
    // -------------------------------------------------------------------------
    SkillId add(SkillSpec p_description, std::unique_ptr<Skill> p_skill);

    // -------------------------------------------------------------------------
    //! Registers a skill built in place.
    //! @tparam T Concrete skill type.
    //! @param p_description Name, resources, priority and preconditions.
    //! @param p_args Arguments of the constructor of @p T.
    //! @return The id of the skill.
    //! @throws std::invalid_argument on a duplicated name, an unknown
    //!   resource, or more than @ref ResourceLease::CAPACITY resources
    //!   (duplicates are merged first, see @ref normalize).
    // -------------------------------------------------------------------------
    template <std::derived_from<Skill> T, typename... Args>
    SkillId add(SkillSpec p_description, Args&&... p_args)
    {
        return add(std::move(p_description),
                   std::make_unique<T>(std::forward<Args>(p_args)...));
    }

    // -------------------------------------------------------------------------
    //! Registers one skill for every object, in place of one per object. The
    //! name says what it takes: @c "PickUp(?cup, ?place)" serves
    //! @c PickUp(espresso, table1). Nothing is made until somebody asks for
    //! it (@ref obtain), so a world of a hundred objects costs nothing.
    //!
    //! @code
    //! skills.add({ .name = "Grasp(?toy)", .resources = { gripper } },
    //!            [](robotik::Args p_args)
    //!            { return std::make_unique<robotik::GraspSkill>(p_args[0]); });
    //! @endcode
    //!
    //! @param p_description Same settings for every object; its name ends
    //!   with its variables, each one starting with @c ?. No description for
    //!   a person: bind a dialog tool instead, with typed arguments.
    //! @param p_maker Makes the skill of some entities, at a decision and
    //!   never in the control cycle.
    //! @throws std::invalid_argument on a duplicated name, or a name without
    //!   variables.
    // -------------------------------------------------------------------------
    void add(SkillSpec p_description, SkillMaker p_maker);

    // -------------------------------------------------------------------------
    //! Finds a skill by name, among those that exist.
    //! @param p_name Skill name.
    //! @return Its id, or @ref NO_SKILL.
    // -------------------------------------------------------------------------
    [[nodiscard]] SkillId find(std::string_view p_name) const;

    // -------------------------------------------------------------------------
    //! Finds a skill by name, and makes it when it is one of a skill that
    //! serves every object.
    //! @param p_name @c "Home", @c "PickUp(espresso, table1)".
    //! @return Its id, or @ref NO_SKILL.
    // -------------------------------------------------------------------------
    SkillId obtain(std::string_view p_name);

    // -------------------------------------------------------------------------
    //! @return The skills that serve every object, as they were added:
    //!   @c "PickUp(?cup, ?place)".
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<SkillSpec const> getTemplates() const
    {
        return m_templates;
    }

    // -------------------------------------------------------------------------
    //! @param p_name @c "PickUp(espresso, table1)".
    //! @return True when such a skill exists, or may be made.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool serves(std::string_view p_name) const;

    // -------------------------------------------------------------------------
    //! @return The number of skills.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t size() const
    {
        return m_skills.size();
    }

    // -------------------------------------------------------------------------
    //! Request one run and return its ticket. A skill runs one request at a
    //! time. Later requests wait in order, with state @c Waiting and reason @c
    //! Queued. Each becomes the active request after the previous run ends.
    //! @param p_id Skill to run.
    //! @return The ticket of this run.
    // -------------------------------------------------------------------------
    RunId request(SkillId p_id);

    // -------------------------------------------------------------------------
    //! Same, from the name of the skill: for a menu or a key of a plugin,
    //! where the skill may not be in the loaded scenario. In a loop, find
    //! the id once with @ref find.
    //! @code
    //! mission.skills().request("Home");   // nothing when there is no Home
    //! @endcode
    //! @param p_name Skill name.
    //! @return The ticket of this run, or @ref NO_RUN when no skill has
    //!   this name.
    // -------------------------------------------------------------------------
    RunId request(std::string_view p_name);

    // -------------------------------------------------------------------------
    //! Cancels one run: a queued run is removed at once (it ends
    //! @c Cancelled), the current run is cancelled at the next @ref update.
    //! No effect on a run that ended, nor on the other runs of the skill.
    //! @param p_run Ticket given by @ref request.
    // -------------------------------------------------------------------------
    void cancel(RunId p_run);

    // -------------------------------------------------------------------------
    //! Cancels every run of a skill, whoever asked for it (emergency button
    //! of the interface).
    //! @param p_id Skill to cancel.
    // -------------------------------------------------------------------------
    void cancelAll(SkillId p_id);

    //! Cancels every run of every skill at the next @ref update, at once:
    //! the running skills get @ref Skill::cancel but no @c Stopping phase
    //! (a new plan, an emergency).
    void cancelAll();

    // -------------------------------------------------------------------------
    //! Stops lost runs, admits requests by priority, ticks the runs.
    //! @param p_context Robot API and beliefs of this tick.
    // -------------------------------------------------------------------------
    void update(RobotContext& p_context);

    // -------------------------------------------------------------------------
    //! Same, for a cell: each skill gets the context of the robot it drives
    //! (@ref SkillSpec::robot; empty: the only robot), a skill of the cell
    //! (@ref CellSkill) gets @p p_cell.
    //! @param p_cell The cell: beliefs, time, robots, devices of the cell.
    //! @param p_contexts One context per robot of the cell.
    //! @throws std::runtime_error for a skill driving an unknown robot.
    //! @throws std::logic_error for a skill that names no robot in a cell
    //!   of several robots.
    // -------------------------------------------------------------------------
    void update(CellContext& p_cell, std::span<RobotContext> p_contexts);

    // -------------------------------------------------------------------------
    //! Forgets every run and releases every resource (episode reset).
    // -------------------------------------------------------------------------
    void reset();

    // -------------------------------------------------------------------------
    //! Emitted when a skill is requested (@c Waiting), starts (@c Running) or
    //! ends (@c Succeeded, @c Failed, @c Cancelled), with the skill and its
    //! new state. Not emitted by @ref reset. A slot must not call the
    //! scheduler back.
    //!
    //! @code
    //! skills.changed.connect([&](robotik::SkillId p_id, robotik::SkillState p_state) {
    //!     if (p_state == robotik::SkillState::Failed)
    //!         std::cerr << skills.name(p_id) << " failed\n";
    //! });
    //! @endcode
    // -------------------------------------------------------------------------
    Signal<SkillId, SkillState> changed;

    // --- Introspection ------------------------------------------------------

    // -------------------------------------------------------------------------
    //! @param p_id Skill id.
    //! @return Where the current or last run of the skill is (for the
    //!   interface; a caller reads its own run with @ref state(RunId) const).
    // -------------------------------------------------------------------------
    [[nodiscard]] SkillState state(SkillId p_id) const
    {
        return m_states[p_id];
    }

    // -------------------------------------------------------------------------
    //! @param p_run Ticket given by @ref request.
    //! @return Where this run is: @c Waiting while queued, its end state
    //!   once ended, @c Idle for a ticket this scheduler does not know
    //!   (given before the last @ref reset, or older than the last
    //!   @ref KEPT_ENDS ends of its skill).
    // -------------------------------------------------------------------------
    [[nodiscard]] SkillState state(RunId p_run) const;

    // -------------------------------------------------------------------------
    //! @param p_id Skill id.
    //! @return Why the skill waits, failed or was cancelled.
    // -------------------------------------------------------------------------
    [[nodiscard]] SkillReason reason(SkillId p_id) const
    {
        return m_reasons[p_id];
    }

    // -------------------------------------------------------------------------
    //! @param p_run Ticket given by @ref request.
    //! @return Why this run waits (@c Queued while queued), failed or was
    //!   cancelled.
    // -------------------------------------------------------------------------
    [[nodiscard]] SkillReason reason(RunId p_run) const;

    // -------------------------------------------------------------------------
    //! @param p_run Ticket given by @ref request.
    //! @return What the skill said when this run failed (reason
    //!   @c Failed): a code for the tree, words for a person. Empty for a
    //!   run that did not fail by itself (a lost resource says it with
    //!   @ref reason and @ref blocker), or that has not ended.
    // -------------------------------------------------------------------------
    [[nodiscard]] SkillFailure const& failure(RunId p_run) const;

    // -------------------------------------------------------------------------
    //! @param p_id Skill id.
    //! @return Resource behind @ref reason, or @ref NO_RESOURCE.
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceId blocker(SkillId p_id) const
    {
        return m_blockers[p_id];
    }

    // -------------------------------------------------------------------------
    //! @param p_id Skill id.
    //! @return False precondition behind @ref SkillReason::Precondition, or
    //!   null.
    // -------------------------------------------------------------------------
    [[nodiscard]] Precondition const* precondition(SkillId p_id) const;

    // -------------------------------------------------------------------------
    //! @param p_id Skill id.
    //! @return The description given to @ref add.
    // -------------------------------------------------------------------------
    [[nodiscard]] SkillSpec const& description(SkillId p_id) const
    {
        return m_descriptions[p_id];
    }

    // -------------------------------------------------------------------------
    //! @param p_id Skill id.
    //! @return The skill name.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& name(SkillId p_id) const
    {
        return m_descriptions[p_id].name;
    }

    // -------------------------------------------------------------------------
    //! @param p_id Skill id.
    //! @return The skill object.
    // -------------------------------------------------------------------------
    [[nodiscard]] Skill& skill(SkillId p_id) const
    {
        return *m_skills[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The resources the skills reserve: their names for a message.
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceManager const& getResources() const
    {
        return m_resources;
    }

    // -------------------------------------------------------------------------
    //! @return Chronological list of runs since the last @ref reset.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<SkillRun const> trace() const
    {
        return m_trace;
    }

private:

    //! @return The place in @ref m_templates of the skill that serves this
    //!   name, or their number.
    [[nodiscard]] std::size_t findTemplate(std::string_view p_name) const;
    //! Context of skill @p_id (during @ref update): its robot's, or the
    //! cell's for a skill of the cell.
    [[nodiscard]] CellContext& contextOf(SkillId p_id) const;
    //! Context of the robot skill @p_id drives (during @ref update).
    [[nodiscard]] RobotContext& robotContextOf(SkillId p_id) const;
    //! Ticks skill @p_id with its context.
    Status tickSkill(SkillId p_id);
    //! Calls @ref Skill::cancel of skill @p_id with its context.
    void cancelSkill(SkillId p_id);
    //! Calls @ref Skill::stopping of skill @p_id with its context.
    Status stoppingSkill(SkillId p_id);
    //! Starts a waiting skill whose resources and preconditions are met.
    void admit(SkillId p_id);
    //! Finds in @ref m_victims every holder that blocks @p_by, without
    //! stopping any. False, with @p_blocker set, when one of them cannot be
    //! preempted (higher priority, not cancellable, or outside the
    //! scheduler).
    bool victims(SkillId p_by, ResourceId& p_blocker);
    //! Ends a run, releases its resources and records the phase.
    void finish(SkillId p_id,
                SkillState p_state,
                SkillReason p_reason,
                Seconds p_now);
    //! Cancels a running skill (calls @ref Skill::cancel). With
    //! @p p_at_once, or when @ref Skill::stopping succeeds at once, the run
    //! ends now; else it is @c Stopping and keeps its resources.
    void stop(SkillId p_id,
              SkillState p_state,
              SkillReason p_reason,
              bool p_at_once);
    //! Asks a stopping skill if it is safe; ends the run when it is, or when
    //! its stop timeout is over.
    void stopping(SkillId p_id);
    //! Adds or updates the phase of @p_id in @ref m_trace.
    void record(SkillId p_id, Seconds p_now);
    //! Makes the first queued run of @p_id its current run (state Waiting).
    void dequeue(SkillId p_id);
    //! @return The end of run @p_run, or null when it did not end.
    [[nodiscard]] RunEnd const* ended(RunId p_run) const;
    //! Keeps the end of a run of @p_id, and forgets the oldest one beyond
    //! @ref KEPT_ENDS: a mission of hours does not grow its memory.
    void keepEnd(SkillId p_id, RunEnd p_end);

private:

    //! Resources the skills reserve.
    ResourceManager& m_resources;
    //! See @ref getTemplates.
    std::vector<SkillSpec> m_templates;
    //! How to make the skills of each template.
    std::vector<SkillMaker> m_makers;

    //! Skills, indexed by @ref SkillId.
    std::vector<std::unique_ptr<Skill>> m_skills;
    //! The same skill when it is a skill of the cell, else null.
    std::vector<CellSkill*> m_cell_skills;
    //! Description of each skill.
    std::vector<SkillSpec> m_descriptions;
    //! State of each skill.
    std::vector<SkillState> m_states;
    //! Reason of each state.
    std::vector<SkillReason> m_reasons;
    //! Resource behind each reason.
    std::vector<ResourceId> m_blockers;
    //! Index of the false precondition of each waiting skill.
    std::vector<std::uint8_t> m_preconditions;
    //! Cancel asked for each skill: 0 none, 1 with a Stopping phase, 2 at
    //! once.
    std::vector<std::uint8_t> m_cancels;
    //! End state of each stopping run.
    std::vector<SkillState> m_stop_states;
    //! End reason of each stopping run.
    std::vector<SkillReason> m_stop_reasons;
    //! Time each stopping run started to stop.
    std::vector<Seconds> m_stop_since;
    //! Request order of each skill, to admit equal priorities fairly.
    std::vector<std::uint64_t> m_orders;
    //! Index of the current phase of each skill in @ref m_trace, or -1.
    std::vector<std::int32_t> m_runs;
    //! Resources held by each running skill.
    std::vector<ResourceLease> m_leases;
    //! Generation of the current or last run of each skill.
    std::vector<std::uint32_t> m_generations;
    //! Generation of the last request of each skill (not reset).
    std::vector<std::uint32_t> m_requested;
    //! Queued runs of each skill, oldest first.
    std::vector<std::vector<std::uint32_t>> m_queued;
    //! Ended runs of each skill since the last reset, the last
    //! @ref KEPT_ENDS ones, oldest first.
    std::vector<std::vector<RunEnd>> m_ended;

    //! Contexts of the @ref update in progress.
    std::span<RobotContext> m_contexts;
    //! Context of the cell of the @ref update in progress.
    CellContext* m_cell = nullptr;
    //! Phases since the last reset.
    std::vector<SkillRun> m_trace;
    //! Skills to admit, sorted by priority then order.
    std::vector<SkillId> m_queue;
    //! A skill to preempt, and the resource it is preempted for.
    struct Victim
    {
        SkillId skill;       //!< Running skill to stop.
        ResourceId resource; //!< Resource wanted by the new skill.
    };
    //! Skills to preempt for the admission in progress.
    std::vector<Victim> m_victims;
    //! Next request order.
    std::uint64_t m_order = 0;
};

// ****************************************************************************
//! The name of a skill cut in two: @c PickUp and its arguments.
//!
//! @code
//! robotik::SkillCall const call = robotik::parseSkillCall("Pick(cup, box)");
//! // call.name == "Pick", call.args == { "cup", "box" }
//! @endcode
// ****************************************************************************
struct SkillCall
{
    std::string name{};              //!< Before the parenthesis.
    std::vector<std::string> args{}; //!< Between the commas, trimmed.
};

// ----------------------------------------------------------------------------
//! @param p_text Name of a skill, @c "Home" or @c "Pick(cup, box)".
//! @return Its parts.
// ----------------------------------------------------------------------------
[[nodiscard]] SkillCall parseSkillCall(std::string_view p_text);

} // namespace robotik
