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
//! fail. Each skill has one entry, indexed by @ref robotik::SkillId, with its
//! current run.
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

#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Common/Signal.hpp"
#include "RobotIK/Robot/Resources.hpp"

#include <concepts>
#include <deque>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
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
    //! The skill on the other side: the one that holds @ref blocker while this
    //! one waits, or the one that preempted it. @ref NO_SKILL when nobody does,
    //! or when it is not a skill (a lease outside the scheduler).
    SkillId other = NO_SKILL;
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
using SkillMaker = std::function<std::unique_ptr<SkillBase>(Args)>;

// -----------------------------------------------------------------------------
//! Make a parameterized cell skill that finishes in one tick. Checking
//! whether the skill exists never calls the action. Its arguments are
//! copied when the scheduler creates the skill and live as long as it does.
//! @code
//! skills.add({ .name = "Go(?to)" }, instantAction([&place](Args p_args)
//! {
//!     place = p_args[0];
//!     return true;
//! }));
//! @endcode
//!
//! For what is really done when the call returns: write a fact, light a lamp,
//! send a message. An action that takes time on a robot (move, close a gripper)
//! needs a measure to know that it is over: implement Skill instead.
//!
//! Return a @c Result<void> to say why it failed; the trace shows it:
//! @code
//! skills.add({ .name = "Open(?door)" }, instantAction([&](Args p_args)
//!     -> Result<void>
//! {
//!     return locks.open(p_args[0]) ? success() : failure("the lock is jammed");
//! }));
//! @endcode
//! @param p_action Nonblocking operation. Captured references must outlive the
//!   skill.
//! @throws std::invalid_argument for an empty callback.
// -----------------------------------------------------------------------------
[[nodiscard]] SkillMaker
instantAction(std::function<Result<void>(Args)> p_action);

// -----------------------------------------------------------------------------
//! The same for an action that answers true or false, without a reason.
// -----------------------------------------------------------------------------
template <class Action>
    requires std::same_as<std::invoke_result_t<Action&, Args>, bool>
[[nodiscard]] SkillMaker instantAction(Action p_action)
{
    return instantAction(std::function<Result<void>(Args)>(
        [action = std::move(p_action)](Args p_args) mutable -> Result<void>
        { return action(p_args) ? success() : failure("it answered false"); }));
}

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
//! plan does), and it does not retry a failed skill. A skill is
//! known by its @ref SkillId, found once by name with @ref find.
//!
//! @code
//! robotik::SkillScheduler skills(robot.resources());
//! // A skill then says itself what it reserves.
//! skills.useRobots([&](std::string const&) { return &robot; });
//! auto const home = skills.add<robotik::HomeSkill>({ .name = "Home" });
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
    SkillId add(SkillSpec p_description, std::unique_ptr<SkillBase> p_skill);

    // -------------------------------------------------------------------------
    //! Gives the robots, so that a skill added without resources reserves what
    //! it says it needs (@ref Skill::needs). @c Mission calls it; a
    //! scheduler used alone may not, and its skills then write their resources.
    //! @param p_find Gives a robot by its name, and the only robot for an empty
    //!   name; null when there is none. Called by @ref add, not in the cycle.
    // -------------------------------------------------------------------------
    void useRobots(std::function<Robot const*(std::string const&)> p_find);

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
    template <std::derived_from<SkillBase> T, typename... Args>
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
    //! @param p_name Skill name; the spaces after the commas do not matter,
    //!   here as everywhere: @c Take(tea,kitchen) is @c Take(tea, kitchen).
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
    //! Tells whether @ref obtain would give a skill, and keeps nothing: the
    //! check, before the run, of a tree for each object of a world.
    //! @param p_name @c "PickUp(espresso, table1)".
    // -------------------------------------------------------------------------
    [[nodiscard]] bool canObtain(std::string_view p_name) const;

    // -------------------------------------------------------------------------
    //! @return The skills that serve every object, as they were added:
    //!   @c "PickUp(?cup, ?place)".
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<SkillSpec const> templates() const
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
        return m_entries.size();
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

    // -------------------------------------------------------------------------
    //! A person said stop: cancels every run of the skills that are
    //! @ref SkillSpec::cancellable. The others go on: until the next
    //! @ref update, @ref cancel has no effect on them, so that the tree or the
    //! GRAFCET that asked for them can be dropped.
    // -------------------------------------------------------------------------
    void stopAll();

    //! @return True while a cancelled run has not ended: the robot still moves
    //!   to a safe state.
    [[nodiscard]] bool isStopping() const;

    //! @return The runs that @ref isStopping is about, to wait for these and
    //!   not for those that somebody cancels later. Each one lasts
    //!   @ref SkillSpec::stop_timeout at most while the mission steps.
    [[nodiscard]] std::vector<RunId> stopping() const;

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
        return m_entries[p_id].run.state;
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
        return m_entries[p_id].run.reason;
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
        return m_entries[p_id].run.blocker;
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
        return m_entries[p_id].spec;
    }

    // -------------------------------------------------------------------------
    //! @param p_id Skill id.
    //! @return The skill name.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& name(SkillId p_id) const
    {
        return m_entries[p_id].spec.name;
    }

    // -------------------------------------------------------------------------
    //! @param p_id Skill id.
    //! @return The skill object.
    // -------------------------------------------------------------------------
    [[nodiscard]] SkillBase& skill(SkillId p_id) const
    {
        return *m_entries[p_id].skill;
    }

    // -------------------------------------------------------------------------
    //! Says which skill holds a resource alone, for a message or a panel. It
    //! looks at every skill: not for a hot loop.
    //! @return Its id; @ref NO_SKILL when nobody holds it alone, or when the
    //!   holder is not a skill (@ref ResourceManager::owner tells which).
    // -------------------------------------------------------------------------
    [[nodiscard]] SkillId holder(ResourceId p_resource) const;

    // -------------------------------------------------------------------------
    //! @return The resources the skills reserve: their names for a message.
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceManager const& resources() const
    {
        return m_resources;
    }

    // -------------------------------------------------------------------------
    //! @return The phases of the runs since the last @ref reset, in the order of
    //!   their start. With a limit (@ref limitTrace), the last ones only, and a
    //!   phase that lasts for long comes after younger ones.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<SkillRun const> trace() const;

    // -------------------------------------------------------------------------
    //! Keeps the last phases only, and takes their memory now. Then a run
    //! allocates nothing in the scheduler when it starts nor when it ends. For a
    //! robot in service: without a limit, the trace grows as long as the program
    //! runs. A simulation keeps the whole trace, for its report.
    //!
    //! A new phase takes the place of the oldest one that has ended: the same
    //! short work each time, without a moment when many are removed. A phase
    //! that goes on is never removed.
    //! @param p_phases Number of phases, two for a run; zero for no limit.
    // -------------------------------------------------------------------------
    void limitTrace(std::size_t p_phases);

private:

    //! Adds a phase to @ref m_trace, in the place of an old one if there is a
    //! limit.
    //! @return Its number: how many phases came before it.
    std::size_t append(SkillRun const& p_phase);
    //! Changes a phase where it is written.
    //! @param p_phase Its number (@ref append).
    template <class Change>
    void amend(std::size_t p_phase, Change const& p_change);

    //! A skill to preempt, and the resource it is preempted for.
    struct Victim
    {
        SkillId skill;       //!< Its holder.
        ResourceId resource; //!< Resource wanted by the new skill.
    };

    //! What is asked of a run by @ref cancel.
    enum class Cancel : std::uint8_t
    {
        None,   //!< It goes on.
        Safely, //!< Stop it, with a Stopping phase.
        AtOnce, //!< End it now.
    };

    //! The current run of a skill, or its last one. A new request starts it
    //! again from these values.
    struct Run
    {
        //! Its ticket; 0: the skill never ran since the last reset.
        std::uint32_t generation = 0U;
        SkillState state = SkillState::Idle;
        //! Why it is in this state.
        SkillReason reason = SkillReason::None;
        //! Resource behind the reason.
        ResourceId blocker = NO_RESOURCE;
        //! Who holds it, or who preempted this run (@ref SkillRun::other).
        SkillId other = NO_SKILL;
        //! Index of the false precondition of a waiting run.
        std::size_t precondition = 0U;
        Cancel cancel = Cancel::None;
        //! @ref stopAll leaves it alone, until the next @ref update.
        bool spared = false;
        //! End state of a stopping run.
        SkillState stop_state = SkillState::Cancelled;
        //! End reason of a stopping run.
        SkillReason stop_reason = SkillReason::Cancelled;
        //! Time the run started to stop.
        Seconds stop_since{};
        //! Request order, to admit equal priorities fairly.
        std::uint64_t order = 0U;
        //! Number of its current phase (@ref append).
        std::optional<std::size_t> phase{};
    };

    //! A skill, its settings and its runs.
    struct Entry
    {
        std::unique_ptr<SkillBase> skill;
        SkillSpec spec;
        Run run{};
        //! Resources held while it runs.
        ResourceLease lease{};
        //! Generation of the last request (not reset).
        std::uint32_t requested = 0U;
        //! Requests that wait for the end of the current run, oldest first.
        std::vector<std::uint32_t> queued{};
        //! Ended runs since the last reset, the last @ref KEPT_ENDS ones,
        //! oldest first.
        std::vector<RunEnd> ended{};

        //! @return True from the cancel of the current run to its end.
        [[nodiscard]] bool isStopping() const
        {
            return run.cancel != Cancel::None ||
                   run.state == SkillState::Stopping;
        }
    };

    //! Where a run is, for the questions of its ticket.
    struct RunView
    {
        SkillState state = SkillState::Idle;
        SkillReason reason = SkillReason::None;
        SkillFailure const* failure = nullptr; //!< Null: it did not fail.
    };

    //! @return Where run @p p_run is; idle when it is not known.
    [[nodiscard]] RunView view(RunId p_run) const;
    //! Makes a request the current run of its skill (state Waiting).
    void enqueue(SkillId p_id, std::uint32_t p_generation);
    //! Lists in @ref m_queue the skills in state @p p_state, by priority then
    //! by request order.
    void collect(SkillState p_state);
    //! @return The place in @ref m_templates of the skill that serves this
    //!   name, or their number.
    [[nodiscard]] std::size_t findTemplate(std::string_view p_name) const;
    //! Context of skill @p_id (during @ref update): its robot's, or the
    //! cell's for a skill of the cell.
    [[nodiscard]] CellContext& contextOf(SkillId p_id) const;
    //! Context of the robot skill @p_id drives (during @ref update).
    [[nodiscard]] RobotContext& robotContextOf(SkillId p_id) const;
    //! The contexts skill @p_id runs with (during @ref update).
    [[nodiscard]] SkillBase::Contexts contextsOf(SkillId p_id) const;
    //! Starts a waiting skill whose resources and preconditions are met.
    void admit(SkillId p_id);
    //! Finds in @ref m_victims every holder that blocks @p_by, without
    //! stopping any. False, with @p_blocker set, when one of them cannot be
    //! preempted (higher priority, not cancellable, or outside the
    //! scheduler).
    bool victims(SkillId p_by, Victim& p_blocker);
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
    //! Keeps the end of a run of @p_id, and forgets the oldest one beyond
    //! @ref KEPT_ENDS: a mission of hours does not grow its memory.
    void keepEnd(SkillId p_id, RunEnd p_end);

private:

    //! Resources the skills reserve.
    ResourceManager& m_resources;
    //! The robots, asked by @ref add for the needs of a skill; may be empty.
    std::function<Robot const*(std::string const&)> m_find_robot;
    //! See @ref templates.
    std::vector<SkillSpec> m_templates;
    //! How to make the skills of each template.
    std::vector<SkillMaker> m_makers;

    //! The skills, indexed by @ref SkillId. A deque: a skill that is made
    //! during the update (@ref obtain) does not move the others.
    std::deque<Entry> m_entries;

    //! Contexts of the @ref update in progress.
    std::span<RobotContext> m_contexts;
    //! Context of the cell of the @ref update in progress.
    CellContext* m_cell = nullptr;
    //! The phases. With a limit: a ring written twice (@ref trace).
    std::vector<SkillRun> m_trace;
    //! Phases added since the last @ref reset.
    std::size_t m_recorded = 0U;
    //! See @ref limitTrace; zero: none.
    std::size_t m_trace_limit = 0U;
    //! See @ref collect.
    std::vector<SkillId> m_queue;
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
//! @return Its parts; @c "Home()" has no argument.
// ----------------------------------------------------------------------------
[[nodiscard]] SkillCall parseSkillCall(std::string_view p_text);

//! @return The one way to write a call: @c "Pick(cup, box)".
[[nodiscard]] std::string toString(SkillCall const& p_call);

// ----------------------------------------------------------------------------
//! Says in words why a phase waited or ended, for a trace or a panel.
//! @param p_run A phase of @ref SkillScheduler::trace.
//! @param p_skills Scheduler that wrote it.
//! @return "busy: robot.arm, held by Grasp", "preempted: robot.arm, by Stop",
//!   "failed: not_seen", or the reason alone.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string describeReason(SkillRun const& p_run,
                                         SkillScheduler const& p_skills);

} // namespace robotik
