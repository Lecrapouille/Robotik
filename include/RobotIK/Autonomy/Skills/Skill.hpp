// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Skill.hpp
//! Describes one action a robot can perform, such as moving its arm or taking
//! an object. Its settings tell the scheduler which devices and conditions it
//! needs.
//!
//! A skill is ticked again and again until it succeeds or fails. Its
//! @ref robotik::SkillSpec lists its resources and its priority, so the
//! scheduler can run several skills at once without conflict.
//!
//! @par Contract
//! - Promises: @c reset before the first tick; @c cancel when the scheduler
//!   stops the skill; @c failure tells a tree (its code) and a person (its
//!   words) why the run failed.
//! - Expects: a skill reads only its @ref robotik::RobotContext (a skill
//!   of the cell, @ref robotik::CellSkill, its @ref robotik::CellContext);
//!   it declares the resources it needs in its @ref robotik::SkillSpec.
//! - Two kinds, side by side: @ref robotik::Skill drives one robot,
//!   @ref robotik::CellSkill drives none. The scheduler sees only what they
//!   share, @ref robotik::SkillBase, and never asks which one it holds.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/Resources.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Common/Status.hpp"

#include "RobotIK/Common/Math.hpp"

#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

//! Who asks for a skill, as a number: higher runs first and may preempt lower.
//! Write one of the names of @ref robotik::priority.
using Priority = std::int32_t;

// ****************************************************************************
//! The bands of priority, from the least to the most important.
//!
//! Why names: two plugins that choose 100 and 150 by themselves give an order
//! that nobody chose. A name says who asks, and a reader sees why one skill
//! takes the arm of another one. The numbers leave room between two bands:
//! @c priority::TASK @c + @c 1 passes before the other tasks.
//!
//! A priority says who asks, not how much the skill needs a resource.
//!
//! @code
//! skills.add<PourSkill>({ .name = "Pour",
//!                         .resources = { resources.require("arm") },
//!                         .priority = robotik::priority::TASK });
//! @endcode
// ****************************************************************************
namespace priority
{
//! What a robot does when nobody needs it: the eyes that follow a person. The
//! default, so a skill whose priority was forgotten preempts nobody.
inline constexpr Priority BACKGROUND = 0;
//! A gesture that shows something: a wave, a laugh.
inline constexpr Priority EXPRESSIVE = 25;
//! An exchange with a person: a sentence, a question.
inline constexpr Priority INTERACTION = 50;
//! The work: grasp, carry, drive. @c Home too.
inline constexpr Priority TASK = 100;
//! Asked by the person who runs the robot, now: a button of a panel.
inline constexpr Priority OPERATOR = 200;
//! @c Stop. From here, for the @ref SkillSpec::urgent skills only.
inline constexpr Priority STOP = 1000;
//! @c EmergencyStop.
inline constexpr Priority EMERGENCY = 2000;
} // namespace priority

// ----------------------------------------------------------------------------
//! @return The band of a priority, for a person: "task", or "task + 5".
// ----------------------------------------------------------------------------
[[nodiscard]] std::string describePriority(Priority p_priority);

// ****************************************************************************
//! Why a run of a skill failed, for a tree and for a person.
//!
//! A behavior tree reads @c "<skill>.failure" from its shared memory and
//! chooses what to do next. For example, a failed grasp can trigger another
//! approach. The @c why text explains the problem in the trace, simulator and
//! planning history. Each plugin defines its own codes. Core motion skills use
//! @c no_joints, @c unknown_joint and @c no_ik_solution.
//!
//! @code
//! return fail("grasp_not_confirmed", "suction holds nothing after 2 s");
//! @endcode
// ****************************************************************************
struct SkillFailure
{
    //! Short, stable name of the failure, in lower case with underscores
    //! (@c grasp_not_confirmed); empty when the skill gave none.
    std::string code;
    //! The same failure in words for a person ("red_cube not seen within
    //! 2 s").
    std::string why;
};

// ****************************************************************************
//! Condition that must hold before a skill starts.
//!
//! @code
//! robotik::Precondition const seen{
//!     "red_cube seen",
//!     [](robotik::RobotContext const& p_context) {
//!         auto const* cube = p_context.beliefs.find("red_cube");
//!         return cube != nullptr && robotik::observed(*cube);
//!     } };
//! @endcode
// ****************************************************************************
struct Precondition
{
    //! Human-readable text shown when the skill is blocked.
    std::string text;
    //! Returns true when the skill may start. Reads beliefs, not the truth.
    //! A skill of the cell (@ref CellSkill) has no robot: it takes no
    //! precondition (the scheduler refuses it).
    std::function<bool(RobotContext const&)> holds;
};

// ****************************************************************************
//! What a skill needs and how the scheduler should treat it.
//!
//! These settings tell the scheduler which devices a skill needs, which robot
//! it drives and how urgent it is. They also choose whether it waits for
//! devices and whether another skill can stop it. The settings are plain data
//! and can come from scenario parameters. Use named fields in one initializer
//! to show the choices together. Fields not listed keep their defaults. Named
//! initialization does not force callers to provide every field added later.
//!
//! @code
//! robotik::SkillSpec pick{
//!     .name = "Pick(red_cube)",
//!     .resources = { resources.require("arm"),
//!                    resources.require("gripper"),
//!                    resources.require("camera", robotik::Access::Shared) },
//!     .priority = robotik::priority::TASK };
//! @endcode
// ****************************************************************************
struct SkillSpec
{
    //! Unique name, also the behavior tree action name.
    std::string name{};
    //! Resources reserved for the whole run. Empty: those that the skill asks
    //! for itself (@ref Skill::needs). The skill may command these only:
    //! an actuator that is not here refuses it, even when nobody uses it (see
    //! @ref ResourceManager::checkWrite).
    std::vector<ResourceRequirement> resources{};
    //! Higher runs first and may preempt lower: a name of
    //! @ref robotik::priority. Only an @ref urgent skill may reach
    //! @c priority::STOP, so that nothing can refuse a stop.
    Priority priority = priority::BACKGROUND;
    //! Waits while a resource is busy or a precondition is false, instead of
    //! failing at once. A preempted run also waits for its resources again
    //! and starts again from @ref Skill::reset; false: it ends
    //! @c Cancelled (reason @c Preempted).
    bool wait = true;
    //! False for a skill that only its author may end, such as the balance
    //! of a walking robot: neither a skill of higher priority nor
    //! @c Mission::stop ends it, whoever asked for it. The tree, the GRAFCET
    //! or the program that asked for it still can, and an @ref emergency
    //! skill does.
    bool cancellable = true;
    //! True for a skill that stops a robot (@c Stop): the skills it preempts
    //! end at once, without their @ref Skill::stopping phase. It also starts
    //! and goes on when one of its resources failed: a broken gripper is no
    //! reason to let the arm move.
    bool urgent = false;
    //! True for the emergency button (@c EmergencyStop): it also preempts the
    //! skills that are not @ref cancellable. A walking robot may fall. Set
    //! @ref urgent with it.
    bool emergency = false;
    //! Longest @ref Skill::stopping phase; after it the run ends anyway and
    //! the trace says the stop was forced.
    Seconds stop_timeout{ 1.0 };
    //! Conditions checked before the start.
    std::vector<Precondition> preconditions{};
    //! Id of the robot the skill drives (world entity): the skill gets the
    //! @ref RobotContext of that robot. Empty: the only robot of the cell
    //! (the scheduler throws when there are several), or no robot for a
    //! skill of the cell (@ref CellSkill), which must leave it empty.
    std::string robot{};
    //! What the skill does, for a person: "Go back to the rest pose." A
    //! skill with a description is offered to the language model of a
    //! dialog (the tool @c home for @c Home); empty: a person cannot ask for
    //! it (an inner step such as @c Transit(red_cube)).
    std::string description{};
    //! Words that run the skill at once, without the language model
    //! ("stop", "arrête"); needs a @ref description. A word matches a
    //! sentence that holds it as a whole word, whatever the case.
    std::vector<std::string> keywords{};
};

// ****************************************************************************
//! What the scheduler needs from a skill, whatever it drives.
//!
//! Do not derive from it: derive from @ref Skill (it drives one robot) or from
//! @ref CellSkill (it drives no robot: a belt, a light). Each of them gives
//! the context that fits, so a skill of the cell has no method with a robot
//! that it does not have.
//!
//! Why a common base: the scheduler reserves, preempts and stops both kinds
//! with the same rules. It hands over the two contexts (@ref Contexts), and
//! the skill takes its own.
// ****************************************************************************
class SkillBase
{
public:

    virtual ~SkillBase() = default;

    // -------------------------------------------------------------------------
    //! Clears the run state; called each time the skill starts.
    // -------------------------------------------------------------------------
    virtual void reset()
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! @return Why the current run returned @ref Status::FAILURE; empty
    //!   while it has not failed, or when the skill gave no reason. The
    //!   scheduler clears it when a run starts.
    // -------------------------------------------------------------------------
    [[nodiscard]] SkillFailure const& failure() const
    {
        return m_failure;
    }

protected:

    // -------------------------------------------------------------------------
    //! Records why the run fails; return its result from @c tick.
    //! @param p_code Short name of the failure (@ref SkillFailure::code).
    //! @param p_why The failure in words for a person.
    //! @return @ref Status::FAILURE.
    // -------------------------------------------------------------------------
    Status fail(std::string p_code, std::string p_why)
    {
        m_failure = { std::move(p_code), std::move(p_why) };
        return Status::FAILURE;
    }

    // -------------------------------------------------------------------------
    //! Records the failure of a child skill as the failure of this run.
    //! @param p_failure The failure of the child.
    //! @return @ref Status::FAILURE.
    // -------------------------------------------------------------------------
    Status fail(SkillFailure p_failure)
    {
        m_failure = std::move(p_failure);
        return Status::FAILURE;
    }

private:

    // The scheduler alone runs a skill, and clears its failure at each start.
    friend class SkillScheduler;
    // The two kinds: nothing else derives from this class.
    friend class Skill;
    friend class CellSkill;

    //! Only @ref Skill and @ref CellSkill are built on it.
    SkillBase() = default;

    //! The two views of one update.
    struct Contexts
    {
        CellContext& cell;             //!< Always there.
        RobotContext* robot = nullptr; //!< Null for a skill of the cell.
    };

    //! @return True when the skill needs the context of a robot.
    [[nodiscard]] virtual bool drivesRobot() const noexcept = 0;
    //! @return What the skill reserves on its robot when its author wrote no
    //!   resource; nothing for a skill of the cell.
    [[nodiscard]] virtual std::vector<ResourceRequirement>
    listNeeds(Robot const& /*p_robot*/) const
    {
        return {};
    }
    //! Prepares the skill on its robot; nothing for a skill of the cell.
    virtual void runPrepare(Robot const& /*p_robot*/) {}
    //! Ticks the skill with the context of its kind.
    virtual Status runTick(Contexts const& p_contexts) = 0;
    //! Cancels the skill with the context of its kind.
    virtual void runCancel(Contexts const& p_contexts) = 0;
    //! Asks the skill if it is safe, with the context of its kind.
    virtual Status runStopping(Contexts const& p_contexts) = 0;

    //! Why the current run failed.
    SkillFailure m_failure;
};

// ****************************************************************************
//! One-shot or continuous robot action.
//!
//! A skill is the smallest action that a tree, a plan or a test can ask for
//! by name: "move to this pose", "grasp", "follow the line". It knows how to
//! do one thing and nothing about the job around it.
//!
//! Skills read and command the robot through @ref RobotContext only, so the
//! same code drives MuJoCo, hardware or an RL environment. They are executed
//! by the @ref SkillScheduler, which reserves their resources first: a skill
//! never checks if the arm is free.
//!
//! The scheduler calls @ref prepare once, when the skill is added. A run starts
//! with @ref reset. The scheduler then calls @ref tick until the
//! skill returns @c SUCCESS or @c FAILURE. If the scheduler stops it, it calls
//! @ref cancel and then @ref stopping until the hardware is safe. Cancel must
//! request a safe state, such as holding joints or opening a gripper. Each tick
//! sends a small set of commands and returns. Other skills and the physics run
//! before the next tick.
//!
//! A stopped run can restart from @ref reset when its devices become available
//! again; see @ref SkillSpec::wait. Reset must clear all data from the previous
//! run. Each tick must use the current measurements and estimates instead of
//! the positions saved at the previous start.
//!
//! A tick that fails returns @ref fail with a code and words: the tree can
//! then choose its reaction from the code (@ref SkillFailure). A composite
//! skill passes on the failure of its child with @c fail(child.failure()).
//!
//! @code
//! class WaveSkill final : public robotik::Skill {
//! public:
//!     robotik::Status tick(robotik::RobotContext& p_context, Seconds) override
//!     {
//!         // command joints through p_context.robot.joints() ...
//!         return robotik::Status::RUNNING;
//!     }
//!     void cancel(robotik::RobotContext& p_context) override
//!     {
//!         p_context.robot.joints().hold(); // stop where we are
//!     }
//! };
//! @endcode
// ****************************************************************************
class Skill: public SkillBase
{
public:

    // -------------------------------------------------------------------------
    //! Says what the skill commands, for a @ref SkillSpec without resources:
    //! the author then does not repeat what the skill knows. The skills of
    //! RobotIK that move joints or use a gripper do it.
    //!
    //! A skill of yours that does not override it reserves nothing by itself:
    //! write its resources, or its first command is refused.
    //! @param p_robot The robot it drives, its devices built.
    //! @return What it reserves; empty by default, or when the robot does not
    //!   have what it needs (@ref tick then says so).
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual std::vector<ResourceRequirement>
    needs(Robot const& /*p_robot*/) const
    {
        return {};
    }

    // -------------------------------------------------------------------------
    //! Does once what does not change from one run to the next: find the joints
    //! and the links by name, take the memory. The runs then start without a
    //! search and without an allocation.
    //!
    //! The scheduler calls it when the skill is added, before any run. A skill
    //! that your code ticks itself, such as the child of a composite, is not
    //! added: call it, or let the skill do it at its first tick. A name that the
    //! robot does not have is not an error here: @ref tick says it, in the run
    //! that needs it.
    //!
    //! Do not read the position of the joints here: the robot has time to move
    //! before the run. That is for @ref reset and @ref tick.
    //! @param p_robot The robot it drives, its devices built.
    // -------------------------------------------------------------------------
    virtual void prepare(Robot const& /*p_robot*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! Advances the skill by one step.
    //! @param p_context Robot API and beliefs of this tick.
    //! @param p_dt Duration of the tick.
    //! @return @ref Status::RUNNING until the goal is met or failed.
    // -------------------------------------------------------------------------
    virtual Status tick(RobotContext& p_context, Seconds p_dt) = 0;

    // -------------------------------------------------------------------------
    //! Cooperative stop (cancel, preemption, lost resource, or a @ref tick
    //! that failed): bring the commanded hardware to a safe state. Composite skills forward it to
    //! their children. The skill is not ticked again for this run.
    //! @param p_context Robot API and beliefs of this tick.
    // -------------------------------------------------------------------------
    virtual void cancel(RobotContext& /*p_context*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! Called immediately after @ref cancel, then at each update while the
    //! state is @c Stopping. The skill keeps its devices until they reach a
    //! safe state. An arm may need time to slow down; a gripper may need time
    //! to open. This method is skipped after a lost resource, a reset or an
    //! urgent stop by another skill. Those cases end the run immediately.
    //! @param p_context Robot API and beliefs of this tick.
    //! @param p_dt Duration of the tick.
    //! @return @ref Status::RUNNING while stopping; anything else ends the
    //!   run. The default stops at once.
    // -------------------------------------------------------------------------
    virtual Status stopping(RobotContext& /*p_context*/, Seconds /*p_dt*/)
    {
        return Status::SUCCESS;
    }

private:

    [[nodiscard]] bool drivesRobot() const noexcept final
    {
        return true;
    }

    [[nodiscard]] std::vector<ResourceRequirement>
    listNeeds(Robot const& p_robot) const final
    {
        return needs(p_robot);
    }

    void runPrepare(Robot const& p_robot) final
    {
        prepare(p_robot);
    }

    Status runTick(Contexts const& p_contexts) final
    {
        return tick(*p_contexts.robot, p_contexts.robot->dt);
    }

    void runCancel(Contexts const& p_contexts) final
    {
        cancel(*p_contexts.robot);
    }

    Status runStopping(Contexts const& p_contexts) final
    {
        return stopping(*p_contexts.robot, p_contexts.robot->dt);
    }
};

} // namespace robotik
