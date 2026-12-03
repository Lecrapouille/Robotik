// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file Skill.hpp
/// Describes one action a robot can perform, such as moving its arm or taking
/// an object. Its settings tell the scheduler which devices and conditions it
/// needs.
///
/// A skill is ticked again and again until it succeeds or fails. Its
/// @ref robotik::SkillSpec lists its resources and its priority, so the
/// scheduler can run several skills at once without conflict.
///
/// @par Contract
/// - Promises: @c reset before the first tick; @c cancel when the scheduler
///   stops the skill; @c failure tells a tree (its code) and a person (its
///   words) why the run failed.
/// - Expects: a skill reads only its @ref robotik::RobotContext (a skill
///   of the cell, @ref robotik::CellSkill, its @ref robotik::CellContext);
///   it declares the resources it needs in its @ref robotik::SkillSpec.
#pragma once

#include "RobotIK/Robot/Resources.hpp"
#include "RobotIK/Autonomy/RobotContext.hpp"
#include "RobotIK/Autonomy/Status.hpp"

#include "RobotIK/Common/Math.hpp"

#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

/// Higher runs first and may preempt lower (e.g. stop = 1000).
using Priority = std::int32_t;

// ****************************************************************************
/// Why a run of a skill failed, for a tree and for a person.
///
/// A behavior tree reads @c "<skill>.failure" from its shared memory and
/// chooses what to do next. For example, a failed grasp can trigger another
/// approach. The @c why text explains the problem in the trace, simulator and
/// planning history. Each plugin defines its own codes. Core motion skills use
/// @c no_joints, @c unknown_joint and @c no_ik_solution.
///
/// @code
/// return fail("grasp_not_confirmed", "suction holds nothing after 2 s");
/// @endcode
// ****************************************************************************
struct SkillFailure
{
    /// Short, stable name of the failure, in lower case with underscores
    /// (@c grasp_not_confirmed); empty when the skill gave none.
    std::string code;
    /// The same failure in words for a person ("red_cube not seen within
    /// 2 s").
    std::string why;
};

// ****************************************************************************
/// Condition that must hold before a skill starts.
///
/// @code
/// robotik::Precondition const seen{
///     "red_cube seen",
///     [](robotik::RobotContext const& p_context) {
///         auto const* cube = p_context.world_model.find("red_cube");
///         return cube != nullptr && robotik::observed(*cube);
///     } };
/// @endcode
// ****************************************************************************
struct Precondition
{
    /// Human-readable text shown when the skill is blocked.
    std::string text;
    /// Returns true when the skill may start. Reads beliefs, not the truth.
    /// A skill of the cell (@ref CellSkill) has no robot: it takes no
    /// precondition (the scheduler refuses it).
    std::function<bool(RobotContext const&)> holds;
};

// ****************************************************************************
/// What a skill needs and how the scheduler should treat it.
///
/// These settings tell the scheduler which devices a skill needs, which robot
/// it drives and how urgent it is. They also choose whether it waits for
/// devices and whether another skill can stop it. The settings are plain data
/// and can come from scenario parameters. Use named fields in one initializer
/// to show the choices together. Fields not listed keep their defaults. Named
/// initialization does not force callers to provide every field added later.
///
/// @code
/// robotik::SkillSpec pick{
///     .name = "Pick(red_cube)",
///     .resources = { resources.require("arm"),
///                    resources.require("gripper"),
///                    resources.require("camera", robotik::Access::Shared) },
///     .priority = 100 };
/// @endcode
// ****************************************************************************
struct SkillSpec
{
    /// Unique name, also the behavior tree action name.
    std::string name{};
    /// Resources reserved for the whole run.
    std::vector<ResourceRequirement> resources{};
    /// Higher runs first and may preempt lower.
    Priority priority = 0;
    /// Waits while a resource is busy or a precondition is false, instead of
    /// failing at once. A preempted run also waits for its resources again
    /// and starts again from @ref Skill::reset; false: it ends
    /// @c Cancelled (reason @c Preempted).
    bool wait = true;
    /// False forbids preemption by a higher priority skill.
    bool cancellable = true;
    /// True for an emergency skill (Stop): the skills it preempts end at
    /// once, without their @ref Skill::stopping phase, so it never waits.
    bool urgent = false;
    /// Longest @ref Skill::stopping phase; after it the run ends anyway and
    /// the trace says the stop was forced.
    Seconds stop_timeout{ 1.0 };
    /// Conditions checked before the start.
    std::vector<Precondition> preconditions{};
    /// Id of the robot the skill drives (world entity): the skill gets the
    /// @ref RobotContext of that robot. Empty: the only robot of the cell
    /// (the scheduler throws when there are several), or no robot for a
    /// skill of the cell (@ref CellSkill), which must leave it empty.
    std::string robot{};
};

// ****************************************************************************
/// One-shot or continuous robot action.
///
/// A skill is the smallest action that a tree, a plan or a test can ask for
/// by name: "move to this pose", "grasp", "follow the line". It knows how to
/// do one thing and nothing about the job around it.
///
/// Skills read and command the robot through @ref RobotContext only, so the
/// same code drives MuJoCo, hardware or an RL environment. They are executed
/// by the @ref SkillScheduler, which reserves their resources first: a skill
/// never checks if the arm is free.
///
/// A run starts with @ref reset. The scheduler then calls @ref tick until the
/// skill returns @c SUCCESS or @c FAILURE. If the scheduler stops it, it calls
/// @ref cancel and then @ref stopping until the hardware is safe. Cancel must
/// request a safe state, such as holding joints or opening a gripper. Each tick
/// sends a small set of commands and returns. Other skills and the physics run
/// before the next tick.
///
/// A stopped run can restart from @ref reset when its devices become available
/// again; see @ref SkillSpec::wait. Reset must clear all data from the previous
/// run. Each tick must use the current measurements and estimates instead of
/// the positions saved at the previous start.
///
/// A tick that fails returns @ref fail with a code and words: the tree can
/// then choose its reaction from the code (@ref SkillFailure). A composite
/// skill passes on the failure of its child with @c fail(child.failure()).
///
/// @code
/// class WaveSkill final : public robotik::Skill {
/// public:
///     robotik::Status tick(robotik::RobotContext& p_context, Seconds) override
///     {
///         // command joints through p_context.robot.getJoints() ...
///         return robotik::Status::RUNNING;
///     }
///     void cancel(robotik::RobotContext& p_context) override
///     {
///         p_context.robot.getJoints().hold(); // stop where we are
///     }
/// };
/// @endcode
// ****************************************************************************
class Skill
{
public:

    virtual ~Skill() = default;

    // -------------------------------------------------------------------------
    /// Clears the run state; called each time the skill starts.
    // -------------------------------------------------------------------------
    virtual void reset()
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    /// Advances the skill by one step.
    /// @param p_context Robot API and beliefs of this tick.
    /// @param p_dt Duration of the tick.
    /// @return @ref Status::RUNNING until the goal is met or failed.
    // -------------------------------------------------------------------------
    virtual Status tick(RobotContext& p_context, Seconds p_dt) = 0;

    // -------------------------------------------------------------------------
    /// Cooperative stop (cancel, preemption, lost resource): bring the
    /// commanded hardware to a safe state. Composite skills forward it to
    /// their children. The skill is not ticked again for this run.
    /// @param p_context Robot API and beliefs of this tick.
    // -------------------------------------------------------------------------
    virtual void cancel(RobotContext& /*p_context*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    /// Called immediately after @ref cancel, then at each update while the
    /// state is @c Stopping. The skill keeps its devices until they reach a
    /// safe state. An arm may need time to slow down; a gripper may need time
    /// to open. This method is skipped after a lost resource, a reset or an
    /// urgent stop by another skill. Those cases end the run immediately.
    /// @param p_context Robot API and beliefs of this tick.
    /// @param p_dt Duration of the tick.
    /// @return @ref Status::RUNNING while stopping; anything else ends the
    ///   run. The default stops at once.
    // -------------------------------------------------------------------------
    virtual Status stopping(RobotContext& /*p_context*/, Seconds /*p_dt*/)
    {
        return Status::SUCCESS;
    }

    // -------------------------------------------------------------------------
    /// @return Why the current run returned @ref Status::FAILURE; empty
    ///   while it has not failed, or when the skill gave no reason. The
    ///   scheduler clears it when a run starts.
    // -------------------------------------------------------------------------
    [[nodiscard]] SkillFailure const& failure() const
    {
        return m_failure;
    }

protected:

    // -------------------------------------------------------------------------
    /// Records why the run fails; return its result from @ref tick.
    /// @param p_code Short name of the failure (@ref SkillFailure::code).
    /// @param p_why The failure in words for a person.
    /// @return @ref Status::FAILURE.
    // -------------------------------------------------------------------------
    Status fail(std::string p_code, std::string p_why)
    {
        m_failure = { std::move(p_code), std::move(p_why) };
        return Status::FAILURE;
    }

    // -------------------------------------------------------------------------
    /// Records the failure of a child skill as the failure of this run.
    /// @param p_failure The failure of the child.
    /// @return @ref Status::FAILURE.
    // -------------------------------------------------------------------------
    Status fail(SkillFailure p_failure)
    {
        m_failure = std::move(p_failure);
        return Status::FAILURE;
    }

private:

    /// The scheduler clears the failure when a run starts.
    friend class SkillScheduler;

    /// Why the current run failed.
    SkillFailure m_failure;
};

// ****************************************************************************
/// Skill of the cell: it drives no robot, but devices of the cell or of a
/// plugin (a conveyor belt, a door, a light).
///
/// A belt that carries a part between two arms belongs to neither of
/// them. Before this class, such a skill got the context of the first
/// robot of the world file. A cell skill gets the @ref CellContext: the
/// beliefs, the time, the robots (read only) and the devices of the cell.
/// It reserves its devices like any skill, by its resources.
///
/// It leaves @ref SkillSpec::robot empty and takes no precondition: the
/// scheduler refuses both, since there is no robot to give them.
///
/// @code
/// // demos/DualArm/src/Conveyor.hpp
/// class ConveySkill final: public robotik::CellSkill
/// {
/// public:
///     robotik::Status tick(robotik::CellContext& p_context,
///                          robotik::Seconds p_dt) override;
///     void cancel(robotik::CellContext& p_context) override;
/// };
/// @endcode
// ****************************************************************************
class CellSkill: public Skill
{
public:

    // -------------------------------------------------------------------------
    /// Advances the skill by one step.
    /// @param p_context Beliefs, robots and devices of the cell.
    /// @param p_dt Duration of the tick.
    /// @return @ref Status::RUNNING until the goal is met or failed.
    // -------------------------------------------------------------------------
    virtual Status tick(CellContext& p_context, Seconds p_dt) = 0;

    // -------------------------------------------------------------------------
    /// Cooperative stop: bring the devices of the skill to a safe state
    /// (see @ref Skill::cancel).
    /// @param p_context Beliefs, robots and devices of the cell.
    // -------------------------------------------------------------------------
    virtual void cancel(CellContext& /*p_context*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    /// Stopping phase after @ref cancel (see @ref Skill::stopping).
    /// @param p_context Beliefs, robots and devices of the cell.
    /// @param p_dt Duration of the tick.
    /// @return @ref Status::RUNNING while stopping. The default stops at once.
    // -------------------------------------------------------------------------
    virtual Status stopping(CellContext& /*p_context*/, Seconds /*p_dt*/)
    {
        return Status::SUCCESS;
    }

private:

    // A composite skill may hold a cell skill as a child and call it with
    // the context of its robot: the cell part of that context is given.
    Status tick(RobotContext& p_context, Seconds p_dt) final
    {
        return tick(static_cast<CellContext&>(p_context), p_dt);
    }

    void cancel(RobotContext& p_context) final
    {
        cancel(static_cast<CellContext&>(p_context));
    }

    Status stopping(RobotContext& p_context, Seconds p_dt) final
    {
        return stopping(static_cast<CellContext&>(p_context), p_dt);
    }
};

} // namespace robotik
