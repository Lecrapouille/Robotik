// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Motion/MotionPlanning.hpp"

#include "TimeLaw.hpp"

#include "RobotIK/Robot/Joints.hpp"
#include "runtime/Robot/JointInternals.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

namespace robotik
{

// ----------------------------------------------------------------------------
//! Checks the sizes of the start, the goal and the limits.
// ----------------------------------------------------------------------------
static Result<void> checkSizes(std::size_t p_count,
                               std::size_t p_robot_joints,
                               MotionState const& p_from,
                               std::span<double const> p_goal,
                               MotionLimits const& p_limits)
{
    auto const wrong = [p_count](std::size_t p_size)
    { return p_size != p_count; };
    if (wrong(p_goal.size()))
    {
        return failure("the goal has " + std::to_string(p_goal.size()) +
                       " values for " + std::to_string(p_count) + " joints");
    }
    if (wrong(p_from.position.size()) || wrong(p_from.velocity.size()) ||
        wrong(p_from.acceleration.size()))
    {
        return failure("the start state has not one value per joint");
    }
    auto const other = [p_robot_joints](std::size_t p_size)
    { return p_size != p_robot_joints; };
    if (other(p_limits.velocity.size()) ||
        other(p_limits.acceleration.size()) || other(p_limits.jerk.size()))
    {
        return failure("the limits have not one value per joint");
    }
    if (!(p_limits.speed_scale > 0.0 && p_limits.speed_scale <= 1.0))
    {
        return failure("the speed scale " +
                       std::to_string(p_limits.speed_scale) +
                       " is not in ]0, 1]");
    }
    return {};
}

// ----------------------------------------------------------------------------
//! Fills the table of @p_motion from a planned time law.
// ----------------------------------------------------------------------------
static void
tabulate(detail::TimeLaw const& p_law, std::size_t p_joints, Motion& p_motion)
{
    double const duration = p_motion.duration.value();
    double const step = p_motion.step.value();
    auto const rows =
        static_cast<std::size_t>(std::ceil(duration / step - 1e-9)) + 1U;
    p_motion.positions.resize(rows * p_joints);
    p_motion.velocities.resize(rows * p_joints);
    p_motion.accelerations.resize(rows * p_joints);
    MotionState state;
    state.position.resize(p_joints);
    state.velocity.resize(p_joints);
    state.acceleration.resize(p_joints);
    for (std::size_t k = 0; k < rows; ++k)
    {
        double const t =
            (k + 1U == rows) ? duration : static_cast<double>(k) * step;
        p_law.at(Seconds(t), state);
        std::size_t const row = k * p_joints;
        for (std::size_t i = 0; i < p_joints; ++i)
        {
            p_motion.positions[row + i] = state.position[i];
            p_motion.velocities[row + i] = state.velocity[i];
            p_motion.accelerations[row + i] = state.acceleration[i];
        }
    }
    // The last row is the goal at rest, exactly.
    std::size_t const last = (rows - 1U) * p_joints;
    for (std::size_t i = 0; i < p_joints; ++i)
    {
        p_motion.velocities[last + i] = 0.0;
        p_motion.accelerations[last + i] = 0.0;
    }
}

// ----------------------------------------------------------------------------
Result<Motion> planJointMove(JointSet const& p_joints,
                             MotionState const& p_from,
                             std::span<double const> p_goal,
                             MotionLimits const& p_limits,
                             std::optional<Seconds> p_duration,
                             ContinuousTurn p_turn)
{
    std::vector<JointId> ids(p_joints.countJoints());
    for (std::size_t i = 0; i < ids.size(); ++i)
    {
        ids[i] = static_cast<JointId>(i);
    }
    return planJointMove(
        p_joints, ids, p_from, p_goal, p_limits, p_duration, p_turn);
}

// ----------------------------------------------------------------------------
Result<Seconds> detail::planLaw(JointSet const& p_joints,
                                std::span<JointId const> p_ids,
                                MotionState const& p_from,
                                std::span<double const> p_goal,
                                MotionLimits const& p_limits,
                                std::optional<Seconds> p_duration,
                                ContinuousTurn p_turn,
                                JointMoveInput& p_input,
                                TimeLaw& p_law)
{
    std::size_t const count = p_ids.size();
    ROBOTIK_TRY(
        checkSizes(count, p_joints.countJoints(), p_from, p_goal, p_limits));
    for (JointId const id : p_ids)
    {
        if (id >= p_joints.countJoints())
        {
            return failure("no joint " + std::to_string(id));
        }
    }

    double const scale = p_limits.speed_scale;
    p_input.resize(count);
    std::vector<double>& goal = p_input.goal;
    std::ranges::copy(p_goal, goal.begin());
    for (std::size_t i = 0; i < count; ++i)
    {
        JointId const id = p_ids[i];
        double const v = p_limits.velocity[id];
        double const a = p_limits.acceleration[id];
        double const j = p_limits.jerk[id];
        if (!(std::isfinite(v) && v > 0.0 && std::isfinite(a) && a > 0.0 &&
              std::isfinite(j) && j > 0.0))
        {
            return failure("joint " + p_joints.name(id) +
                           " has a limit that is not finite and positive");
        }
        p_input.velocity[i] = v * scale;
        p_input.acceleration[i] = a * scale * scale;
        p_input.jerk[i] = j * scale * scale * scale;
        if (p_joints.type(id) == JointType::Continuous)
        {
            // A wheel takes the shorter way round, unless asked otherwise.
            if (p_turn == ContinuousTurn::Shorter)
            {
                goal[i] = p_from.position[i] +
                          std::remainder(goal[i] - p_from.position[i],
                                         2.0 * std::numbers::pi);
            }
            continue;
        }
        auto const [lower, upper] = JointInternals::range(p_joints, id);
        std::optional<double> const inside =
            JointInternals::fitToRange(p_joints, id, goal[i]);
        if (!inside)
        {
            return failure("joint_limit: the goal " + std::to_string(goal[i]) +
                           " of joint " + p_joints.name(id) +
                           " is outside [" + std::to_string(lower) + ", " +
                           std::to_string(upper) + "]");
        }
        goal[i] = *inside;
    }

    Result<Seconds> const duration = p_law.plan(TimeLawInput{ p_from,
                                                             goal,
                                                             p_input.velocity,
                                                             p_input.acceleration,
                                                             p_input.jerk,
                                                             p_duration });
    if (!duration)
    {
        return failure("joint move: " + duration.error());
    }
    return duration.value();
}

// ----------------------------------------------------------------------------
Result<Motion> planJointMove(JointSet const& p_joints,
                             std::span<JointId const> p_ids,
                             MotionState const& p_from,
                             std::span<double const> p_goal,
                             MotionLimits const& p_limits,
                             std::optional<Seconds> p_duration,
                             ContinuousTurn p_turn)
{
    std::size_t const count = p_ids.size();
    Motion motion;
    motion.kind = Motion::Kind::Joint;
    motion.joints = count;
    motion.ids.assign(p_ids.begin(), p_ids.end());
    if (count == 0U)
    {
        ROBOTIK_TRY(checkSizes(
            count, p_joints.countJoints(), p_from, p_goal, p_limits));
        return motion;
    }
    std::unique_ptr<detail::TimeLaw> law = detail::makeRuckigLaw(count);
    detail::JointMoveInput input;
    ROBOTIK_TRY_ASSIGN(motion.duration,
                       detail::planLaw(p_joints,
                                       p_ids,
                                       p_from,
                                       p_goal,
                                       p_limits,
                                       p_duration,
                                       p_turn,
                                       input,
                                       *law));
    tabulate(*law, count, motion);
    return motion;
}

} // namespace robotik
