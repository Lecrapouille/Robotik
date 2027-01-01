// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Motion/JointMover.hpp"

#include "TimeLaw.hpp"

#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/Motion/MotionLimits.hpp"

#include <algorithm>
#include <cstddef>
#include <string>
#include <utility>

namespace robotik
{

// ****************************************************************************
//! What a move uses, sized once for its joints.
// ****************************************************************************
struct JointMover::Plan
{
    std::vector<JointId> ids;
    std::unique_ptr<detail::TimeLaw> law;
    detail::JointMoveInput input; //!< Its goal is the one of the move.
    MotionLimits limits;
    MotionState state; //!< The last one sent.
    Seconds time{ 0.0 };
    Seconds duration{ 0.0 };
    bool playing = false;
};

// ----------------------------------------------------------------------------
JointMover::JointMover() = default;
// ----------------------------------------------------------------------------
JointMover::~JointMover() = default;
// ----------------------------------------------------------------------------
JointMover::JointMover(JointMover&&) noexcept = default;
// ----------------------------------------------------------------------------
JointMover& JointMover::operator=(JointMover&&) noexcept = default;

// ----------------------------------------------------------------------------
Result<void> JointMover::prepare(JointSet const& p_joints,
                                 std::vector<JointId> p_ids)
{
    m_plan.reset();
    for (std::size_t i = 0; i < p_ids.size(); ++i)
    {
        if (p_ids[i] >= p_joints.countJoints())
        {
            return failure("no joint " + std::to_string(p_ids[i]));
        }
        if (std::find(p_ids.begin(), p_ids.begin() + std::ptrdiff_t(i), p_ids[i]) !=
            p_ids.begin() + std::ptrdiff_t(i))
        {
            return failure("joint " + p_joints.name(p_ids[i]) +
                           " is there two times");
        }
    }
    m_plan = std::make_unique<Plan>();
    m_plan->ids = std::move(p_ids);
    m_plan->law = detail::makeRuckigLaw(m_plan->ids.size());
    m_plan->input.resize(m_plan->ids.size());
    m_plan->limits.estimated.reserve(p_joints.countJoints());
    detail::readLimits(p_joints, 1.0, m_plan->limits);
    detail::readCommandedState(p_joints, m_plan->ids, m_plan->state);
    return success();
}

// ----------------------------------------------------------------------------
Result<void> JointMover::start(JointSet const& p_joints,
                               std::span<double const> p_goal,
                               double p_speed_scale)
{
    if (m_plan == nullptr)
    {
        return failure("the joints of the move are not prepared");
    }
    Plan& plan = *m_plan;
    detail::readLimits(p_joints, p_speed_scale, plan.limits);
    detail::readCommandedState(p_joints, plan.ids, plan.state);
    Result<Seconds> const duration = detail::planLaw(p_joints,
                                                     plan.ids,
                                                     plan.state,
                                                     p_goal,
                                                     plan.limits,
                                                     std::nullopt,
                                                     ContinuousTurn::Shorter,
                                                     plan.input,
                                                     *plan.law);
    plan.playing = bool(duration);
    if (!duration)
    {
        return failure(duration.error());
    }
    plan.time = Seconds(0.0);
    plan.duration = duration.value();
    return success();
}

// ----------------------------------------------------------------------------
bool JointMover::update(JointSet& p_joints, Seconds p_dt)
{
    if (m_plan == nullptr || !m_plan->playing)
    {
        return false;
    }
    Plan& plan = *m_plan;
    plan.time = std::min(plan.time + p_dt, plan.duration);
    plan.playing = plan.time < plan.duration;
    if (plan.playing)
    {
        plan.law->at(plan.time, plan.state);
    }
    else
    {
        // The end is the goal at rest, exactly.
        std::ranges::copy(plan.input.goal, plan.state.position.begin());
        std::ranges::fill(plan.state.velocity, 0.0);
        std::ranges::fill(plan.state.acceleration, 0.0);
    }
    for (std::size_t i = 0; i < plan.ids.size(); ++i)
    {
        p_joints.follow(plan.ids[i],
                        plan.state.position[i],
                        plan.state.velocity[i],
                        plan.state.acceleration[i]);
    }
    return plan.playing;
}

// ----------------------------------------------------------------------------
void JointMover::stop(JointSet& p_joints)
{
    if (m_plan == nullptr)
    {
        return;
    }
    m_plan->playing = false;
    for (JointId const id : m_plan->ids)
    {
        p_joints.hold(id);
    }
}

// ----------------------------------------------------------------------------
std::span<JointId const> JointMover::ids() const
{
    return m_plan ? std::span<JointId const>(m_plan->ids)
                  : std::span<JointId const>();
}

// ----------------------------------------------------------------------------
std::span<double const> JointMover::goal() const
{
    return m_plan ? std::span<double const>(m_plan->input.goal)
                  : std::span<double const>();
}

} // namespace robotik
