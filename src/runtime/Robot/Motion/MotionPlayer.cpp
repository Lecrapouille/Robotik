// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Motion/MotionPlayer.hpp"

#include "RobotIK/Robot/Joints.hpp"

#include <algorithm>

namespace robotik
{

// ----------------------------------------------------------------------------
void MotionPlayer::reserve(std::size_t p_joints)
{
    m_state.position.reserve(p_joints);
    m_state.velocity.reserve(p_joints);
    m_state.acceleration.reserve(p_joints);
}

// ----------------------------------------------------------------------------
void MotionPlayer::start(Motion p_motion)
{
    m_motion = std::move(p_motion);
    m_time = Seconds(0.0);
    // The state takes its size now: an update allocates nothing.
    m_state.position.resize(m_motion.joints);
    m_state.velocity.resize(m_motion.joints);
    m_state.acceleration.resize(m_motion.joints);
    m_playing = countSamples(m_motion) > 0U;
}

// ----------------------------------------------------------------------------
Motion MotionPlayer::replace(Motion p_motion)
{
    Motion before = std::move(m_motion);
    start(std::move(p_motion));
    return before;
}

// ----------------------------------------------------------------------------
void MotionPlayer::restart() noexcept
{
    m_time = Seconds(0.0);
    m_playing = countSamples(m_motion) > 0U;
}

// ----------------------------------------------------------------------------
bool MotionPlayer::update(JointSet& p_joints, Seconds p_dt)
{
    if (!m_playing)
    {
        return false;
    }
    m_time = std::min(m_time + p_dt, m_motion.duration);
    sample(m_motion, m_time, m_state);
    for (std::size_t i = 0; i < m_motion.ids.size(); ++i)
    {
        p_joints.follow(m_motion.ids[i],
                        m_state.position[i],
                        m_state.velocity[i],
                        m_state.acceleration[i]);
    }
    m_playing = m_time < m_motion.duration;
    return m_playing;
}

// ----------------------------------------------------------------------------
void MotionPlayer::stop(JointSet& p_joints)
{
    m_playing = false;
    for (JointId const id : m_motion.ids)
    {
        p_joints.hold(id);
    }
    m_state.velocity.assign(m_state.velocity.size(), 0.0);
    m_state.acceleration.assign(m_state.acceleration.size(), 0.0);
}

} // namespace robotik
