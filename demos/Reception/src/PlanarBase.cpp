// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PlanarBase.hpp"

#include <utility>

namespace reception
{

// -----------------------------------------------------------------------------
PlanarBase::PlanarBase(std::string p_name) : Actuator(std::move(p_name)) {}

// -----------------------------------------------------------------------------
void PlanarBase::drive(robotik::LinearVelocity p_x, robotik::LinearVelocity p_y)
{
    checkWriter();
    m_velocity = robotik::Vector3mps(p_x, p_y, robotik::LinearVelocity{});
}

// -----------------------------------------------------------------------------
void PlanarBase::stop()
{
    drive({}, {});
}

// -----------------------------------------------------------------------------
void PlanarBase::disable(robotik::Robot& /*p_robot*/) noexcept
{
    // Fault handling runs outside the skill's writer scope.
    m_velocity = robotik::Vector3mps::ZERO;
}

// -----------------------------------------------------------------------------
PlanarBackend::PlanarBackend(PlanarBase& p_base) : m_base(p_base) {}
// -----------------------------------------------------------------------------
void PlanarBackend::attach(robotik::RobotIo& /*p_robot*/) {}
// -----------------------------------------------------------------------------
void PlanarBackend::reset(robotik::RobotIo& p_robot)
{
    m_base.stop();
    auto base = p_robot.getTrueBase();
    base.twist = {};
    p_robot.measureBase(base);
}
// -----------------------------------------------------------------------------
void PlanarBackend::write(robotik::RobotIo& p_robot, robotik::Seconds p_dt) noexcept
{
    // Only the simulated plant advances ground truth. The skill reads
    // the estimate, which can differ when localization errors are enabled.
    auto base = p_robot.getTrueBase();
    base.twist.linear = m_base.getVelocity();
    base.pose.position += robotik::displacement(base.twist.linear, p_dt);
    p_robot.measureBase(base);
    p_robot.followPositionTargets();
}

} // namespace reception
