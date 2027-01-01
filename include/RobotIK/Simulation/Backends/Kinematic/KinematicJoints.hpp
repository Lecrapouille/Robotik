// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file KinematicJoints.hpp
//! Simulates the joints of a robot without a physics engine: each joint is
//! at its command at the end of the step.
//!
//! The cell plugs it on a robot carried by a mobile base that moves outside
//! MuJoCo (@c physics.locomotion @c ideal or @c kinematic): an arm on a
//! base. The base of the robot is not its business: the team puts it on
//! its carrier (@c RoboticCell::mount).
//!
//! @par Contract
//! - Promises: @c write and @c read allocate nothing, take no lock and
//!   throw nothing.
//! - Expects: @c attach before the first step (it reserves the memory).
//! - Limits: no mass, no limit of speed or effort, no contact: a joint in
//!   position or track mode jumps to its target; in velocity mode it turns
//!   at its target speed; in effort or disabled mode it stays where it is.
// ****************************************************************************

#pragma once

#include "RobotIK/Hal/RobotBackend.hpp"

#include <vector>

namespace robotik
{

// ****************************************************************************
//! The joints of a robot moved by their commands, without physics.
//!
//! Why: a mission that moves an arm on a kinematic base needs the joints to
//! follow, not their dynamics. A step costs one copy per joint.
//!
//! How: in @c write each joint takes its new position from its mode and its
//! target; @c read writes it as the measure, with the speed of the step.
//!
//! Guarantees: the same commands give the same joints on every machine.
//!
//! @code
//! // SimulatedCell does it for a robot carried by a kinematic base.
//! runtime.connect(std::make_unique<robotik::KinematicJoints>());
//! @endcode
// ****************************************************************************
class KinematicJoints final: public RobotBackend
{
public:

    void attach(RobotIo& p_robot) override;
    void reset(RobotIo& p_robot) override;
    void write(RobotIo& p_robot, Seconds p_dt) noexcept override;
    void read(RobotIo& p_robot) noexcept override;
    [[nodiscard]] bool isSimulated() const noexcept override
    {
        return true;
    }

private:

    //! Position of each joint at the end of the step (rad or m).
    std::vector<double> m_positions;
    //! Speed of each joint over the step.
    std::vector<double> m_velocities;
};

} // namespace robotik
