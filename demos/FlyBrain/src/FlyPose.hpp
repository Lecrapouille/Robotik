// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// @file FlyPose.hpp
// From the state of the fly model to the joints and the base of its robot
// model, for the simulator plugin and for the FlyView program.

#pragma once

#include "FlyEnvironment.hpp"

#include <string>
#include <utility>
#include <vector>

// ------------------------------------------------------------------------
//! @return The angle of each joint of the fly for a posture. Left and right
//!   share the posture: the URDF mirrors the signs. A model may lack some of
//!   these joints: skip them.
// ------------------------------------------------------------------------
[[nodiscard]] inline std::vector<std::pair<std::string, robotik::Radians>>
flyJointAngles(FlyPosture const& p_posture)
{
    std::vector<std::pair<std::string, double>> const middle{
        { "neck_yaw", p_posture.neck_yaw },
        { "neck_pitch", p_posture.neck_pitch },
        { "neck_roll", 0.0 },
        { "abdomen_pitch", p_posture.abdomen_pitch },
    };
    std::vector<std::pair<std::string, double>> const leg{
        { "_coxa_pitch", p_posture.coxa_pitch },
        { "_coxa_roll", 0.0 },
        { "_coxa_yaw", 0.0 },
        { "_femur_pitch", p_posture.femur_pitch },
        { "_femur_roll", 0.0 },
        { "_tibia_pitch", p_posture.tibia_pitch },
        { "_tarsus_pitch", p_posture.tarsus_pitch },
    };
    std::vector<std::pair<std::string, double>> const wing{
        { "_sweep", p_posture.wing_sweep },
        { "_deviation", p_posture.wing_deviation },
        { "_pitch", p_posture.wing_pitch },
    };

    std::vector<std::pair<std::string, robotik::Radians>> angles;
    auto const add = [&angles](std::string const& p_prefix, auto const& p_part)
    {
        for (auto const& [name, angle] : p_part)
        {
            angles.emplace_back(p_prefix + name, robotik::Radians(angle));
        }
    };
    add("", middle);
    for (char const* name : FLY_LEG_NAMES)
    {
        add(name, leg);
    }
    for (std::string const side : { "L", "R" })
    {
        add("wing_" + side, wing);
        angles.emplace_back("haltere_" + side + "_flap",
                            robotik::Radians(p_posture.haltere));
    }
    return angles;
}

// ------------------------------------------------------------------------
//! @return Where the thorax is, in the world.
// ------------------------------------------------------------------------
[[nodiscard]] inline robotik::BaseState flyBase(FlySnapshot const& p_snapshot)
{
    robotik::Pose pose;
    pose.position = robotik::Vector3(
        p_snapshot.plant.x, p_snapshot.plant.y, p_snapshot.plant.z);
    pose.rotation =
        robotik::Quaternion::fromRpy(robotik::Radians(0.0),
                                     robotik::Radians(0.0),
                                     robotik::Radians(p_snapshot.plant.yaw));
    return { pose, {} };
}
