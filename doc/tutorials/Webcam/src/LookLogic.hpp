// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "WatchLogic.hpp"

#include "RobotIK/Robot/Joints.hpp"

// ****************************************************************************
//! A real camera, a simulated arm: the arm turns to look at the face that
//! the webcam sees. The webcam and the face detector come from WatchLogic.
//!
//! - setup: reads the parameters lost_after and smoothing.
//! - reset: finds the joints, their home and the limits of the wrist.
//! - act: reads the belief @c face (never the truth: there is none, the
//!   person is real), turns the base (joint1) and tilts the wrist (joint5)
//!   so that the tool points at it; goes back home when the face is lost.
//! - measure: the metrics of WatchLogic, plus @c webcam.yaw and
//!   @c webcam.pitch (where the arm looks from home, rad).
// ****************************************************************************
class LookLogic final: public WatchLogic
{
public:

    // -------------------------------------------------------------------------
    //! Does all of WatchLogic::setup, then reads the parameters lost_after
    //! and smoothing.
    // -------------------------------------------------------------------------
    void setup(robotik::SimulatedMission& p_mission,
               robotik::SceneView* p_view) override;

    // -------------------------------------------------------------------------
    //! Does all of WatchLogic::reset, then finds joint1 (yaw), joint5
    //! (pitch), joint2 and joint3, keeps the home of yaw and pitch and the
    //! limits of the wrist, and starts the smoothed targets at home.
    //! @throws std::invalid_argument when the robot lacks one of these joints.
    // -------------------------------------------------------------------------
    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;

    // -------------------------------------------------------------------------
    //! When the belief @c face was seen less than lost_after ago: aims
    //! joint1 at the face (atan2 in the base frame) and tilts joint5 so that
    //! the tool points at it, inside the limits of the wrist. Else aims at
    //! home. The targets follow these aims with a first-order filter of time
    //! constant smoothing, then go to the joint controllers (moveTo). Reads
    //! the beliefs only, never the truth.
    // -------------------------------------------------------------------------
    void act(robotik::RobotContext& p_context, robotik::Seconds p_dt) override;

    // -------------------------------------------------------------------------
    //! Publishes the metrics of WatchLogic, plus @c webcam.yaw and
    //! @c webcam.pitch: the smoothed targets from home (rad, left positive).
    // -------------------------------------------------------------------------
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;

private:

    robotik::Revolute m_yaw;      //!< joint1: turns the arm.
    robotik::Revolute m_pitch;    //!< joint5: tilts the tool.
    robotik::Revolute m_shoulder; //!< joint2, read to aim the tool.
    robotik::Revolute m_elbow;    //!< joint3, read to aim the tool.
    robotik::Radians m_yaw_home{ 0.0 };
    robotik::Radians m_pitch_home{ 0.0 };
    robotik::Radians m_yaw_target{ 0.0 };
    robotik::Radians m_pitch_target{ 0.0 };
    //! Limits of the wrist, from the robot description.
    robotik::RevoluteLimits m_pitch_limits;
    //! A face not seen for this long is lost (the parameter lost_after).
    robotik::Seconds m_lost_after{ 1.0 };
    //! Time constant of the smoothing (the parameter smoothing).
    robotik::Seconds m_smoothing{ 0.3 };
};
