// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MobileManipulator.hpp
//! Moves an arm and the mobile base that carries it together, so that the
//! tool reaches a target: whole-body control.
//!
//! An arm on a mobile base reaches farther than the arm alone, but two
//! controllers that do not know each other fight: the base drives to a
//! place, then the arm stretches. Here the base is three more joints of the
//! arm (forward, sideways, turn; two for a differential base, which cannot
//! move sideways), and one search shares the move between all of them.
//!
//! @par Contract
//! - Promises: @ref robotik::MobileManipulator::track allocates nothing,
//!   takes no lock and throws nothing: it runs at every control period. The
//!   constructor allocates the memory of the search.
//! - Expects: the arm is fixed on the base: its base frame does not move
//!   in the frame of the mobile base (@p p_mount). The joint speeds are
//!   followed: with dry friction in the joints, add them to position
//!   targets (JointSet::moveTo) rather than a soft speed loop. One call at a time: the search uses the memory of
//!   the inverse kinematics of @p p_arm.
//! - Limits: planar base (height, roll and pitch of the base are taken as
//!   they are). No joint limits and no obstacles: the posture term keeps the
//!   arm near its start pose, which keeps it far from its limits in the
//!   usual cases.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"

#include <cstddef>
#include <span>
#include <vector>

namespace robotik
{

class Kinematics;

// ****************************************************************************
//! Speeds of a mobile base and of its arm that bring the tool to a target
//! (resolved rate whole-body control).
//!
//! Why: reach a target that the arm alone cannot reach (a shelf behind the
//! robot, an object 1 m away) without a hand-written sequence "drive, then
//! stretch". When: each control period of a mobile manipulator, with the
//! estimated base pose and the measured arm joints.
//!
//! How: the unknowns are the base speeds and the arm joint speeds. The tool
//! speed is a linear function of them (the Jacobian): the base columns are
//! analytic, the arm columns come from Pinocchio. The wanted tool speed is
//! the error times a gain. The search takes the smallest weighted move that
//! gives this speed (least squares, damped only near a singular pose such as
//! a stretched arm, so the speeds stay finite there), then adds a pull toward the start posture that does not move
//! the tool (null space). A larger @ref Gains::base_weight lets the base do
//! more of the move. The speeds are scaled down together when one passes
//! its limit, so the tool keeps its direction.
//!
//! Why this choice: a speed law is one small solve per period (6 x 6),
//! without a planner, and it corrects the slips of the wheels at once,
//! because it starts again from the measured pose at each period.
//!
//! @code
//! robotik::MobileManipulator body(arm.getKinematics(), tool, mount, true);
//! // Each period: the estimated base, the arm joints in model order.
//! robotik::MobileManipulator::Command const command =
//!     body.track(target, base.getBase().pose, q);
//! drive->drive(command.base);
//! for (std::size_t i = 0; i < command.joints.size(); ++i)
//! {
//!     reference[i] += command.joints[i] * dt.value(); // stiff position loop
//!     joints.moveTo(ids[i], reference[i]);
//! }
//! @endcode
// ****************************************************************************
class MobileManipulator
{
public:

    //! How fast the errors close, and how the move is shared.
    struct Gains
    {
        //! Position error closed per second: 2 Hz closes 86 % in 1 s.
        Frequency position{ 2.0 };
        //! Orientation error closed per second.
        Frequency rotation{ 2.0 };
        //! Pull of the arm toward its start posture, without moving the tool.
        Frequency posture{ 0.5 };
        //! Largest damping of the least squares, reached at a singular pose
        //! (a stretched arm): larger is slower there, smaller follows the
        //! target more closely there.
        double damping = 0.05;
        //! Smallest singular value of the weighted Jacobian under which the
        //! damping starts; above it the solve is exact.
        double singular = 0.05;
        //! Weight of the base speeds against the joint speeds (1: equal).
        double base_weight = 1.0;
    };

    //! Largest speeds; the command is scaled down as a whole to keep them.
    struct Limits
    {
        LinearVelocity linear{ 0.5 }; //!< Base, forward and sideways together.
        AngularVelocity turn{ 1.0 };  //!< Base turn.
        //! Each arm joint (a prismatic joint reads it as m/s).
        AngularVelocity joint{ 1.0 };
    };

    //! What to command this period, and how far the tool is.
    struct Command
    {
        PlanarVelocity base;            //!< For MobileBase::drive.
        std::span<double const> joints; //!< Arm speeds, model v order.
        Pose tool;                      //!< Tool in the world, now.
        Length distance{};              //!< Tool to target.
        Radians angle{};                //!< Rotation from tool to target.
    };

    // -------------------------------------------------------------------------
    //! Prepares the search. Allocates; call it in setup.
    //! @param p_arm Model of the arm; kept by reference (it must outlive this).
    //! @param p_tool Frame of the tool, from Kinematics::getFrameId.
    //! @param p_mount Arm base frame in the mobile base frame.
    //! @param p_holonomic True when the base moves sideways
    //!   (WheelLayout::isHolonomic); else the base has no sideways column.
    // -------------------------------------------------------------------------
    MobileManipulator(Kinematics const& p_arm,
                      std::size_t p_tool,
                      Pose const& p_mount,
                      bool p_holonomic);

    // -------------------------------------------------------------------------
    //! The speeds of this period. Allocates nothing.
    //! @param p_target Wanted tool pose in the world.
    //! @param p_base Base pose in the world (estimated: Robot::getBase).
    //! @param p_q Arm joint values in model order: Kinematics::countQ numbers;
    //!   another count gives a zero command.
    //! @return The command; its @c joints view stays valid until the next call.
    // -------------------------------------------------------------------------
    [[nodiscard]] Command track(Pose const& p_target,
                                Pose const& p_base,
                                std::span<double const> p_q) noexcept;

    // -------------------------------------------------------------------------
    //! Sets the arm pose that the posture term keeps (model q order). The
    //! constructor takes the joint values the model holds then
    //! (Kinematics::getConfiguration); a count that is not Kinematics::countQ
    //! is ignored. No pull when the model has more q than v numbers.
    // -------------------------------------------------------------------------
    void setPosture(std::span<double const> p_q);

    //! @return Number of unknowns: the base speeds (3, or 2 for a
    //! differential base) then the arm joint speeds.
    [[nodiscard]] std::size_t countUnknowns() const
    {
        return m_base_columns + m_joints.size();
    }

    //! Changes how fast the errors close and how the move is shared.
    void setGains(Gains const& p_gains)
    {
        m_gains = p_gains;
    }

    //! @return How fast the errors close and how the move is shared.
    [[nodiscard]] Gains const& getGains() const
    {
        return m_gains;
    }

    //! Changes the largest speeds of the command.
    void setLimits(Limits const& p_limits)
    {
        m_limits = p_limits;
    }

    //! @return The largest speeds of the command.
    [[nodiscard]] Limits const& getLimits() const
    {
        return m_limits;
    }

private:

    Kinematics const& m_arm;
    std::size_t m_tool;
    Pose m_mount;
    bool m_holonomic;
    std::size_t m_base_columns;
    Gains m_gains;
    Limits m_limits;
    //! Arm Jacobian (6 x nv), then the whole one (6 x unknowns), row major.
    std::vector<double> m_arm_jacobian;
    std::vector<double> m_jacobian;
    //! Joint speeds of the command (nv), the posture (nq), the solution.
    std::vector<double> m_joints;
    std::vector<double> m_posture;
    std::vector<double> m_solution;
    std::vector<double> m_pull;
};

} // namespace robotik
