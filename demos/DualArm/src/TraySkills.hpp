// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TraySkills.hpp
//! Moves a tray smoothly and guides a drill along it while the carrying arm
//! moves.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"

#include <optional>
#include <string>
#include <vector>

namespace robotik
{
class JointGroup;
class ForceTorqueSensor;
}

namespace dual_arm
{

// ****************************************************************************
//! Move the tool in a straight line while keeping its direction. Speed changes
//! smoothly over a chosen duration. The target can be an offset, a point above
//! or below a known object, or its bottom face. Joint speed limits can lengthen
//! the move, but cannot shorten it.
// ****************************************************************************
class PathSkill final: public robotik::Skill
{
public:

    //! By @p_offset (m, in the robot base frame).
    PathSkill(robotik::Vector3 const& p_offset, robotik::Seconds p_duration);

    //! Above the believed centre of @p_object, at the same height.
    PathSkill(std::string p_object, robotik::Seconds p_duration);

    //! @p_below under the believed bottom face of @p_object.
    PathSkill(std::string p_object, robotik::Length p_below, robotik::Seconds p_duration);

    void reset() override
    {
        m_started = false;
    }

    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    robotik::JointGroup const* m_arm = nullptr;
    robotik::Vector3 m_offset = robotik::Vector3::ZERO;
    std::string m_object;
    //! Under the bottom face of the object by this much, if set.
    std::optional<double> m_below;
    robotik::Seconds m_duration;
    bool m_started = false;
    robotik::Seconds m_elapsed{};
    robotik::Pose m_from{ robotik::Vector3::ZERO, robotik::Quaternion{} };
    robotik::Vector3 m_to = robotik::Vector3::ZERO;
};

// ****************************************************************************
//! Touches a tray that another arm carries with the tool, presses on
//! it with @p_force and follows @p_path on its top at @p_speed, then lifts.
//!
//! Lower the tool until the force sensor detects the tray. Then adjust the
//! height to keep the chosen contact force. This adjustment is called
//! admittance control. The estimated tray position provides only the horizontal
//! path.
//!
//! Both arms follow the same moving reference: the tool of the carrying arm.
//! They use measurements from that arm through @ref robotik::RobotContext::robots instead
//! of camera images. Keep the drill spindle stopped. A rotating bit could pull
//! the tray and its glasses through friction.
// ****************************************************************************
class TraceSkill final: public robotik::Skill
{
public:

    //! @param p_path Points in the frame of the tray: its centre, axes of
    //! the world (the carrier keeps it level and does not turn it).
    TraceSkill(std::string p_tray,
               std::vector<robotik::Vector3> p_path,
               robotik::LinearVelocity p_speed,
               robotik::Force p_force,
               robotik::Seconds p_timeout = robotik::Seconds(40.0));

    void reset() override
    {
        m_phase = Phase::Approach;
        m_offsets.clear();
        m_height = 0.0;
        m_travel = 0.0;
        m_tare = robotik::Vector3N::ZERO;
        m_elapsed = robotik::Seconds{};
    }

    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    robotik::Status prepareTrace(robotik::RobotContext& p_context,
                                 robotik::Pose const& p_carrier);
    bool driveTool(robotik::RobotContext& p_context,
                   robotik::Pose const& p_carrier,
                   robotik::Vector3 const& p_tool) const;
    void bindPath(robotik::Pose const& p_carrier, robotik::Vector3 const& p_origin);
    bool updateContact(robotik::Pose const& p_carrier,
                       robotik::Vector3 const& p_tool,
                       robotik::Vector3N const& p_force,
                       robotik::Seconds p_dt);
    double m_length = 0.0;

    //! From above the first point, down onto the tray, along the path, up.
    enum class Phase
    {
        Approach,
        Descend,
        Follow,
        Lift,
    };

    //! Point of the path at @p_travel metres from its start, in the
    //! tool frame of the carrier.
    [[nodiscard]] robotik::Vector3 along(double p_travel) const;

    robotik::JointGroup const* m_arm = nullptr;
    robotik::ForceTorqueSensor const* m_sensor = nullptr;
    std::string m_tray;
    std::vector<robotik::Vector3> m_path;
    robotik::LinearVelocity m_speed;
    robotik::Force m_force;
    robotik::Seconds m_timeout;
    Phase m_phase = Phase::Approach;
    //! Points of the path in the tool frame of the carrying arm.
    std::vector<robotik::Vector3> m_offsets;
    //! Height of the tool over the path (m), negative when it presses.
    double m_height = 0.0;
    //! Force read before the contact (the weight of the tool), subtracted.
    robotik::Vector3N m_tare = robotik::Vector3N::ZERO;
    //! Length of the path done (m).
    double m_travel = 0.0;
    robotik::Seconds m_elapsed{};
};

} // namespace dual_arm
