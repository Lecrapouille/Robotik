// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Escort.hpp
//! Accompany a registered visitor along a configured route in the hall.
//! @par Contract
//! Decisions use beliefs and estimated localization. A kinematic backend
//! mocks a mobile platform; it provides no walking or collision dynamics.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "PlanarBase.hpp"
#include "RobotIK/Robot/Resources.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"

#include <map>
#include <string>
#include <vector>

namespace reception
{

//! The registered visitor and the room, captured before accompaniment.
struct Visit
{
    std::string person;
    std::string room;
};

// ****************************************************************************
//! Follows a route and waits when the visitor falls behind or is no longer seen.
//! It captures the registered visitor once, so another visitor cannot replace it.
//! Success requires both robot and visitor near the destination. A lost visitor
//! ends the skill after a timeout, with the platform stopped. Return mode follows
//! the configured route to the desk without a visitor.
//! @code
//! skills.add<reception::EscortSkill>(guide, base, visit, settings, false);
//! @endcode
// ****************************************************************************
class EscortSkill final: public robotik::Skill
{
public:

    struct Settings
    {
        std::map<std::string, std::vector<robotik::Pose>> routes;
        std::vector<robotik::Pose> return_path;
        robotik::LinearVelocity speed{ 0.6 };
        robotik::Length stop_distance{ 2.2 };
        robotik::Length resume_distance{ 1.7 };
        robotik::Length arrival_distance{ 1.4 };
        robotik::Length tolerance{ 0.08 };
        robotik::Seconds fresh_for{ 0.5 };
        robotik::Seconds lost_timeout{ 4.0 };
    };

    EscortSkill(PlanarBase& p_base,
                Visit const& p_visit,
                Settings const& p_settings,
                bool p_return);
    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;
    [[nodiscard]] bool isWaiting() const;
    [[nodiscard]] robotik::Seconds getWaitTime() const;

private:

    bool selectRoute();
    robotik::Status checkVisitor(robotik::RobotContext const& p_context,
                                  robotik::Seconds p_dt,
                                  robotik::Vector3& p_visitor);
    bool followRoute(robotik::Vector3 const& p_position, robotik::Seconds p_dt);

    PlanarBase& m_base;
    Visit const& m_visit;
    Settings const& m_settings;
    bool m_return;
    std::string m_person;
    std::vector<robotik::Pose> const* m_path = nullptr;
    std::size_t m_waypoint = 0;
    bool m_waiting = false;
    robotik::Seconds m_wait_time{ 0.0 };
    robotik::Seconds m_unseen_since{ -1.0 };
};

//! Reads finite positive limits and non-empty routes from scenario parameters.
[[nodiscard]] robotik::Result<EscortSkill::Settings>
readEscortSettings(robotik::ConfigNode const& p_node);

} // namespace reception
