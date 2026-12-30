// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PainterSkills.hpp
//! Dip, stroke and rinse. The color is chosen when the skill starts.
// ****************************************************************************

#pragma once

#include "PainterScene.hpp"

#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"

#include "BlackThorn/BlackThorn.hpp"

#include <map>
#include <string>
#include <vector>

namespace painter
{

//! A path that the brush follows one point after the other: what Dip, Mark
//! and Rinse share. The skill gives the points once, then ticks.
class BrushPath
{
public:

    //! Forgets the path: the skill gives another one at its next tick.
    void reset();
    //! Starts a path of one point at least.
    void start(std::vector<robotik::Pose> p_points,
               robotik::Radians p_tolerance = robotik::Radians(2e-2));
    //! Goes on; SUCCESS at the last point. After FAILURE, getMove() says why.
    robotik::Status follow(robotik::RobotContext& p_context,
                           robotik::Seconds p_dt);
    //! Holds the arm where it is.
    void cancel(robotik::RobotContext& p_context);

    [[nodiscard]] bool isStarted() const
    {
        return !m_points.empty();
    }
    //! @return The point that the brush goes to.
    [[nodiscard]] std::size_t getIndex() const
    {
        return m_index;
    }
    [[nodiscard]] robotik::MoveTCPSkill const& getMove() const
    {
        return m_move;
    }

private:

    std::vector<robotik::Pose> m_points;
    std::size_t m_index = 0;
    robotik::MoveTCPSkill m_move;
};

class DipSkill final: public robotik::Skill
{
public:

    explicit DipSkill(Stroke& p_stroke);

    void use(std::string p_color);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    Stroke* m_stroke = nullptr;
    std::string m_color = "red";
    BrushPath m_path;
};

//! Follows the stroke of the chosen colour: the scenario trajectory of
//! that name, already in the robot base frame.
class MarkSkill final: public robotik::Skill
{
public:

    using Strokes =
        std::map<std::string, std::vector<robotik::Pose>, std::less<>>;

    //! How the brush follows a stroke.
    struct Settings
    {
        //! Longest Cartesian step (m) between two IK targets. Each target
        //! is reached in joint space: without small steps the brush draws
        //! arcs, not lines. Zero: the waypoints only.
        robotik::Length step{ 0.002 };
        //! Joint tolerance (rad) to go on to the next target.
        robotik::Radians tolerance{ 2e-2 };
    };

    MarkSkill(Stroke& p_stroke, Strokes p_strokes, Settings p_settings);

    void use(std::string p_color);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    void prepareStroke(std::vector<robotik::Pose> const& p_points);

    Stroke* m_stroke = nullptr;
    Strokes m_strokes;
    std::string m_color = "red";
    Settings m_settings;
    BrushPath m_path;
    //! Targets of the path that lay paint: from the second waypoint to the
    //! one before last.
    std::size_t m_paint_begin = 0;
    std::size_t m_paint_end = 0;
};

class RinseSkill final: public robotik::Skill
{
public:

    explicit RinseSkill(Stroke& p_stroke);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    Stroke* m_stroke = nullptr;
    BrushPath m_path;
};

//! Register the Dip, Mark and Rinse tree actions. Each reads @c color from its
//! shared tree memory.
void registerNodes(bt::NodeFactory& p_factory,
                   robotik::SkillScheduler& p_scheduler);

} // namespace painter
