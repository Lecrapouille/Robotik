// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. See LICENSING.md for details.

// ****************************************************************************
//! @file DuckDriver.hpp
//! What the plugin and its panel need from a duck scenario logic, whatever
//! runs the duck (the policy inside RobotIK, or Pollen's simulator).
//! @par Contract
//! The plugin calls advance once per host update and stop at the end of the
//! run. The panel reads and writes the walk and head commands; the skills
//! read them at their next tick. An activity is a skill that preempts Walk
//! for a few seconds, then Walk takes the body again.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"

#include <array>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{
class ConfigNode;
class Simulation;
class SkillScheduler;
} // namespace robotik

// ****************************************************************************
//! Head command of the duck: offsets from the home posture, in the order of
//! the policy observation and of Pollen's robot.head.
// ****************************************************************************
struct DuckHead
{
    robotik::Radians neck_pitch{};
    robotik::Radians head_pitch{};
    robotik::Radians head_yaw{};
    robotik::Radians head_roll{};
};

// ****************************************************************************
//! A duck scenario logic seen by the plugin: one way to move the run forward,
//! the walk and head commands, the activities, and the numbers of the panel.
//! The plugin keeps no branch per kind of duck.
//! @code
//! if (auto* duck = logic<DuckDriver>())
//!     duck->advance(*simulation, p_dt);
//! @endcode
// ****************************************************************************
class DuckDriver: public robotik::ScenarioLogic
{
public:

    //! One part of an activity: a command held for a duration.
    struct Move
    {
        robotik::PlanarVelocity command{};
        robotik::Seconds duration{};
    };

    //! A named list of moves, run by a skill of the same name.
    struct Activity
    {
        std::string_view name;
        std::vector<Move> moves;
    };

    //! A sound of the duck: its tag in Pollen's voice bank, and its label.
    struct Sound
    {
        std::string_view tag;
        std::string_view label;
    };

    //! Number of samples of the speed curves (one each 0.1 s: 10 s).
    static constexpr std::size_t HISTORY = 100;

    //! @return The activities of every duck scenario, in panel order.
    [[nodiscard]] static std::span<Activity const> activities();
    //! @return The sounds of the duck, in panel order.
    [[nodiscard]] static std::span<Sound const> sounds();

    //! Moves the run forward after @p p_dt seconds of host time.
    virtual void advance(robotik::Simulation& p_simulation,
                         robotik::Seconds p_dt) = 0;
    //! Releases what the run holds outside RobotIK. Safe to repeat.
    virtual void stop() noexcept {}
    //! @return Short name of what runs the duck, shown in the panel.
    [[nodiscard]] virtual char const* getSource() const = 0;
    //! @return Trunk height now (ground truth).
    [[nodiscard]] virtual robotik::Length getHeight() const = 0;
    //! @return How far the duck went in the plane since the reset.
    [[nodiscard]] virtual robotik::Length getDistance() const = 0;
    //! Makes the duck quack. RobotIK has no audio: the default only
    //! accepts, and the panel shows the sound. Pollen plays it on the
    //! speaker of the computer (robot.sound).
    virtual robotik::Result<void> quack(std::string_view /*p_tag*/)
    {
        return robotik::success();
    }
    //! @return True when another program simulates the duck and can show
    //! it in its own window (see openViewer).
    [[nodiscard]] virtual bool hasViewer() const
    {
        return false;
    }
    //! Starts the other simulator with its window, apart from RobotIK.
    //! Returns at once; @ref pollViewer tells when it is ready.
    virtual robotik::Result<void> openViewer()
    {
        return robotik::failure("RobotIK itself simulates this duck");
    }
    //! @return One line on the start of the other simulator, or empty.
    [[nodiscard]] virtual std::string pollViewer()
    {
        return {};
    }

    //! Starts the activity skill @p p_name; it preempts Walk until it ends.
    //! A running activity is cancelled first.
    void startActivity(robotik::Simulation& p_simulation,
                       std::string_view p_name);
    //! Cancels the running activity, if any: Walk takes the body again.
    void cancelActivity(robotik::Simulation& p_simulation);
    //! @return Name of the running activity, or empty.
    [[nodiscard]] std::string_view
    getActivity(robotik::Simulation const& p_simulation) const;

    //! Changes the command of the Walk skill (applied at its next tick).
    void setCommand(robotik::PlanarVelocity p_command)
    {
        m_command = p_command;
    }
    //! @return Command of the Walk skill.
    [[nodiscard]] robotik::PlanarVelocity const& getCommand() const
    {
        return m_command;
    }
    //! Changes the head command (applied at the next tick of a walk).
    void setHead(DuckHead p_head)
    {
        m_head = p_head;
    }
    //! @return Head command.
    [[nodiscard]] DuckHead const& getHead() const
    {
        return m_head;
    }
    //! @return Commanded forward speed (m/s), oldest first.
    [[nodiscard]] std::span<float const> getCommandedSpeeds() const
    {
        return m_commanded;
    }
    //! @return Measured forward speed in the trunk frame (m/s), oldest first.
    [[nodiscard]] std::span<float const> getMeasuredSpeeds() const
    {
        return m_measured;
    }
    //! @return Last error of the link to the duck, or empty.
    [[nodiscard]] std::string const& getError() const
    {
        return m_error;
    }

protected:

    //! Builds the walk skill of this duck following @p p_command forever.
    using WalkFactory = std::function<std::unique_ptr<robotik::Skill>(
        robotik::PlanarVelocity const& p_command)>;

    //! Adds one skill per activity, above Walk on the same resources.
    //! @param p_walk Spec of the Walk skill (name, priority, resources).
    void addActivities(robotik::SkillScheduler& p_skills,
                       robotik::SkillSpec const& p_walk,
                       WalkFactory const& p_factory);
    //! Reads the head pose of the parameters (neck_pitch, head_pitch,
    //! head_yaw, head_roll in rad; 0 by default).
    void readHead(robotik::ConfigNode const& p_parameters);
    //! Clears the speed curves (at a reset), from the pose @p p_base.
    void restartSpeeds(robotik::Seconds p_time, robotik::Pose const& p_base);
    //! Adds a point to the speed curves each 0.1 s (from the truth: shown,
    //! never given to a skill).
    void sampleSpeeds(robotik::Seconds p_time, robotik::Pose const& p_base);

    //! Read by the Walk skill (by reference); starts from the parameters.
    robotik::PlanarVelocity m_command{};
    //! Read by the walk skills and the transport at each tick.
    DuckHead m_head{};
    //! Command of the running activity, read by its walk.
    robotik::PlanarVelocity m_activity{};
    //! Last error of the link, empty while it works.
    std::string m_error;

private:

    //! True while an activity skill drives: the curve shows its command.
    bool m_in_activity = false;
    std::vector<float> m_commanded;
    std::vector<float> m_measured;
    robotik::Seconds m_last_time{};
    robotik::Pose m_last_base{};
};
