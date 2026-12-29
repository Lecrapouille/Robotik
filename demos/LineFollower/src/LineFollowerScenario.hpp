// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "Base.hpp"
#include "Floor.hpp"
#include "Skills.hpp"
#include "Track.hpp"

#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Simulation/Package/ScenarioHooks.hpp"

#include <optional>

#include <cstdint>

namespace robotik
{
class KinematicBase;
} // namespace robotik
#include <memory>
#include <vector>

class LineFollowerScenario final: public robotik::ScenarioHooks
{
public:

    explicit LineFollowerScenario(double p_laps = 1.0);

    void setup(robotik::SimulatedMission& p_mission) override;
    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    void act(robotik::RobotContext& p_context, robotik::Seconds p_dt) override;
    void observe(robotik::SimulatedMission const& p_mission,
                 robotik::Seconds p_dt) override;
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;

    [[nodiscard]] Track const& track() const
    {
        return m_track;
    }

    [[nodiscard]] FloorMap const& floor() const
    {
        return *m_floor;
    }

    // @return Where the robot really is (simulation truth), once set up.
    [[nodiscard]] std::optional<Pose2> truth() const;

    [[nodiscard]] Navigation const& navigation() const
    {
        return *m_navigation;
    }

    [[nodiscard]] double followProgress() const;

    [[nodiscard]] std::vector<Pose2> const& truthPath() const
    {
        return m_truth_path;
    }

    [[nodiscard]] std::vector<Pose2> const& estimatePath() const
    {
        return m_estimate_path;
    }

    [[nodiscard]] double fixErrorMean() const;
    [[nodiscard]] double fixErrorMax() const
    {
        return m_fix_error_max;
    }

    [[nodiscard]] double crossTrackMax() const
    {
        return m_cross_max;
    }

private:

    void placeTags();
    void bindCamera(robotik::SimulatedMission& p_mission);

private:

    double m_laps;
    Track m_track;
    std::vector<FloorTag> m_tags;
    std::unique_ptr<FloorMap> m_floor;
    std::unique_ptr<FloorCamera> m_source;
    // The robot, its wheels and the backend that moves it without physics.
    robotik::RobotRuntime* m_runtime = nullptr;
    robotik::MobileBase* m_base = nullptr;
    robotik::KinematicBase* m_backend = nullptr;
    std::unique_ptr<Navigation> m_navigation;
    robotik::SkillId m_follow = robotik::NO_SKILL;
    FollowLineSkill const* m_follow_skill = nullptr;
    std::uint32_t m_steps = 0;
    double m_following = 0.0;
    bool m_was_following = false;
    double m_cross_sum = 0.0;
    double m_cross_max = 0.0;
    std::size_t m_cross_count = 0;
    double m_fix_error_sum = 0.0;
    double m_fix_error_max = 0.0;
    std::size_t m_fix_count = 0;
    std::vector<Pose2> m_truth_path;
    std::vector<Pose2> m_estimate_path;
};
