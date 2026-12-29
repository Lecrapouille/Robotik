// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. See LICENSING.md for details.

#include "DuckDriver.hpp"

#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <cmath>
#include <numbers>

//! Time between two points of the speed curves (s).
#define SPEED_PERIOD_S 0.1
//! Priority of the activities: above Walk, so they preempt it.
#define ACTIVITY_PRIORITY_BOOST 50

// ****************************************************************************
//! Plays the moves of an activity: writes the command of each move, then
//! ticks the walk skill of the duck that follows it.
// ****************************************************************************
class ActivitySkill final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    ActivitySkill(std::vector<DuckDriver::Move> p_moves,
                  robotik::PlanarVelocity& p_command,
                  bool& p_active,
                  std::unique_ptr<robotik::Skill> p_walk)
        : m_moves(std::move(p_moves)),
          m_command(p_command),
          m_active(p_active),
          m_walk(std::move(p_walk))
    {
    }

    // -----------------------------------------------------------------------------
    void reset() override
    {
        m_elapsed = robotik::Seconds{};
        m_walk->reset();
    }

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override
    {
        robotik::Seconds start{};
        for (DuckDriver::Move const& move : m_moves)
        {
            if (m_elapsed < start + move.duration)
            {
                m_command = move.command;
                m_active = true;
                m_elapsed = m_elapsed + p_dt;
                robotik::Status const status = m_walk->tick(p_context, p_dt);
                if (status == robotik::Status::FAILURE)
                {
                    m_active = false;
                }
                return status == robotik::Status::FAILURE
                           ? robotik::Status::FAILURE
                           : robotik::Status::RUNNING;
            }
            start = start + move.duration;
        }
        m_command = {};
        m_active = false;
        return robotik::Status::SUCCESS;
    }

    // -----------------------------------------------------------------------------
    void cancel(robotik::RobotContext& p_context) override
    {
        m_command = {};
        m_active = false;
        m_walk->cancel(p_context);
    }

private:

    std::vector<DuckDriver::Move> m_moves;
    robotik::PlanarVelocity& m_command;
    bool& m_active;
    std::unique_ptr<robotik::Skill> m_walk;
    robotik::Seconds m_elapsed{};
};

// -----------------------------------------------------------------------------
std::span<DuckDriver::Activity const> DuckDriver::activities()
{
    using robotik::AngularVelocity;
    using robotik::LinearVelocity;
    using robotik::Seconds;
    constexpr double PI = std::numbers::pi;
    // Speeds stay inside max_command of the policy (0.4, 0.3, 1.0); below
    // about 0.2 m/s forward the policy stands instead of walking.
    robotik::PlanarVelocity const forward{ LinearVelocity(0.3), {}, {} };
    robotik::PlanarVelocity const left{ {}, {}, AngularVelocity(0.8) };
    Seconds const quarter(PI / 2.0 / 0.8);
    static std::vector<Activity> const ACTIVITIES{
        { "Spin", { { left, Seconds(2.0 * PI / 0.8) } } },
        { "Square",
          { { forward, Seconds(2.0) },
            { left, quarter },
            { forward, Seconds(2.0) },
            { left, quarter },
            { forward, Seconds(2.0) },
            { left, quarter },
            { forward, Seconds(2.0) },
            { left, quarter } } },
        { "Circle",
          { { { LinearVelocity(0.25), {}, AngularVelocity(0.5) },
              Seconds(2.0 * PI / 0.5) } } },
        { "Side steps",
          { { { {}, LinearVelocity(0.2), {} }, Seconds(2.0) },
            { { {}, LinearVelocity(-0.2), {} }, Seconds(2.0) } } },
    };
    return ACTIVITIES;
}

// -----------------------------------------------------------------------------
std::span<DuckDriver::Sound const> DuckDriver::sounds()
{
    // Tags of Pollen's voice bank (SoundTag of duck-ipc-proto).
    static constexpr Sound SOUNDS[] = {
        { "chirp", "Quack" }, { "greet", "Hello" }, { "inquire", "Ask" },
        { "alarm", "Honk" },  { "coo", "Coo" },     { "bwep", "Bwep" },
    };
    return SOUNDS;
}

// -----------------------------------------------------------------------------
void DuckDriver::addActivities(robotik::SkillScheduler& p_skills,
                               robotik::SkillSpec const& p_walk,
                               WalkFactory const& p_factory)
{
    for (Activity const& activity : activities())
    {
        robotik::SkillSpec spec = p_walk;
        spec.name = std::string(activity.name);
        spec.priority = p_walk.priority + ACTIVITY_PRIORITY_BOOST;
        // Started from the panel: it never waits behind Walk.
        spec.wait = false;
        p_skills.add<ActivitySkill>(spec,
                                    activity.moves,
                                    m_activity,
                                    m_in_activity,
                                    p_factory(m_activity));
    }
}

// -----------------------------------------------------------------------------
void DuckDriver::startActivity(robotik::Simulation& p_simulation,
                               std::string_view p_name)
{
    cancelActivity(p_simulation);
    (void)p_simulation.mission().skills().request(p_name);
}

// -----------------------------------------------------------------------------
void DuckDriver::cancelActivity(robotik::Simulation& p_simulation)
{
    robotik::SkillScheduler& skills = p_simulation.mission().skills();
    for (Activity const& activity : activities())
    {
        skills.cancelAll(skills.find(activity.name));
    }
}

// -----------------------------------------------------------------------------
std::string_view
DuckDriver::getActivity(robotik::Simulation const& p_simulation) const
{
    robotik::SkillScheduler const& skills = p_simulation.mission().skills();
    for (Activity const& activity : activities())
    {
        robotik::SkillState const state =
            skills.state(skills.find(activity.name));
        if (state == robotik::SkillState::Waiting ||
            state == robotik::SkillState::Running)
        {
            return activity.name;
        }
    }
    return {};
}

// -----------------------------------------------------------------------------
void DuckDriver::restartSpeeds(robotik::Seconds p_time,
                               robotik::Pose const& p_base)
{
    m_commanded.clear();
    m_measured.clear();
    m_last_time = p_time;
    m_last_base = p_base;
    m_in_activity = false;
    m_activity = {};
}

// -----------------------------------------------------------------------------
void DuckDriver::sampleSpeeds(robotik::Seconds p_time,
                              robotik::Pose const& p_base)
{
    double const dt = (p_time - m_last_time).value();
    if (dt < SPEED_PERIOD_S)
    {
        return;
    }
    // Displacement projected on the heading at the start of the interval.
    double const heading = robotik::yaw(m_last_base.rotation).value();
    double const dx = p_base.position.x - m_last_base.position.x;
    double const dy = p_base.position.y - m_last_base.position.y;
    double const speed = (dx * std::cos(heading) + dy * std::sin(heading)) / dt;
    robotik::PlanarVelocity const& shown =
        m_in_activity ? m_activity : m_command;
    if (m_measured.size() == HISTORY)
    {
        m_measured.erase(m_measured.begin());
        m_commanded.erase(m_commanded.begin());
    }
    m_measured.push_back(static_cast<float>(speed));
    m_commanded.push_back(static_cast<float>(shown.forward.value()));
    m_last_time = p_time;
    m_last_base = p_base;
}

// -----------------------------------------------------------------------------
void DuckDriver::readHead(robotik::ConfigNode const& p_parameters)
{
    auto angle = [&](char const* p_name)
    {
        return robotik::require(
            p_parameters.quantity(p_name, robotik::Radians{}));
    };
    m_head = { angle("neck_pitch"),
               angle("head_pitch"),
               angle("head_yaw"),
               angle("head_roll") };
}
