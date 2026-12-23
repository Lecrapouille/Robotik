// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "LineFollowerLogic.hpp"

#include "Vision.hpp"

#include "RobotIK/Autonomy/Perception/Localization.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Robot/Resources.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Simulation/Backends/Kinematic/KinematicBase.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

#include <cmath>
#include <numbers>
#include <stdexcept>

#define TAG_SIZE_M 0.16
#define TAG_OFFSET_M 0.30
#define FOLLOW_SPEED 0.30
#define CROSS_TRACK_SETTLE_S 2.0
#define CAMERA_PITCH_DEG 40.0
#define SKILL_PRIORITY 100

// -----------------------------------------------------------------------------
LineFollowerLogic::LineFollowerLogic(double p_laps) : m_laps(p_laps)
{
    placeTags();
    m_floor = std::make_unique<FloorMap>(
        m_track, m_tags, robotik::Length(TAG_SIZE_M));
}

// -----------------------------------------------------------------------------
void LineFollowerLogic::placeTags()
{
    int const count = 12;
    for (int id = 0; id < count; ++id)
    {
        Track::Point const p = m_track.at(robotik::Length(
            (id + 0.5) * m_track.getPerimeter().value() / count));
        double const side = (id % 2 == 0) ? TAG_OFFSET_M : -TAG_OFFSET_M;
        m_tags.push_back(
            { id,
              robotik::Length(p.x.value() + side * std::sin(p.heading.value())),
              robotik::Length(p.y.value() -
                              side * std::cos(p.heading.value())) });
    }
}

// -----------------------------------------------------------------------------
void LineFollowerLogic::bindCamera(robotik::SimulatedMission& p_mission)
{
    // The camera of the world file (worlds/line_track.world.yaml): the
    // runtime gives it writable, to set its mount and its picture source.
    robotik::Camera* camera =
        p_mission.cell().runtime().getSensors().find<robotik::Camera>(
            "front_camera");
    if (camera == nullptr)
    {
        throw std::runtime_error("Line follower needs its front_camera");
    }
    double const pitch = CAMERA_PITCH_DEG * std::numbers::pi / 180.0;
    double const c = std::cos(pitch);
    double const s = std::sin(pitch);
    camera->setMount(robotik::Pose{
        { 0.2, 0.0, 0.2 },
        robotik::Quaternion::fromBasis(
            { 0.0, -1.0, 0.0 }, { -s, 0.0, -c }, { c, 0.0, -s }) });
    m_source = std::make_unique<FloorCamera>(*m_floor, *m_runtime);
    camera->setSource(m_source.get());
    camera->onFrame(
        [this, &p_mission](robotik::CameraFrame const& p_frame)
        {
            if (auto fix = robotik::localize(
                    p_mission.perception().detections(), m_floor->landmarks());
                fix && m_navigation->fix(*fix, p_frame.stamp))
            {
                Pose2 const truth = toPose2(m_runtime->getTrueBase().pose);
                double const error =
                    std::hypot(fix->pose.position.x - truth.x.value(),
                               fix->pose.position.y - truth.y.value());
                m_fix_error_sum += error;
                m_fix_error_max = std::max(m_fix_error_max, error);
                ++m_fix_count;
            }
        });
}

// -----------------------------------------------------------------------------
void LineFollowerLogic::setup(robotik::SimulatedMission& p_mission)
{
    m_runtime = &p_mission.cell().runtime();
    robotik::Robot& robot = m_runtime->robot();
    m_base = robot.findActuator<robotik::MobileBase>("drive");
    if (m_base == nullptr)
    {
        throw std::runtime_error(
            "Line follower needs the mobile base actuator 'drive'");
    }
    // Wheels without slip, 50 ms behind their commands, no physics engine.
    std::vector<std::string> joints;
    for (robotik::JointId const id : m_base->getJoints())
    {
        joints.push_back(robot.getJoints().getName(id));
    }
    auto backend = std::make_unique<robotik::KinematicBase>(
        m_base->getLayout(), std::move(joints), robotik::Seconds(0.05));
    m_backend = backend.get();
    m_runtime->connect(std::move(backend));

    p_mission.perception().add<AprilTagDetector>(robotik::Length(TAG_SIZE_M));
    p_mission.perception().add<LineDetector>();
    bindCamera(p_mission);

    m_navigation = std::make_unique<Navigation>(m_track);

    robotik::ResourceManager& resources = p_mission.cell().getResources();
    robotik::SkillSpec describe;
    describe.priority = SKILL_PRIORITY;
    describe.resources = { resources.require("drive"),
                           resources.require("front_camera",
                                             robotik::Access::Shared) };

    Wheels const wheels{ *m_base };
    describe.name = "Localize";
    p_mission.skills().add<LocalizeSkill>(describe, wheels, *m_navigation);
    describe.name = "ReachLine";
    p_mission.skills().add<ReachLineSkill>(describe, wheels, *m_navigation);
    describe.name = "FollowLine";
    m_follow = p_mission.skills().add<FollowLineSkill>(describe,
                                                       wheels,
                                                       *m_navigation,
                                                       p_mission.perception(),
                                                       m_laps,
                                                       FOLLOW_SPEED);
    m_follow_skill = &static_cast<FollowLineSkill const&>(
        p_mission.skills().skill(m_follow));

    // The track on the ground, for the eye: data in the world.
    robotik::Image const& image = m_floor->image();
    robotik::Length const width(image.getWidth() * 0.004);
    robotik::Length const height(image.getHeight() * 0.004);
    p_mission.cell().paintGround(image, width, height);
}

// -----------------------------------------------------------------------------
void LineFollowerLogic::reset(robotik::SimulatedMission& p_mission,
                              robotik::Seed p_seed)
{
    robotik::Random start(p_seed.derive("start"));
    Track::Point const near = m_track.at(
        robotik::Length(start.uniform(0.0, m_track.getPerimeter().value())));
    double const offset = start.uniform(-0.3, 0.3);
    Pose2 const pose{ robotik::Length(near.x.value() -
                                      offset * std::sin(near.heading.value())),
                      robotik::Length(near.y.value() +
                                      offset * std::cos(near.heading.value())),
                      robotik::Radians(near.heading.value() +
                                       start.uniform(-0.8, 0.8)) };

    // The robot file is wrong by a factor: radius within 3 %, track within
    // 5 %. The real wheels are the file divided by it. The robot commands and
    // estimates with the file, so its odometry drifts. Before the start
    // pose: it resets the backend.
    robotik::Random calibration(p_seed.derive("odometry"));
    double const radius = 1.0 + calibration.uniform(-0.03, 0.03);
    double const track = 1.0 + calibration.uniform(-0.05, 0.05);
    robotik::WheelLayout const& nominal = m_base->getLayout();
    std::vector<robotik::WheelLayout::Wheel> wheels;
    for (std::size_t i = 0; i < nominal.countWheels(); ++i)
    {
        robotik::WheelLayout::Wheel wheel = nominal.getWheel(i);
        wheel.radius /= radius;
        wheel.y /= track;
        wheels.push_back(wheel);
    }
    m_backend->setLayout(
        robotik::require(robotik::WheelLayout::create(wheels)));
    p_mission.cell().runtime().setStartPose(toPose(pose));

    m_navigation->restart(Pose2{});

    m_following = 0.0;
    m_was_following = false;
    m_cross_sum = 0.0;
    m_cross_max = 0.0;
    m_cross_count = 0;
    m_fix_error_sum = 0.0;
    m_fix_error_max = 0.0;
    m_fix_count = 0;
    m_steps = 0;
    m_truth_path.clear();
    m_estimate_path.clear();
}

// -----------------------------------------------------------------------------
void LineFollowerLogic::act(robotik::RobotContext& /*p_context*/,
                            robotik::Seconds p_dt)
{
    // Odometry: what the robot measures of its own wheels.
    if (m_base != nullptr && m_navigation != nullptr)
    {
        m_navigation->odometry(m_base->getVelocity(), p_dt);
        // What the skills read with Robot::getBase (localization: plugin).
        m_runtime->estimateBase(m_navigation->wheels.getState());
    }
}

// -----------------------------------------------------------------------------
void LineFollowerLogic::observe(robotik::SimulatedMission const& p_mission,
                                robotik::Seconds p_dt)
{
    if (m_base == nullptr || m_navigation == nullptr)
    {
        return;
    }
    robotik::SkillScheduler const& skills = p_mission.skills();
    bool const following =
        m_follow != robotik::NO_SKILL &&
        skills.state(m_follow) == robotik::SkillState::Running;
    if (following)
    {
        if (!m_was_following)
        {
            m_cross_sum = 0.0;
            m_cross_max = 0.0;
            m_cross_count = 0;
        }
        m_was_following = true;
        m_following += p_dt.value();
    }
    else
    {
        m_following = 0.0;
        m_was_following = false;
    }
    if (m_following > CROSS_TRACK_SETTLE_S)
    {
        Pose2 const truth = toPose2(m_runtime->getTrueBase().pose);
        double const ax =
            truth.x.value() + AXLE_M * std::cos(truth.yaw.value());
        double const ay =
            truth.y.value() + AXLE_M * std::sin(truth.yaw.value());
        Track::Point const on =
            m_track.closest(robotik::Length(ax), robotik::Length(ay));
        double const error = std::hypot(ax - on.x.value(), ay - on.y.value());
        m_cross_sum += error;
        m_cross_max = std::max(m_cross_max, error);
        ++m_cross_count;
    }
    if (++m_steps % 5U == 0U)
    {
        m_truth_path.push_back(toPose2(m_runtime->getTrueBase().pose));
        m_estimate_path.push_back(m_navigation->estimate());
    }
}

// -----------------------------------------------------------------------------
void LineFollowerLogic::measure(robotik::SimulatedMission const& /*p_mission*/,
                                robotik::Metrics& p_metrics) const
{
    p_metrics.set("laps", followProgress() / m_track.getPerimeter().value());
    p_metrics.set("cross_track.max", m_cross_max);
    p_metrics.set("cross_track.mean",
                  m_cross_count > 0U
                      ? m_cross_sum / static_cast<double>(m_cross_count)
                      : 0.0);
    p_metrics.set("fix.error.mean", fixErrorMean());
    p_metrics.set("fix.error.max", m_fix_error_max);
    if (m_navigation)
    {
        p_metrics.set("fixes", static_cast<double>(m_navigation->fixes));
        p_metrics.set("fixes.rejected",
                      static_cast<double>(m_navigation->rejected));
    }
}

// -----------------------------------------------------------------------------
std::optional<Pose2> LineFollowerLogic::truth() const
{
    if (m_runtime == nullptr)
    {
        return std::nullopt;
    }
    return toPose2(m_runtime->getTrueBase().pose);
}

// -----------------------------------------------------------------------------
double LineFollowerLogic::followProgress() const
{
    return m_follow_skill != nullptr ? m_follow_skill->progress() : 0.0;
}

// -----------------------------------------------------------------------------
double LineFollowerLogic::fixErrorMean() const
{
    return m_fix_count > 0U ? m_fix_error_sum / static_cast<double>(m_fix_count)
                            : 0.0;
}
