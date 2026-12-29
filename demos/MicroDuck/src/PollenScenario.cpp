// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. See LICENSING.md for details.

#include "PollenScenario.hpp"

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Simulation/Backends/External/ExternalWorld.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Robot/Actuators.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <stdexcept>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

extern char** environ;

//! Shortest wall time between two reads of the body (s): 100 Hz, above the
//! 50 Hz of Pollen's policy.
#define READ_PERIOD_S 0.01
//! Longest gap between two samples taken as mission time (s); a longer one is
//! a pause of RobotIK, replaced by one policy period (STEP_S).
#define MAX_GAP_S 0.5
#define STEP_S 0.02

// ****************************************************************************
//! The skill writes velocity; faults replace it with a stop before transport.
class PollenDrive final: public robotik::Actuator
{
public:

    // -----------------------------------------------------------------------------
    explicit PollenDrive(std::string p_name) : Actuator(std::move(p_name)) {}

    // -----------------------------------------------------------------------------
    void disable(robotik::Robot&) noexcept override
    {
        m_command = {};
        m_head = {};
    }
    // -----------------------------------------------------------------------------
    void setCommand(robotik::PlanarVelocity p_command)
    {
        checkWriter();
        m_command = p_command;
    }
    // -----------------------------------------------------------------------------
    [[nodiscard]] robotik::PlanarVelocity const& getCommand() const
    {
        return m_command;
    }
    // -----------------------------------------------------------------------------
    void setHead(DuckHead const& p_head)
    {
        checkWriter();
        m_head = p_head;
    }
    // -----------------------------------------------------------------------------
    [[nodiscard]] DuckHead const& getHead() const
    {
        return m_head;
    }

private:

    robotik::PlanarVelocity m_command{};
    DuckHead m_head{};
};

// ****************************************************************************
//! A velocity request through the robot API, with no simulator measurements.
class PollenWalk final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    PollenWalk(PollenDrive& p_drive,
               robotik::PlanarVelocity const& p_command,
               DuckHead const& p_head,
               robotik::Seconds p_duration)
        : m_drive(p_drive), m_command(p_command), m_head(p_head), m_duration(p_duration)
    {
    }

    // -----------------------------------------------------------------------------
    void reset() override
    {
        m_elapsed = robotik::Seconds{};
    }

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext& /*p_context*/,
                         robotik::Seconds p_dt) override
    {
        m_elapsed = m_elapsed + p_dt;
        if (m_duration.value() > 0.0 && m_elapsed >= m_duration)
        {
            m_drive.setCommand({});
            return robotik::Status::SUCCESS;
        }
        m_drive.setCommand(m_command);
        m_drive.setHead(m_head);
        return robotik::Status::RUNNING;
    }

    // -----------------------------------------------------------------------------
    void cancel(robotik::RobotContext& /*p_context*/) override
    {
        m_drive.setCommand({});
    }

private:

    PollenDrive& m_drive;
    robotik::PlanarVelocity const& m_command;
    DuckHead const& m_head;
    robotik::Seconds m_duration;
    robotik::Seconds m_elapsed{};
};

// -----------------------------------------------------------------------------
void PollenScenario::setup(robotik::SimulatedMission& p_mission)
{
    if (p_mission.cell().getDesc().physics.backend !=
        robotik::PhysicsSpec::Backend::External)
    {
        throw std::invalid_argument(
            "Pollen scenarios require physics.backend: external");
    }
    m_robot = robotik::onlyRobot(p_mission.cell().getDesc()).id;
    auto& runtime = p_mission.cell().requireRuntime(m_robot);
    auto const& joints = runtime.robot().getJoints();
    for (std::size_t i = 0; i < PollenLink::JOINTS.size(); ++i)
    {
        // The current RobotIK model has fourteen joints; the wire adds mouth.
        if (PollenLink::JOINTS[i] != "mouth")
        {
            (void)joints.requireRevolute(PollenLink::JOINTS[i]);
            m_joints.emplace_back(PollenLink::JOINTS[i], i);
        }
    }
    auto& drive = runtime.addActuator<PollenDrive>("pollen_drive");
    auto const& parameters = p_mission.getParameters();
    m_socket = parameters.text("robot_socket",
                               ".cache/microduck-env/state/duck-a.sock");
    m_launcher = parameters.text("launcher", ".cache/microduck-env/duck-sim");
    m_launch_log = parameters.text("launcher_log",
                                   ".cache/microduck-env/robotik-launch.log");
    auto const port = robotik::require(parameters.count("body_port", 7801U));
    if (port == 0U || port > 65535U)
    {
        throw std::invalid_argument("body_port must be between 1 and 65535");
    }
    m_port = static_cast<unsigned short>(port);
    m_command = {
        robotik::require(parameters.quantity("vx", robotik::LinearVelocity{})),
        robotik::require(parameters.quantity("vy", robotik::LinearVelocity{})),
        robotik::require(
            parameters.quantity("yaw_rate", robotik::AngularVelocity{}))
    };
    robotik::Seconds const duration = robotik::require(
        parameters.quantity("walk_duration", robotik::Seconds{}));
    if (!std::isfinite(duration.value()) || duration.value() < 0.0)
    {
        throw std::invalid_argument(
            "walk_duration must be finite and nonnegative");
    }
    readHead(parameters);
    robotik::SkillSpec skill;
    skill.name = "Walk";
    skill.priority = robotik::priority::TASK;
    skill.resources = { runtime.getResources().require("pollen_drive") };
    p_mission.skills().add<PollenWalk>(skill, drive, m_command, m_head, duration);
    addActivities(p_mission.skills(),
                  skill,
                  [this, &drive](robotik::PlanarVelocity const& p_command)
                  {
                      return std::make_unique<PollenWalk>(
                          drive, p_command, m_head, robotik::Seconds{});
                  });
}

// -----------------------------------------------------------------------------
void PollenScenario::reset(robotik::SimulatedMission& p_mission, robotik::Seed)
{
    auto& world = *p_mission.cell().external();
    world.clear();
    m_error.clear();
    m_published = false;
    m_last = robotik::Seconds{};
    m_displacement = robotik::Length{};
    auto& drive =
        p_mission.cell().requireRobot(m_robot).requireActuator<PollenDrive>(
            "pollen_drive");
    drive.setCommand({});
    drive.setHead({});
    // A missing simulator is a failed run (duck.connected = 0), not a load
    // error: the panel can start it, then a Replay connects.
    robotik::Result<PollenLink::Sample> sample =
        [this]() -> robotik::Result<PollenLink::Sample>
    {
        ROBOTIK_TRY(m_link.open(m_socket, m_port));
        return m_link.read();
    }();
    if (!sample)
    {
        m_error = sample.error();
        m_link.close();
        world.setHealth(m_robot, false, m_error);
        m_height = robotik::Length{};
        m_min_height = m_height;
        restartSpeeds(robotik::Seconds{}, robotik::Pose{});
        p_mission.cell().requireRuntime(m_robot).reset();
        return;
    }
    m_origin = sample.value().time;
    m_start = sample.value().base.position;
    m_height = robotik::Length(m_start.z);
    m_min_height = m_height;
    receive(p_mission, sample.value());
    p_mission.cell().requireRuntime(m_robot).reset();
    restartSpeeds(robotik::Seconds{}, sample.value().base);
}

// -----------------------------------------------------------------------------
void PollenScenario::receive(robotik::SimulatedMission& p_mission,
                          PollenLink::Sample const& p_sample)
{
    auto& world = *p_mission.cell().external();
    world.setTime(p_sample.time - m_origin);
    world.setBase(m_robot, p_sample.base);
    for (auto const& [name, index] : m_joints)
    {
        world.setJoint(m_robot, name, p_sample.positions[index].value());
    }
}

// -----------------------------------------------------------------------------
void PollenScenario::advance(robotik::Simulation& p_simulation,
                          robotik::Seconds /*p_dt*/)
{
    if (p_simulation.finished())
    {
        return;
    }
    if (!m_link.isOpen())
    {
        // Publish the failed link once; no simulation time is invented.
        if (!m_published)
        {
            m_published = true;
            p_simulation.step(robotik::Seconds(0.02));
        }
        return;
    }
    // Transport pacing only, never a decision: the body is a snapshot of a
    // world that runs in real time, a faster read gives the same sample.
    // The window host calls at its frame rate (above the period): no wait.
    // The headless host calls without pause: the wait paces it.
    auto const period = std::chrono::duration<double>(READ_PERIOD_S);
    auto const next =
        m_last_read +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
    std::this_thread::sleep_until(next);
    m_last_read = std::chrono::steady_clock::now();
    auto const received = m_link.read();
    if (!received)
    {
        loseLink(p_simulation, received.error());
        return;
    }
    auto const& sample = received.value();
    auto const elapsed = sample.time - m_origin;
    if (elapsed < m_last)
    {
        loseLink(p_simulation,
                 "Pollen simulator restarted; replay the RobotIK scenario");
        return;
    }
    if (elapsed == m_last)
    {
        return;
    }
    if ((elapsed - m_last).value() > MAX_GAP_S)
    {
        // RobotIK was paused while Pollen ran on: the pause is not mission
        // time. Shift the origin so this sample is one step after the last.
        m_origin = m_origin + (elapsed - m_last) - robotik::Seconds(STEP_S);
    }
    auto const step = sample.time - m_origin - m_last;
    receive(p_simulation.mission(), sample);
    p_simulation.step(step);
    m_last = m_last + step;
    auto const& drive =
        p_simulation.cell().requireRobot(m_robot).requireActuator<PollenDrive>(
            "pollen_drive");
    bool const finished = p_simulation.finished();
    auto sent =
        m_link.move(finished ? robotik::PlanarVelocity{} : drive.getCommand());
    if (sent)
    {
        DuckHead const head = finished ? DuckHead{} : drive.getHead();
        sent = m_link.head({ head.neck_pitch,
                             head.head_pitch,
                             head.head_yaw,
                             head.head_roll });
    }
    if (!sent)
    {
        loseLink(p_simulation, sent.error());
    }
}

// -----------------------------------------------------------------------------
void PollenScenario::loseLink(robotik::Simulation& p_simulation,
                           std::string p_error)
{
    m_error = std::move(p_error);
    m_link.close();
    m_published = true;
    p_simulation.cell().external()->setHealth(m_robot, false, m_error);
    // Read the failed health and publish the disconnected metric. The external
    // timestamp stays at its last sample; no simulation time is invented.
    p_simulation.step(robotik::Seconds(0.02));
}

// -----------------------------------------------------------------------------
void PollenScenario::stop() noexcept
{
    m_link.close();
}

// -----------------------------------------------------------------------------
void PollenScenario::observe(robotik::SimulatedMission const& p_mission,
                          robotik::Seconds)
{
    if (!m_link.isOpen())
    {
        return;
    }
    auto const base = p_mission.cell().requirePose(m_robot);
    m_height = robotik::Length(base.position.z);
    m_min_height = std::min(m_min_height, m_height);
    m_displacement = robotik::Length(
        std::hypot(base.position.x - m_start.x, base.position.y - m_start.y));
    sampleSpeeds(p_mission.cell().time(), base);
}

// -----------------------------------------------------------------------------
void PollenScenario::measure(robotik::SimulatedMission const&,
                          robotik::Metrics& p_metrics) const
{
    p_metrics.set("duck.height_min", m_min_height.value());
    p_metrics.set("duck.displacement", m_displacement.value());
    p_metrics.set("duck.connected", m_error.empty() ? 1.0 : 0.0);
}

// -----------------------------------------------------------------------------
PollenScenario::~PollenScenario()
{
    // The Pollen simulator lives on; only reap its launcher if it ended.
    if (m_launch > 0)
    {
        (void)waitpid(m_launch, nullptr, WNOHANG);
    }
}

// -----------------------------------------------------------------------------
robotik::Result<void> PollenScenario::openViewer()
{
    if (m_launch > 0)
    {
        return robotik::failure("the Pollen simulator is already starting");
    }
    // `up` stops the running simulator first: say goodbye to it.
    m_link.close();
    posix_spawn_file_actions_t files;
    posix_spawn_file_actions_init(&files);
    posix_spawn_file_actions_addopen(&files,
                                     STDOUT_FILENO,
                                     m_launch_log.c_str(),
                                     O_WRONLY | O_CREAT | O_TRUNC,
                                     0644);
    posix_spawn_file_actions_adddup2(&files, STDOUT_FILENO, STDERR_FILENO);
    posix_spawn_file_actions_addopen(
        &files, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
    posix_spawnattr_t attributes;
    posix_spawnattr_init(&attributes);
    // Its own session: closing RobotIK does not close the Pollen window.
    posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSID);
    std::vector<std::string> environment{ "DUCK_SIM_VIEWER=1" };
    for (char** variable = environ; *variable != nullptr; ++variable)
    {
        if (std::strncmp(*variable, "DUCK_SIM_VIEWER=", 16) != 0)
        {
            environment.emplace_back(*variable);
        }
    }
    std::vector<char*> envp;
    for (std::string& variable : environment)
    {
        envp.push_back(variable.data());
    }
    envp.push_back(nullptr);
    std::string launcher = m_launcher;
    std::string up = "up";
    char* argv[] = { launcher.data(), up.data(), nullptr };
    int const error = posix_spawn(
        &m_launch, launcher.c_str(), &files, &attributes, argv, envp.data());
    posix_spawn_file_actions_destroy(&files);
    posix_spawnattr_destroy(&attributes);
    if (error != 0)
    {
        m_launch = -1;
        return robotik::failure("cannot start " + m_launcher + ": " +
                                std::strerror(error));
    }
    m_launch_status = -1;
    return robotik::success();
}

// -----------------------------------------------------------------------------
std::string PollenScenario::pollViewer()
{
    if (m_launch > 0)
    {
        int status = 0;
        if (waitpid(m_launch, &status, WNOHANG) != m_launch)
        {
            return "Pollen simulator starting (log: " + m_launch_log + ")";
        }
        m_launch = -1;
        m_launch_status =
            WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
    }
    if (m_launch_status == 0)
    {
        return m_link.isOpen()
                   ? std::string()
                   : "Pollen simulator ready: Replay (Ctrl+R) to connect";
    }
    if (m_launch_status > 0)
    {
        return "Pollen simulator failed to start (exit " +
               std::to_string(m_launch_status) + "): see " + m_launch_log;
    }
    return {};
}

// -----------------------------------------------------------------------------
robotik::Result<void> PollenScenario::quack(std::string_view p_tag)
{
    if (!m_link.isOpen())
    {
        return robotik::failure("not connected to Pollen: no sound");
    }
    return m_link.sound(p_tag);
}
