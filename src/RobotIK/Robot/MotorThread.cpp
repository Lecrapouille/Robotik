// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/MotorThread.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
//! The joint loops of the copy, for @ref RobotIo::control.
static void controlJoints(void* p_joints, Seconds p_dt)
{
    static_cast<JointSet*>(p_joints)->control(p_dt);
}

// -----------------------------------------------------------------------------
MotorThread::MotorThread(JointSet const& p_joints,
                         std::unique_ptr<RobotBackend> p_driver,
                         Settings p_settings)
    : m_robot_joints(p_joints),
      m_driver(std::move(p_driver)),
      m_settings(std::move(p_settings))
{
    if (!(m_settings.period.value() > 0.0) ||
        !std::isfinite(m_settings.period.value()))
    {
        m_settings.period = Settings{}.period;
    }
}

// -----------------------------------------------------------------------------
MotorThread::~MotorThread()
{
    stop();
}

// -----------------------------------------------------------------------------
void MotorThread::attach(RobotIo& p_robot)
{
    // The arrays of the copy keep their place from now on: the copies below
    // have the same size.
    m_joints = m_robot_joints;
    m_io.emplace(RobotIo::Joints{ m_joints.m_names,
                                  m_joints.m_types,
                                  m_joints.m_modes,
                                  m_joints.m_targets,
                                  m_joints.m_efforts,
                                  m_joints.m_positions,
                                  m_joints.m_velocities,
                                  m_joints.m_mass_matrix,
                                  m_joints.m_biases },
                 m_base,
                 &controlJoints,
                 &m_joints);
    copyRobot(p_robot);
    m_driver->attach(*m_io);
}

// -----------------------------------------------------------------------------
void MotorThread::copyRobot(RobotIo const& p_robot)
{
    m_joints = m_robot_joints;
    m_base = p_robot.getTrueBase();
    m_base_measured = false;
    std::size_t const count = m_joints.countJoints();
    m_from.assign(count, {});
    m_to.assign(count, {});
    Commands commands;
    commands.joints.assign(count, {});
    m_commands.fill(commands);
    Measures measures;
    measures.positions = m_joints.m_positions;
    measures.velocities = m_joints.m_velocities;
    measures.efforts = m_joints.m_efforts;
    measures.biases = m_joints.m_biases;
    measures.base = m_base;
    measures.health = m_driver->getHealth();
    m_measures.fill(measures);
}

// -----------------------------------------------------------------------------
void MotorThread::reset(RobotIo& p_robot)
{
    bool const running = m_running.load();
    stop();
    copyRobot(p_robot);
    m_driver->reset(*m_io);
    if (running)
    {
        launch();
    }
}

// -----------------------------------------------------------------------------
bool MotorThread::activate(RobotIo& p_robot) noexcept
{
    copyRobot(p_robot);
    if (!m_driver->activate(*m_io))
    {
        publish(0.0);
        (void)m_measures.take(); // getHealth says why.
        return false;
    }
    launch();
    return true;
}

// -----------------------------------------------------------------------------
void MotorThread::deactivate(RobotIo& p_robot) noexcept
{
    stop();
    for (JointId id = 0; id < p_robot.countJoints(); ++id)
    {
        m_joints.m_modes[id] = p_robot.getMode(id);
        m_joints.m_targets[id] = p_robot.getTarget(id);
    }
    m_driver->deactivate(*m_io);
}

// -----------------------------------------------------------------------------
void MotorThread::launch()
{
    m_periods = 0U;
    m_late = 0U;
    m_worst = 0.0;
    m_age = 0.0;
    m_span = 0.0;
    // Until the first command, the joints keep what they do.
    for (std::size_t i = 0; i < m_to.size(); ++i)
    {
        m_to[i] = { m_joints.m_modes[i],
                    m_joints.m_targets[i],
                    0.0,
                    0.0,
                    m_joints.m_gains[i] };
    }
    m_from = m_to;
    m_running = true;
    m_thread = std::thread([this] { loop(); });
}

// -----------------------------------------------------------------------------
void MotorThread::stop() noexcept
{
    m_running = false;
    if (m_thread.joinable())
    {
        m_thread.join();
    }
}

// -----------------------------------------------------------------------------
void MotorThread::write(RobotIo& /*p_robot*/, Seconds p_dt) noexcept
{
    Commands& commands = m_commands.getDraft();
    for (std::size_t i = 0; i < commands.joints.size(); ++i)
    {
        commands.joints[i] = { m_robot_joints.m_modes[i],
                               m_robot_joints.m_targets[i],
                               m_robot_joints.m_reference_velocities[i],
                               m_robot_joints.m_reference_accelerations[i],
                               m_robot_joints.m_gains[i] };
    }
    commands.period = p_dt.value();
    m_commands.publish();
}

// -----------------------------------------------------------------------------
void MotorThread::read(RobotIo& p_robot) noexcept
{
    if (!m_measures.take())
    {
        return; // Nothing new: the clock does not move either.
    }
    Measures const& measures = m_measures.get();
    for (JointId id = 0; id < p_robot.countJoints(); ++id)
    {
        double const position = measures.positions[id];
        double const velocity = measures.velocities[id];
        if (p_robot.isPrismatic(id))
        {
            p_robot.measureJoint(
                Prismatic{ id }, Length(position), LinearVelocity(velocity));
            p_robot.measureBias(Prismatic{ id }, Force(measures.biases[id]));
        }
        else
        {
            p_robot.measureJoint(
                Revolute{ id }, Radians(position), AngularVelocity(velocity));
            p_robot.measureBias(Revolute{ id }, Torque(measures.biases[id]));
        }
    }
    if (measures.base_measured)
    {
        p_robot.measureBase(measures.base);
    }
}

// -----------------------------------------------------------------------------
std::optional<Seconds> MotorThread::time() const noexcept
{
    return Seconds(m_measures.get().time);
}

// -----------------------------------------------------------------------------
RobotBackend::Health MotorThread::getHealth() const noexcept
{
    return m_measures.get().health;
}

// -----------------------------------------------------------------------------
void MotorThread::accept(Commands const& p_commands) noexcept
{
    double const period = m_settings.period.value();
    // Steps that come faster than announced (a mission that does not wait)
    // are followed at their pace.
    m_span = std::clamp(m_age, period, std::max(period, p_commands.period));
    m_age = 0.0;
    for (std::size_t i = 0; i < m_to.size(); ++i)
    {
        Command const& wanted = p_commands.joints[i];
        bool const tracked = m_joints.m_modes[i] == JointMode::Track;
        // A move that starts: from the joint, at the speed it has.
        m_from[i].target =
            tracked ? m_joints.m_references[i] : m_joints.m_positions[i];
        m_from[i].velocity = tracked ? m_joints.m_reference_velocities[i]
                                     : m_joints.m_velocities[i];
        m_to[i] = wanted;
        m_joints.m_gains[i] = wanted.gains;
        if (wanted.mode == JointMode::Track)
        {
            m_joints.m_track_periods[i] = period;
        }
        else
        {
            if (wanted.mode == JointMode::Position &&
                !isPositionMode(m_joints.m_modes[i]))
            {
                m_joints.m_references[i] = m_joints.m_positions[i];
            }
            m_joints.m_targets[i] = wanted.target;
        }
        m_joints.m_modes[i] = wanted.mode;
    }
}

// -----------------------------------------------------------------------------
void MotorThread::follow() noexcept
{
    double const patience = m_settings.patience.value();
    for (std::size_t i = 0; i < m_to.size(); ++i)
    {
        Command const& to = m_to[i];
        if (to.mode == JointMode::Track)
        {
            // Half a step past the last reference: a mission a little late.
            // Later, the reference grows old and the joint loop brakes it.
            if (m_age > 1.5 * m_span)
            {
                continue;
            }
            double const part =
                m_span > 0.0 ? std::min(1.0, m_age / m_span) : 1.0;
            double const past = std::max(0.0, m_age - m_span);
            m_joints.m_references[i] =
                std::lerp(m_from[i].target, to.target, part) +
                to.velocity * past;
            m_joints.m_targets[i] = m_joints.m_references[i];
            m_joints.m_reference_velocities[i] =
                std::lerp(m_from[i].velocity, to.velocity, part);
            m_joints.m_reference_accelerations[i] = to.acceleration;
            m_joints.m_track_ages[i] = 0.0;
        }
        else if (m_age > patience && (to.mode == JointMode::Velocity ||
                                      to.mode == JointMode::Effort))
        {
            // Nobody decides any more: a wheel stops, a push ends.
            m_joints.m_targets[i] = 0.0;
        }
    }
}

// -----------------------------------------------------------------------------
void MotorThread::publish(double p_time) noexcept
{
    Measures& measures = m_measures.getDraft();
    std::ranges::copy(m_joints.m_positions, measures.positions.begin());
    std::ranges::copy(m_joints.m_velocities, measures.velocities.begin());
    std::ranges::copy(m_joints.m_efforts, measures.efforts.begin());
    std::ranges::copy(m_joints.m_biases, measures.biases.begin());
    m_base_measured = m_io->takeBaseMeasured() || m_base_measured;
    measures.base_measured = m_base_measured;
    measures.base = m_base;
    measures.time = p_time;
    measures.health = m_driver->getHealth();
    m_measures.publish();
}

// -----------------------------------------------------------------------------
void MotorThread::loop() noexcept
{
    if (m_settings.on_start)
    {
        m_settings.on_start();
    }
    auto const period =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(m_settings.period.value()));
    SteadyTime const start = std::chrono::steady_clock::now();
    SteadyTime next = start;
    SteadyTime last = start;
    while (m_running.load(std::memory_order_relaxed))
    {
        if (m_commands.take())
        {
            accept(m_commands.get());
        }
        follow();
        m_driver->write(*m_io, m_settings.period);
        m_driver->read(*m_io);
        std::optional<Seconds> const stamp = m_driver->time();
        publish(stamp ? stamp->value()
                      : std::chrono::duration<double>(
                            std::chrono::steady_clock::now() - start)
                            .count());
        m_periods.fetch_add(1U, std::memory_order_relaxed);

        next += period;
        std::this_thread::sleep_until(next);
        SteadyTime const now = std::chrono::steady_clock::now();
        m_age += std::chrono::duration<double>(now - last).count();
        last = now;
        double const delay = std::chrono::duration<double>(now - next).count();
        if (delay > m_worst.load(std::memory_order_relaxed))
        {
            m_worst.store(delay, std::memory_order_relaxed);
        }
        if (delay > 0.5 * m_settings.period.value())
        {
            m_late.fetch_add(1U, std::memory_order_relaxed);
        }
        if (now - next > period)
        {
            // Very late: one command now, not one for each period missed.
            next = now;
        }
    }
}

} // namespace robotik
