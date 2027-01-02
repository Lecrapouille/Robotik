// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/ThreadedBackend.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
ThreadedBackend::ThreadedBackend(JointSet const& p_joints,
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
void ThreadedBackend::attach(RobotIo& p_robot)
{
    // The arrays of the copy keep their place from now on: the copies below
    // have the same size.
    m_joints = m_robot_joints;
    m_io.emplace(m_joints.openIo(m_base));
    copyRobot(p_robot);
    m_driver->attach(*m_io);
}

// -----------------------------------------------------------------------------
void ThreadedBackend::copyRobot(RobotIo const& p_robot)
{
    m_joints = m_robot_joints;
    m_base = p_robot.trueBase();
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
    measures.faults = m_joints.m_faults;
    measures.base = m_base;
    measures.health = m_driver->health();
    m_measures.fill(measures);
    m_known_returns = 0U;
    m_told_lost = false;
    m_short_loss = false;
    m_lost = !measures.health.ok;
    m_why = JointSet::describe(JointSet::Placement::UNKNOWN);
    m_returns = 0U;
    // No question and no late answer of the run before.
    m_asked = false;
    m_pending = false;
    (void)m_answered.try_acquire();
}

// -----------------------------------------------------------------------------
void ThreadedBackend::readDriver() noexcept
{
    m_joints.forgetMeasures();
    m_driver->read(*m_io);
    for (std::size_t i = 0; i < m_joints.m_positions.size(); ++i)
    {
        if (m_joints.m_measured[i] == 0U)
        {
            m_joints.m_positions[i] = std::numeric_limits<double>::quiet_NaN();
        }
    }
    m_lost = !m_driver->health().ok; // As this read found it.
}

// -----------------------------------------------------------------------------
void ThreadedBackend::reset(RobotIo& p_robot)
{
    bool const running = m_thread.isRunning();
    if (running && !m_driver->isSimulated())
    {
        return; // A real machine is not somewhere else at once.
    }
    m_thread.stop();
    copyRobot(p_robot);
    m_driver->reset(*m_io);
    if (running)
    {
        launch();
    }
}

// -----------------------------------------------------------------------------
RobotBackend::Identity ThreadedBackend::identity() const
{
    if (!m_thread.isRunning())
    {
        return m_driver->identity();
    }
    // The driver belongs to the thread: the thread asks it. One question at a
    // time: after a late answer, this call waits for the same one.
    if (!m_pending)
    {
        m_pending = true;
        m_asked.store(true, std::memory_order_release);
    }
    if (!m_answered.try_acquire_for(std::chrono::duration<double>(
            m_settings.answer_patience.value())))
    {
        return {}; // health says it.
    }
    m_pending = false;
    return m_machine;
}

// -----------------------------------------------------------------------------
bool ThreadedBackend::activate(RobotIo& p_robot) noexcept
{
    copyRobot(p_robot);
    if (!m_driver->activate(*m_io))
    {
        publish(0.0);
        (void)m_measures.take(); // health says why.
        return false;
    }
    // Where the joints are, before the thread sends its first command.
    readDriver();
    if (JointSet::Measured const found = m_joints.holdMeasured();
        found.placement != JointSet::Placement::GOOD)
    {
        m_lost = true;
        m_why = JointSet::describe(found.placement);
    }
    publish(0.0);
    if (m_lost)
    {
        // Never active without its thread: the motors would get no command.
        (void)m_measures.take(); // health says why.
        m_driver->deactivate(*m_io);
        return false;
    }
    launch();
    return true;
}

// -----------------------------------------------------------------------------
void ThreadedBackend::deactivate(RobotIo& p_robot) noexcept
{
    m_thread.stop();
    for (JointId id = 0; id < p_robot.countJoints(); ++id)
    {
        m_joints.m_modes[id] = p_robot.mode(id);
        m_joints.m_targets[id] = m_robot_joints.m_targets[id];
    }
    m_driver->deactivate(*m_io);
}

// -----------------------------------------------------------------------------
void ThreadedBackend::launch()
{
    m_age = 0.0;
    m_span = 0.0;
    m_silent = false;
    m_expired = false;
    keep(); // Until the first command.
    m_start = std::chrono::steady_clock::now();
    m_thread.start({ m_settings.period, m_settings.on_start },
                   [this](Seconds p_elapsed) noexcept { cycle(p_elapsed); });
}

// -----------------------------------------------------------------------------
void ThreadedBackend::keep() noexcept
{
    for (std::size_t i = 0; i < m_to.size(); ++i)
    {
        m_to[i] = { m_joints.m_modes[i],
                    m_joints.m_targets[i],
                    0.0,
                    0.0,
                    m_joints.m_gains[i] };
        m_from[i] = m_to[i];
    }
}

// -----------------------------------------------------------------------------
void ThreadedBackend::write(RobotIo& /*p_robot*/, Seconds p_dt) noexcept
{
    Commands& commands = m_commands.draft();
    for (std::size_t i = 0; i < commands.joints.size(); ++i)
    {
        commands.joints[i] = { m_robot_joints.m_modes[i],
                               m_robot_joints.m_targets[i],
                               m_robot_joints.m_reference_velocities[i],
                               m_robot_joints.m_reference_accelerations[i],
                               m_robot_joints.m_gains[i] };
    }
    commands.period = p_dt.value();
    commands.returns = m_known_returns;
    commands.silent = false;
    m_commands.publish();
}

// -----------------------------------------------------------------------------
void ThreadedBackend::standBy(RobotIo& /*p_robot*/, Seconds /*p_dt*/) noexcept
{
    m_commands.draft().silent = true;
    m_commands.publish();
}

// -----------------------------------------------------------------------------
void ThreadedBackend::read(RobotIo& p_robot) noexcept
{
    if (!m_thread.isRunning())
    {
        // The start of the robot: where is it, before the drives have power?
        copyRobot(p_robot);
        readDriver();
        publish(0.0);
    }
    if (m_pending && m_answered.try_acquire())
    {
        m_pending = false; // Too late for who asked, but the drive answers.
    }
    bool const fresh = m_measures.take();
    // A link lost and back between two reads: the mission must know it, so the
    // health says "lost" during one step.
    std::uint32_t const returns = m_measures.get().returns;
    m_short_loss = returns != m_known_returns && !m_told_lost;
    m_told_lost = !health().ok;
    if (!m_told_lost)
    {
        m_known_returns = returns;
    }
    if (!fresh)
    {
        return; // Nothing new: the clock does not move either.
    }
    Measures const& measures = m_measures.get();
    for (JointId id = 0; id < p_robot.countJoints(); ++id)
    {
        p_robot.measureFault(id, measures.faults[id]);
        // The copy of the thread is calibrated already.
        p_robot.measureJoint(id,
                             measures.positions[id] - p_robot.offset(id),
                             measures.velocities[id]);
        p_robot.measureBias(id, measures.biases[id]);
    }
    if (measures.base_measured)
    {
        p_robot.measureBase(measures.base);
    }
}

// -----------------------------------------------------------------------------
std::optional<Seconds> ThreadedBackend::time() const noexcept
{
    return Seconds(m_measures.get().time);
}

// -----------------------------------------------------------------------------
RobotBackend::Health ThreadedBackend::health() const noexcept
{
    if (m_pending)
    {
        return { false, "the drive does not answer" };
    }
    return m_short_loss ? Health{ false, "the link was lost for a moment" }
                        : m_measures.get().health;
}

// -----------------------------------------------------------------------------
void ThreadedBackend::accept(Commands const& p_commands) noexcept
{
    double const period = m_settings.period.value();
    // Steps that come faster than announced (a mission that does not wait)
    // are followed at their pace.
    m_span = std::clamp(m_age, period, std::max(period, p_commands.period));
    m_age = 0.0;
    m_expired = false;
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
void ThreadedBackend::follow() noexcept
{
    double const patience = m_settings.patience.value();
    // Once: the joints do not follow their own small errors after.
    bool const expires = m_age > patience && !m_expired && !m_lost;
    m_expired = m_expired || expires;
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
        else if (expires && to.mode == JointMode::Position &&
                 std::isfinite(m_joints.m_positions[i]))
        {
            // And a joint stays where it is, even far from its goal.
            m_joints.rest(static_cast<JointId>(i), m_joints.m_positions[i]);
        }
    }
}

// -----------------------------------------------------------------------------
void ThreadedBackend::publish(double p_time) noexcept
{
    Measures& measures = m_measures.draft();
    std::ranges::copy(m_joints.m_positions, measures.positions.begin());
    std::ranges::copy(m_joints.m_velocities, measures.velocities.begin());
    std::ranges::copy(m_joints.m_efforts, measures.efforts.begin());
    std::ranges::copy(m_joints.m_biases, measures.biases.begin());
    std::ranges::copy(m_joints.m_faults, measures.faults.begin());
    m_base_measured = m_io->takeBaseMeasured() || m_base_measured;
    measures.base_measured = m_base_measured;
    measures.base = m_base;
    measures.time = p_time;
    measures.health = m_driver->health();
    if (m_lost && measures.health.ok)
    {
        measures.health = { false, m_why };
    }
    measures.returns = m_returns;
    m_measures.publish();
}

// -----------------------------------------------------------------------------
void ThreadedBackend::checkLink() noexcept
{
    if (!m_driver->health().ok)
    {
        m_lost = true;
        m_joints.forgetMeasures(); // Old ones do not say where it is.
        return;
    }
    if (!m_lost)
    {
        return;
    }
    JointSet::Measured const found = m_joints.holdMeasured();
    if (found.placement != JointSet::Placement::GOOD)
    {
        m_why = JointSet::describe(found.placement);
        m_joints.forgetMeasures();
        return;
    }
    m_lost = false;
    ++m_returns;
    keep();
}

// -----------------------------------------------------------------------------
void ThreadedBackend::cycle(Seconds p_elapsed) noexcept
{
    m_age += p_elapsed.value();
    // Before the commands: those that wait here were decided before the question.
    bool const asked = m_asked.exchange(false, std::memory_order_acquire);
    if (m_commands.take())
    {
        Commands const& commands = m_commands.get();
        if (commands.silent)
        {
            m_silent = true;
        }
        else if (commands.returns == m_returns)
        {
            accept(commands);
            m_silent = false;
        }
    }
    // Which machine is it? No target goes out before the mission has agreed,
    // which it says by its next command.
    m_silent = m_silent || asked;
    follow();
    // The link is back without a position to hold: the target is the one of
    // before the loss, so it does not go out.
    bool const blind = m_lost && m_driver->health().ok;
    if (blind || m_silent)
    {
        m_driver->standBy(*m_io, m_settings.period);
    }
    else
    {
        m_driver->write(*m_io, m_settings.period);
    }
    if (asked)
    {
        m_machine = m_driver->identity();
    }
    m_driver->read(*m_io);
    checkLink();
    std::optional<Seconds> const stamp = m_driver->time();
    publish(stamp ? stamp->value()
                  : std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - m_start)
                        .count());
    if (asked)
    {
        // After the measures: who asked gets a position read after the answer.
        m_answered.release();
    }
}

} // namespace robotik
