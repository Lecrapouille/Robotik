// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ThreadedBackend.hpp
//! Runs the driver of the motors in a thread of its own, at its own period.
//!
//! The mission decides, sees and talks: a step may last 2 ms or 200 ms. A
//! motor needs a command each millisecond, never late. So the driver leaves
//! the thread of the mission. The two exchange the last commands and the last
//! measures, and nobody waits (@ref robotik::LatestValue).
//!
//! @code
//! mission, 100 Hz        write -> last commands  -> motor thread, 1 kHz
//! (may be late)          read  <- last measures  <- driver->write, ->read
//! @endcode
//!
//! Between two commands, the motor thread moves the reference of a planned
//! move from the last one to the new one. When the mission is late, the
//! planned moves brake and the wheels stop.
//!
//! @par Contract
//! - Promises: the period does not depend on the mission. No lock and no
//!   allocation in the loop once it runs, except to answer @c identity (a
//!   person agrees after a lost link). A command older than @ref
//!   robotik::ThreadedBackend::Settings::patience moves nothing any more.
//! - Expects: the driver is used by this object only; its cycle respects
//!   the contract of @ref robotik::RobotBackend.
//! - Errors: a lost link comes back through @c health, as with the driver
//!   alone.
//! - Real time: the operating system decides when the thread runs. Give it a
//!   real-time priority in @ref robotik::ThreadedBackend::Settings::on_start; a
//!   standard Linux may still be late (@ref
//!   robotik::PeriodicThread::countLate).
// ****************************************************************************

#pragma once

#include "RobotIK/Common/LatestValue.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/PeriodicThread.hpp"
#include "RobotIK/Hal/RobotBackend.hpp"
#include "RobotIK/Robot/Joints.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <semaphore>
#include <utility>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! A driver in its own thread (see the file comment).
//!
//! Why: the behavior trees, the planner and the skills are not real time, and
//! need not be. When: a driver that must get a command at a fixed period. Not
//! in a simulation: the physics and the decisions share one clock there, so
//! that a run is the same each time.
//!
//! The joint loops (@c RobotIo::control) run in this thread too, on a copy of
//! the joints: a driver that sends torques gets them at its period.
//!
//! @code
//! arm.connect(std::make_unique<robotik::ThreadedBackend>(
//!     arm.robot().joints(),
//!     std::make_unique<MyDriver>("can0"),
//!     robotik::ThreadedBackend::Settings{ .period = robotik::Seconds(0.001) }));
//! team.activate();               // the motor thread starts
//! while (running)
//! {
//!     robotik::stepMission(mission, robotik::Seconds(0.01));
//! }
//! @endcode
//!
//! Limits: the measures the skills read are those of the last period, and a
//! planned move is one step of the mission late. The other sensors (camera,
//! IMU) stay in the thread of the mission.
// ****************************************************************************
class ThreadedBackend final: public RobotBackend, private compages::NotCopiable
{
public:

    //! Rhythm of the motor thread.
    struct Settings
    {
        //! Time between two commands to the motors.
        Seconds period{ 0.002 };
        //! Age of a command after which the joints stop: the mission is
        //! stuck. Longer than its longest step. A wheel gets the speed zero, a
        //! push ends, a planned move brakes, and a joint that goes to a
        //! position holds where it is: a program must renew its goal by its
        //! steps.
        Seconds patience{ 0.1 };
        //! How long @ref identity waits for the drive. After it, the link counts
        //! as lost until the answer comes.
        Seconds answer_patience{ 1.0 };
        //! Called first in the thread: its priority, its processor.
        std::function<void()> on_start{};
    };

    // -------------------------------------------------------------------------
    //! @param p_joints The joints of the robot to drive; they outlive this
    //!   object.
    //! @param p_driver Driver of the motors.
    //! @param p_settings Rhythm. A period that is not positive is the default
    //!   one.
    // -------------------------------------------------------------------------
    ThreadedBackend(JointSet const& p_joints,
                    std::unique_ptr<RobotBackend> p_driver,
                    Settings p_settings);
    //! Same with the default settings.
    ThreadedBackend(JointSet const& p_joints,
                    std::unique_ptr<RobotBackend> p_driver)
        : ThreadedBackend(p_joints, std::move(p_driver), Settings{})
    {
    }
    ~ThreadedBackend() override = default;

    void attach(RobotIo& p_robot) override;
    void reset(RobotIo& p_robot) override;
    [[nodiscard]] bool isSimulated() const noexcept override
    {
        return m_driver->isSimulated();
    }
    //! The motor thread asks the driver, between two periods: one of them is
    //! late if the hardware is slow to answer. The caller waits for it, @ref
    //! Settings::answer_patience at most; then the answer is empty and @ref
    //! health says that the drive does not answer.
    //!
    //! From the question on, the thread sends no target: @c standBy, until the
    //! next @ref write. So a machine that is refused gets nothing more, even if
    //! the program makes no other step.
    [[nodiscard]] Identity identity() const override;
    //! Starts the drives, then the thread. False, and the drives stopped again,
    //! when the first read after the power gives no valid position.
    [[nodiscard]] bool activate(RobotIo& p_robot) noexcept override;
    //! Ends the thread, then gives the safe state to the driver.
    void deactivate(RobotIo& p_robot) noexcept override;
    void write(RobotIo& p_robot, Seconds p_dt) noexcept override;
    //! The thread does the same with the driver, until the next @ref write.
    void standBy(RobotIo& p_robot, Seconds p_dt) noexcept override;
    //! Takes the last measures; without the thread, asks the driver.
    void read(RobotIo& p_robot) noexcept override;
    [[nodiscard]] std::optional<Seconds> time() const noexcept override;
    [[nodiscard]] Health health() const noexcept override;

    //! @return The thread: its periods, its delays.
    [[nodiscard]] PeriodicThread const& thread() const noexcept
    {
        return m_thread;
    }

private:

    //! What the mission asks of a joint.
    struct Command
    {
        JointMode mode = JointMode::Position;
        double target = 0.0;       //!< Position, speed or effort.
        double velocity = 0.0;     //!< Of the reference, track mode.
        double acceleration = 0.0; //!< Of the reference, track mode.
        JointGains gains{};        //!< Loop tuning.
    };

    //! What the mission gives at each step.
    struct Commands
    {
        std::vector<Command> joints;
        double period = 0.0; //!< Duration of a step of the mission (s).
        //! Returns of the link that the mission knew (@ref Measures::returns).
        std::uint32_t returns = 0U;
        bool silent = false; //!< No target may go out (@ref standBy).
    };

    //! What the motor thread gives at each period.
    struct Measures
    {
        std::vector<double> positions;
        std::vector<double> velocities;
        std::vector<double> efforts;
        std::vector<double> biases;
        std::vector<char const*> faults; //!< Of the motors; empty: it works.
        BaseState base{};
        bool base_measured = false;
        double time = 0.0; //!< Clock of the measures (s).
        Health health{};
        //! How many times a lost link came back since the start.
        std::uint32_t returns = 0U;
    };

    //! Copies the joints and the base of the robot; the thread does not run.
    void copyRobot(RobotIo const& p_robot);
    //! Reads the driver in the thread of the caller, before the thread runs. A
    //! joint that it does not measure gets no valid position.
    void readDriver() noexcept;
    //! Starts the thread, from the state of the robot.
    void launch();
    //! The joints keep what they do until the next command.
    void keep() noexcept;
    //! After a read: a link that is back holds the joints where they are. The
    //! commands decided before are then refused.
    void checkLink() noexcept;
    //! One period of the motors.
    void cycle(Seconds p_elapsed) noexcept;
    //! Reads the commands that came.
    void accept(Commands const& p_commands) noexcept;
    //! Moves the references to this instant, between two commands.
    void follow() noexcept;
    //! Gives the measures of the driver to the mission.
    void publish(double p_time) noexcept;

    JointSet const& m_robot_joints; //!< Of the mission: read at a start only.
    std::unique_ptr<RobotBackend> m_driver;
    Settings m_settings;
    JointSet m_joints; //!< Copy of the thread: its loops, its measures.
    BaseState m_base{};
    bool m_base_measured = false; //!< The driver knows the base.
    std::optional<RobotIo> m_io;  //!< On @ref m_joints, for the driver.
    LatestValue<Commands> m_commands;
    LatestValue<Measures> m_measures;

    // Read and written by the thread of the mission only:

    std::uint32_t m_known_returns = 0U; //!< Returns that the mission knows.
    bool m_told_lost = false;  //!< The last @ref health said that it is lost.
    bool m_short_loss = false; //!< Lost and back between two reads: say it once.

    // The question of @ref identity, from one thread to the other:

    mutable std::atomic<bool> m_asked{ false };
    //! Written by the thread before @ref m_answered, read by the mission after.
    mutable Identity m_machine;
    mutable std::binary_semaphore m_answered{ 0 };
    //! Of the mission only: asked, and no answer yet.
    mutable bool m_pending = false;

    // Read and written by the thread only:

    std::vector<Command> m_from; //!< Reference when the last command came.
    std::vector<Command> m_to;   //!< The last command.
    double m_age = 0.0;          //!< Time since the last command (s).
    double m_span = 0.0;         //!< Time to go from one to the other (s).
    bool m_lost = false;         //!< No link, or no position to hold yet.
    //! Why, when the link itself works.
    char const* m_why = "";
    bool m_silent = false;  //!< No target may go out (@ref standBy, @ref identity).
    bool m_expired = false; //!< The last command is too old: joints stopped.
    std::uint32_t m_returns = 0U; //!< See @ref Measures::returns.

    std::chrono::steady_clock::time_point m_start{}; //!< Of the thread.

    //! Last: it ends before what it uses is destroyed.
    PeriodicThread m_thread;
};

} // namespace robotik
