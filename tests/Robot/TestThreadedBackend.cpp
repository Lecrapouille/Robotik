// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The driver of the motors in its own thread: the mission may be late, the
// motors are not.

#include "main.hpp"

#include "RobotIK/Common/LatestValue.hpp"
#include "RobotIK/Common/PeriodicThread.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"
#include "RobotIK/Robot/ThreadedBackend.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace robotik::literals;
using namespace std::chrono_literals;

// ****************************************************************************
//! A driver whose joint is where its command says, and that keeps them.
// ****************************************************************************
class BusDriver final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}

    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}

    // -----------------------------------------------------------------------------
    bool activate(robotik::RobotIo&) noexcept override
    {
        return ready;
    }

    // -----------------------------------------------------------------------------
    void deactivate(robotik::RobotIo& p_io) noexcept override
    {
        last_mode = p_io.mode(0U);
        stopped = true;
    }

    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo& p_io, robotik::Seconds p_dt) noexcept override
    {
        p_io.control(p_dt);
        std::lock_guard const lock(m_mutex);
        if (p_io.mode(0U) == robotik::JointMode::Velocity)
        {
            m_position += p_io.target(0U) * p_dt.value();
        }
        else
        {
            m_position = p_io.target(0U);
        }
        ++writes;
        m_sent.push_back(m_position);
    }

    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& p_io) noexcept override
    {
        p_io.measureJoint(0U, m_position, 0.0);
        p_io.measureFault(0U, hot ? "too hot" : "");
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] Health health() const noexcept override
    {
        return link ? Health{} : Health{ false, "link lost" };
    }

    // -----------------------------------------------------------------------------
    //! @return The positions sent so far.
    std::vector<double> sent()
    {
        std::lock_guard const lock(m_mutex);
        return m_sent;
    }

    // -----------------------------------------------------------------------------
    //! @return The last position sent.
    double place()
    {
        std::lock_guard const lock(m_mutex);
        return m_position;
    }

    std::atomic<int> writes = 0;
    std::atomic<bool> link = true;
    std::atomic<bool> hot = false;
    bool ready = true;
    bool stopped = false;
    robotik::JointMode last_mode = robotik::JointMode::Position;

private:

    double m_position = 0.0; //!< Of the motor.
    std::mutex m_mutex;      //!< The test reads while the thread writes.
    std::vector<double> m_sent;
};

// ****************************************************************************
//! One joint whose driver runs apart, 2 ms per period.
// ****************************************************************************
struct Bench
{
    // -----------------------------------------------------------------------------
    explicit Bench(bool p_ready = true)
        : arm(team.addRobot(
              "arm",
              repoFile("tests/data/robots/simple_revolute_robot.urdf")))
    {
        arm.addActuator<robotik::JointGroup>("joints");
        auto owned = std::make_unique<BusDriver>();
        driver = owned.get();
        driver->ready = p_ready;
        auto apart = std::make_unique<robotik::ThreadedBackend>(
            arm.robot().joints(),
            std::move(owned),
            robotik::ThreadedBackend::Settings{ .period = 0.002_s,
                                                .patience = 0.05_s });
        thread = apart.get();
        arm.connect(std::move(apart));
        joint = arm.robot().joints().requireRevolute("revolute_joint");
        started = bool(team.activate());
    }

    robotik::RoboticCell team;
    robotik::RobotRuntime& arm;
    BusDriver* driver = nullptr;
    robotik::ThreadedBackend* thread = nullptr;
    robotik::Revolute joint;
    bool started = false;
};

// -----------------------------------------------------------------------------
//! Waits until a condition holds, five seconds at most.
static bool waitFor(std::function<bool()> const& p_condition)
{
    for (int i = 0; i < 5000; ++i)
    {
        if (p_condition())
        {
            return true;
        }
        std::this_thread::sleep_for(1ms);
    }
    return false;
}

// -----------------------------------------------------------------------------
TEST(LatestValue, TheReaderGetsTheLastOneOrNothing)
{
    robotik::LatestValue<int> value;
    EXPECT_FALSE(value.take());
    for (int i = 1; i <= 3; ++i)
    {
        value.draft() = i;
        value.publish();
    }
    EXPECT_TRUE(value.take());
    EXPECT_EQ(value.get(), 3);
    EXPECT_FALSE(value.take()) << "read already";
    EXPECT_EQ(value.get(), 3) << "it stays";
}

// -----------------------------------------------------------------------------
TEST(LatestValue, NeverHalfWritten)
{
    robotik::LatestValue<std::array<int, 64>> value;
    std::atomic<bool> done = false;
    std::thread writer(
        [&]
        {
            for (int i = 1; i <= 20000; ++i)
            {
                value.draft().fill(i);
                value.publish();
            }
            done = true;
        });
    int last = 0;
    bool whole = true;
    bool ordered = true;
    while (!done || value.take())
    {
        (void)value.take();
        std::array<int, 64> const& got = value.get();
        whole = whole && got.front() == got.back();
        ordered = ordered && got.front() >= last;
        last = got.front();
    }
    writer.join();
    (void)value.take();
    EXPECT_TRUE(whole);
    EXPECT_TRUE(ordered);
    EXPECT_EQ(value.get().front(), 20000);
}

// -----------------------------------------------------------------------------
TEST(PeriodicThread, CallsTheWorkUntilTheStop)
{
    std::atomic<int> calls = 0;
    std::atomic<bool> started = false;
    std::atomic<double> time = 0.0;
    robotik::PeriodicThread thread;
    EXPECT_FALSE(thread.isRunning());
    auto const begin = std::chrono::steady_clock::now();
    thread.start({ .period = 0.002_s, .on_start = [&] { started = true; } },
                 [&](robotik::Seconds p_elapsed) noexcept
                 {
                     time = time + p_elapsed.value();
                     ++calls;
                 });
    ASSERT_TRUE(waitFor([&] { return calls >= 20; }));
    thread.stop();
    double const spent =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - begin)
            .count();
    EXPECT_TRUE(started);
    EXPECT_FALSE(thread.isRunning());
    EXPECT_EQ(thread.countPeriods(), static_cast<std::uint64_t>(calls));
    // Never faster than its period, and the times given are the true ones.
    EXPECT_GE(time, 0.002 * (calls - 1) - 1e-9);
    EXPECT_LE(time, spent);

    int const before = calls;
    std::this_thread::sleep_for(20ms);
    EXPECT_EQ(calls, before) << "the thread ended";
    EXPECT_THROW(
        thread.start({ .period = 0.0_s }, [](robotik::Seconds) noexcept {}),
        std::invalid_argument);
}

// -----------------------------------------------------------------------------
TEST(PeriodicThread, ALongCallIsLateAndNotMadeUp)
{
    std::atomic<int> calls = 0;
    robotik::PeriodicThread thread;
    thread.start({ .period = 0.005_s },
                 [&](robotik::Seconds) noexcept
                 {
                     if (++calls == 1)
                     {
                         std::this_thread::sleep_for(100ms);
                     }
                 });
    ASSERT_TRUE(waitFor([&] { return calls >= 2; }));
    thread.stop();
    EXPECT_GE(thread.countLate(), 1U);
    EXPECT_GT(thread.worstDelay().value(), 0.05);
}

// -----------------------------------------------------------------------------
TEST(ThreadedBackend, TheMotorsDoNotWaitForALateMission)
{
    Bench bench;
    robotik::JointSet& joints = bench.arm.robot().joints();
    robotik::Axis(joints, bench.joint).moveTo(0.3_rad);
    EXPECT_EQ(bench.team.step(0.01_s), robotik::RobotRuntime::StepStatus::OK);

    // The mission thinks for a long time: the driver gets its commands.
    int const before = bench.driver->writes;
    ASSERT_TRUE(waitFor([&] { return bench.driver->writes > before + 50; }));
    (void)bench.team.step(0.01_s);
    EXPECT_NEAR(joints.position(bench.joint).value(), 0.3, 1e-9);
    EXPECT_GT(bench.thread->thread().countPeriods(), 50U);
    EXPECT_GT(bench.team.time().value(), 0.05) << "the clock of the motors";
}

// -----------------------------------------------------------------------------
TEST(ThreadedBackend, AMoveIsSmoothBetweenTwoStepsThenBrakes)
{
    // A move at 1 rad/s, given every 20 ms: ten commands of the motors.
    Bench bench;
    robotik::JointSet& joints = bench.arm.robot().joints();
    auto next = std::chrono::steady_clock::now();
    for (int i = 0; i <= 20; ++i)
    {
        joints.follow(bench.joint.id(), 0.02 * i, 1.0, 0.0);
        (void)bench.team.step(0.02_s);
        next += 20ms;
        std::this_thread::sleep_until(next);
    }
    // It brakes under the limits of the joint, which takes some time.
    ASSERT_TRUE(waitFor(
        [&]
        {
            std::vector<double> const sent = bench.driver->sent();
            return sent.size() > 10U &&
                   std::abs(sent.back() - sent[sent.size() - 10U]) < 1e-12;
        }));
    std::vector<double> const sent = bench.driver->sent();
    std::size_t moving = 0U;
    bool back = false;
    for (std::size_t i = 1U; i < sent.size(); ++i)
    {
        moving += sent[i] > sent[i - 1U] + 1e-6 ? 1U : 0U;
        back = back || sent[i] < sent[i - 1U] - 1e-3;
    }
    EXPECT_GT(moving, 60U) << "20 steps of the mission: more than one motor "
                              "command for each";
    EXPECT_FALSE(back);
    // Nobody gives the next reference: a little further, then stopped.
    EXPECT_GE(sent.back(), 0.4 - 1e-6);
    EXPECT_LT(sent.back(), 1.0);
}

// -----------------------------------------------------------------------------
TEST(ThreadedBackend, AWheelStopsWhenNobodyDecides)
{
    Bench bench;
    robotik::JointSet& joints = bench.arm.robot().joints();
    robotik::Axis(joints, bench.joint).spin(robotik::AngularVelocity(1.0));
    (void)bench.team.step(0.01_s);
    // A slow computer may need several steps.
    ASSERT_TRUE(waitFor(
        [&]
        {
            (void)bench.team.step(0.01_s);
            return bench.driver->place() > 0.01;
        }));
    // The mission is stuck: after 50 ms, the wheel stops.
    std::this_thread::sleep_for(200ms);
    double const place = bench.driver->place();
    std::this_thread::sleep_for(50ms);
    EXPECT_DOUBLE_EQ(bench.driver->place(), place);

    // The mission comes back, and so does the wheel.
    EXPECT_TRUE(waitFor(
        [&]
        {
            (void)bench.team.step(0.01_s);
            return bench.driver->place() > place + 0.005;
        }));
}

// -----------------------------------------------------------------------------
TEST(ThreadedBackend, ALostLinkIsSeenByTheMission)
{
    Bench bench;
    bench.driver->link = false;
    EXPECT_TRUE(waitFor(
        [&]
        {
            return bench.team.step(0.01_s) ==
                   robotik::RobotRuntime::StepStatus::UNHEALTHY;
        }));
    EXPECT_STREQ(bench.arm.health().why, "link lost");
    bench.driver->link = true;
    EXPECT_TRUE(waitFor(
        [&]
        {
            return bench.team.step(0.01_s) ==
                       robotik::RobotRuntime::StepStatus::UNHEALTHY &&
                   bool(bench.team.acknowledge());
        }));
    EXPECT_EQ(bench.team.step(0.01_s), robotik::RobotRuntime::StepStatus::OK);
}

// -----------------------------------------------------------------------------
TEST(ThreadedBackend, AMotorInFaultIsSeenByTheMission)
{
    Bench bench;
    robotik::ResourceManager const& resources = bench.arm.robot().resources();
    auto const available = [&]
    {
        bench.team.step(0.01_s);
        return resources.isAvailable("joints");
    };
    bench.driver->hot = true;
    EXPECT_TRUE(waitFor([&] { return !available(); }));
    EXPECT_STREQ(bench.arm.robot().joints().fault(0U), "too hot");
    bench.driver->hot = false;
    EXPECT_TRUE(waitFor(available));
}

// -----------------------------------------------------------------------------
TEST(ThreadedBackend, StartsAndStopsWithTheRobot)
{
    Bench bench;
    ASSERT_TRUE(waitFor([&] { return bench.driver->writes > 3; }));
    bench.arm.robot().joints().release(bench.joint.id());
    bench.arm.deactivate();
    EXPECT_TRUE(bench.driver->stopped);
    int const writes = bench.driver->writes;
    std::this_thread::sleep_for(20ms);
    EXPECT_EQ(bench.driver->writes, writes) << "the thread ended";

    Bench refused(false);
    EXPECT_FALSE(refused.started);
    std::this_thread::sleep_for(20ms);
    EXPECT_EQ(refused.driver->writes, 0) << "the drives refuse to start";
}
