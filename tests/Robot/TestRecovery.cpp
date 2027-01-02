// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TestRecovery.cpp
//! A real robot that starts, or whose link comes back, moves to no old target.
//!
//! These tests come from an audit of the commit 93e58e1, written by somebody
//! who had not read the corrections. Only the one on reset was adapted: the
//! library now refuses this call. The encoder of the driver does not follow
//! the commands, so an arm that a person pushed is easy to describe.
// ****************************************************************************

#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/ThreadedBackend.hpp"
#include "main.hpp"
#include "runtime/Robot/RuntimeInternals.hpp"

#include <atomic>
#include <chrono>
#include <limits>
#include <memory>
#include <stdexcept>
#include <thread>

namespace
{
using namespace robotik::literals;
using namespace std::chrono_literals;

constexpr double HOME = 0.3;
constexpr double OLD = 0.7;
constexpr double PUSHED = -0.9;

//! Counts what the motor gets.
class RecoveryDriver final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}

    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& io) noexcept override
    {
        m_read_ok = link.load();
        if (!m_read_ok)
        {
            ++lost_reads;
            return;
        }
        if (sample.load())
        {
            io.measureJoint(0U, position.load(), 0.0);
        }
        if (lost_reads.load() > 0)
        {
            ++recovered_reads;
        }
        ++good_reads;
    }

    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo& io, robotik::Seconds) noexcept override
    {
        // Even after the wire comes back, the drive waits for a successful read.
        if (!link.load() || !m_read_ok || !robotik::isPositionMode(io.mode(0U)))
        {
            return;
        }
        const double target = io.target(0U);
        if (target == HOME)
        {
            ++home_writes;
        }
        if (recovered_reads.load() > 0 && target == OLD)
        {
            ++replayed;
        }
        last = target;
        ++sent;
    }

    // -----------------------------------------------------------------------------
    Health health() const noexcept override
    {
        return m_read_ok ? Health{} : Health{ false, "link lost" };
    }

    std::atomic<bool> link{ true }, sample{ true };
    std::atomic<double> position{ -0.4 }, last{ 99.0 };
    std::atomic<int> lost_reads{ 0 }, recovered_reads{ 0 }, good_reads{ 0 };
    std::atomic<int> sent{ 0 }, replayed{ 0 }, home_writes{ 0 };

private:

    // Used only by the driver thread, or by its caller before the thread starts.
    bool m_read_ok = true;
};

//! An arm of one joint, with its driver alone or in a thread.
struct RecoveryBench
{
    // -----------------------------------------------------------------------------
    explicit RecoveryBench(bool threaded)
    {
        robotik::JointPosture home;
        robot.hold(home.set("revolute_joint", 0.3_rad));
        robot.addActuator<robotik::JointGroup>("arm");
        auto driver = std::make_unique<RecoveryDriver>();
        bus = driver.get();
        if (threaded)
        {
            robot.connect(std::make_unique<robotik::ThreadedBackend>(
                robot.robot().joints(),
                std::move(driver),
                robotik::ThreadedBackend::Settings{ .period = 0.002_s }));
        }
        else
        {
            robot.connect(std::move(driver));
        }
    }

    // -----------------------------------------------------------------------------
    ~RecoveryBench()
    {
        robot.deactivate();
    }

    robotik::RobotRuntime robot{ repoFile(
        "tests/data/robots/simple_revolute_robot.urdf") };
    RecoveryDriver* bus = nullptr;
};

// -----------------------------------------------------------------------------
template <class Predicate>
bool waitForDriver(Predicate ready)
{
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (!ready())
    {
        if (std::chrono::steady_clock::now() >= deadline)
        {
            return false;
        }
        std::this_thread::sleep_for(1ms);
    }
    return true;
}

// -----------------------------------------------------------------------------
TEST(Recovery, NominalStartHoldsTheMeasuredAngle)
{
    for (bool threaded : { false, true })
    {
        SCOPED_TRACE(threaded);
        RecoveryBench b(threaded);
        ASSERT_TRUE(b.robot.activate());
        b.robot.step(0.01_s);
        ASSERT_TRUE(waitForDriver([&] { return b.bus->sent.load() > 0; }));
        EXPECT_DOUBLE_EQ(b.bus->last.load(), -0.4);
        EXPECT_EQ(b.bus->home_writes.load(), 0);
    }
}

// -----------------------------------------------------------------------------
TEST(Recovery, FirstReadReportingLinkLossPreventsStart)
{
    for (bool threaded : { false, true })
    {
        SCOPED_TRACE(threaded);
        RecoveryBench b(threaded);
        b.bus->link = false;
        EXPECT_FALSE(b.robot.activate());
        EXPECT_FALSE(b.robot.health().ok);
    }
}

// -----------------------------------------------------------------------------
TEST(Recovery, MissingEncoderDoesNotInheritHome)
{
    // Defensive test against a driver returning without updating a required axis.
    for (bool threaded : { false, true })
    {
        SCOPED_TRACE(threaded);
        RecoveryBench b(threaded);
        b.bus->sample = false;
        EXPECT_FALSE(b.robot.activate());
    }
}

// -----------------------------------------------------------------------------
TEST(Recovery, ImplausibleAbsolutePositionPreventsStart)
{
    // This bounded test joint has limits [-3.14159, +3.14159] rad.
    for (bool threaded : { false, true })
    {
        SCOPED_TRACE(threaded);
        RecoveryBench b(threaded);
        b.bus->position = 12.0;
        EXPECT_FALSE(b.robot.activate());
    }
}

// -----------------------------------------------------------------------------
TEST(Recovery, SuccessfulRetryRefreshesHealth)
{
    RecoveryBench b(false);
    b.bus->position = std::numeric_limits<double>::quiet_NaN();
    ASSERT_FALSE(b.robot.activate());
    b.bus->position = -0.4;
    ASSERT_TRUE(b.robot.activate());
    EXPECT_TRUE(b.robot.health().ok);
}

// -----------------------------------------------------------------------------
TEST(Recovery, ResetOnActiveHardwareMustNotCommandHome)
{
    for (bool threaded : { false, true })
    {
        SCOPED_TRACE(threaded);
        RecoveryBench b(threaded);
        ASSERT_TRUE(b.robot.activate());
        b.robot.step(0.01_s);
        ASSERT_TRUE(waitForDriver([&] { return b.bus->sent.load() > 0; }));
        // Refused on an active real robot.
        EXPECT_THROW(b.robot.reset(), std::logic_error);
        const int before = b.bus->good_reads.load();
        b.robot.step(0.01_s);
        if (threaded)
        {
            // Several periods of the motors before the stop.
            (void)waitForDriver(
                [&] { return b.bus->good_reads.load() >= before + 3; });
        }
        b.robot.deactivate();
        EXPECT_EQ(b.bus->home_writes.load(), 0);
    }
}

// -----------------------------------------------------------------------------
TEST(Recovery, InvalidReconnectCannotRestoreTheArm)
{
    RecoveryBench b(false);
    ASSERT_TRUE(b.robot.activate());
    b.robot.robot().joints().moveTo(0, OLD);
    b.robot.step(0.01_s);
    b.bus->link = false;
    b.robot.step(0.01_s);
    ASSERT_FALSE(b.robot.robot().resources().isAvailable("arm"));
    b.bus->position = std::numeric_limits<double>::quiet_NaN();
    b.bus->link = true;
    b.robot.step(0.01_s);
    EXPECT_FALSE(b.robot.robot().resources().isAvailable("arm"));
    b.bus->position = PUSHED;
    b.robot.step(0.01_s);
    EXPECT_EQ(b.bus->replayed.load(), 0);
}

// -----------------------------------------------------------------------------
TEST(Recovery, HealthyLinkAloneDoesNotRearm)
{
    RecoveryBench b(false);
    ASSERT_TRUE(b.robot.activate());
    b.bus->link = false;
    b.robot.step(0.01_s);
    ASSERT_FALSE(b.robot.robot().resources().isAvailable("arm"));
    b.bus->position = PUSHED;
    b.bus->link = true;
    b.robot.step(0.01_s);
    EXPECT_FALSE(b.robot.robot().resources().isAvailable("arm"));
}

// -----------------------------------------------------------------------------
TEST(Recovery, LinkLossBetweenTwoMissionStepsCannotReplayTheTarget)
{
    RecoveryBench b(true);
    ASSERT_TRUE(b.robot.activate());
    b.robot.robot().joints().moveTo(0, OLD);
    b.robot.step(0.01_s);
    ASSERT_TRUE(waitForDriver([&] { return b.bus->last.load() == OLD; }));
    // No mission step between the two transitions. Wait for actual driver reads.
    b.bus->link = false;
    ASSERT_TRUE(waitForDriver([&] { return b.bus->lost_reads.load() >= 2; }));
    b.bus->position = PUSHED;
    b.bus->link = true;
    ASSERT_TRUE(
        waitForDriver([&] { return b.bus->recovered_reads.load() >= 4; }));
    robotik::RuntimeInternals::read(b.robot, 0.01_s);
    EXPECT_EQ(b.bus->replayed.load(), 0);
    EXPECT_FALSE(b.robot.robot().resources().isAvailable("arm"));
    for (int step = 0; step < 8; ++step)
    {
        const int before = b.bus->good_reads.load();
        b.robot.step(0.01_s);
        ASSERT_TRUE(
            waitForDriver([&] { return b.bus->good_reads.load() > before; }));
    }
    EXPECT_EQ(b.bus->replayed.load(), 0);
}
} // namespace
