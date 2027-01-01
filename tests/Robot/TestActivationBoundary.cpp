// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TestActivationBoundary.cpp
//! What a real robot refuses at its start and when its link comes back.
//!
//! The first five tests come from an audit of the commit 315197d and are not
//! changed. Only their bench is: it holds the joint, because a free joint gets
//! no target. The last ones do the same with a driver in its own thread, and
//! with a robot without calibration. During a reconnection, the driver waits
//! for one successful read before it writes; its encoder does not follow the
//! targets.
// ****************************************************************************

#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Calibration.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/ThreadedBackend.hpp"
#include "main.hpp"
#include <atomic>
#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>

namespace
{
using namespace robotik::literals;

//! A drive with the faults that a test chooses.
class BoundaryDriver final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    Identity identity() const override
    {
        return { "simple_revolute_robot", replacement ? "B" : "A" };
    }
    // -----------------------------------------------------------------------------
    bool activate(robotik::RobotIo&) noexcept override
    {
        ++enables;
        return true;
    }
    // -----------------------------------------------------------------------------
    void deactivate(robotik::RobotIo&) noexcept override {}
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& io) noexcept override
    {
        const int n = ++reads;
        healthy = link && !(failFirst && n == 1);
        if (!link || (skipSecond && n == 2))
        {
            return;
        }
        // An offline drive can still report its most recent finite sample.
        io.measureJoint(0U, q, 0.0);
    }
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo& io, robotik::Seconds) noexcept override
    {
        if (link && healthy && robotik::isPositionMode(io.mode(0U)))
        {
            last = io.target(0U);
            ++sent;
        }
    }
    // -----------------------------------------------------------------------------
    Health health() const noexcept override
    {
        return healthy ? Health{} : Health{ false, "bus unavailable" };
    }
    bool failFirst = false;
    bool skipSecond = false;
    bool link = true;
    bool replacement = false;
    double q = -0.4;
    int enables = 0;
    std::atomic<bool> healthy{ true };
    std::atomic<int> reads{ 0 }, sent{ 0 };
    std::atomic<double> last{ 0.0 };
};

//! The machine A with its calibration.
struct BoundaryBench
{
    // -----------------------------------------------------------------------------
    explicit BoundaryBench(bool threaded = false)
    {
        robot.hold(); // A free joint gets no target: nothing to check.
        robot.addActuator<robotik::JointGroup>("arm");
        auto driver = std::make_unique<BoundaryDriver>();
        bus = driver.get();
        if (threaded)
        {
            auto wrapper = std::make_unique<robotik::ThreadedBackend>(
                robot.robot().joints(), std::move(driver));
            worker = wrapper.get();
            robot.connect(std::move(wrapper));
        }
        else
        {
            robot.connect(std::move(driver));
        }
        robotik::require(robot.setCalibration(robotik::require(
            robotik::parseCalibration("model simple_revolute_robot\nserial "
                                      "A\noffset revolute_joint 0 rad\n"))));
    }
    // -----------------------------------------------------------------------------
    ~BoundaryBench()
    {
        robot.deactivate();
    }

    // -----------------------------------------------------------------------------
    void loseLink()
    {
        bus->link = false;
        robot.step(0.01_s);
        bus->link = true;
    }

    robotik::RobotRuntime robot{ repoFile(
        "tests/data/robots/simple_revolute_robot.urdf") };
    BoundaryDriver* bus = nullptr;
    robotik::ThreadedBackend* worker = nullptr;
};

// -----------------------------------------------------------------------------
TEST(ActivationBoundary, NeverEnableAfterUnhealthyPreflightWithFiniteData)
{
    for (bool threaded : { false, true })
    {
        SCOPED_TRACE(threaded);
        BoundaryBench b(threaded);
        b.bus->failFirst = true;
        const auto started = b.robot.activate();
        EXPECT_EQ(b.bus->enables, 0);
        EXPECT_FALSE(started);
    }
}

// -----------------------------------------------------------------------------
TEST(ActivationBoundary, ActiveImpliesMotorWorkerRunning)
{
    BoundaryBench b(true);
    b.bus->skipSecond = true; // one missing sample just after enabling
    const auto started = b.robot.activate();
    EXPECT_TRUE(!started || b.worker->thread().isRunning())
        << "reads=" << b.bus->reads.load();
}

// -----------------------------------------------------------------------------
TEST(ActivationBoundary, ReplacementCannotBeAcknowledgedWithOldCalibration)
{
    BoundaryBench b;
    ASSERT_TRUE(b.robot.activate());
    b.loseLink();
    b.bus->replacement = true;
    b.robot.step(0.01_s);
    EXPECT_FALSE(b.robot.acknowledge());
    EXPECT_FALSE(b.robot.robot().resources().isAvailable("arm"));
}

// -----------------------------------------------------------------------------
TEST(ActivationBoundary, RejectOutOfRangeReconnect)
{
    BoundaryBench b;
    ASSERT_TRUE(b.robot.activate());
    b.loseLink();
    b.bus->q = 12.0; // the test URDF limits this axis to +/- pi
    b.robot.step(0.01_s);
    EXPECT_FALSE(b.robot.acknowledge());
    EXPECT_FALSE(b.robot.robot().resources().isAvailable("arm"));
}

// -----------------------------------------------------------------------------
TEST(ActivationBoundary, InvalidReconnectCannotReplayPreLossPosition)
{
    BoundaryBench b;
    ASSERT_TRUE(b.robot.activate());
    b.loseLink();
    b.bus->q = std::numeric_limits<double>::quiet_NaN();
    b.robot.step(0.01_s); // bus available, encoder not usable yet
    const int before = b.bus->sent.load();
    b.bus->q = -0.9;
    b.robot.step(0.01_s);
    EXPECT_TRUE(b.bus->sent.load() == before || b.bus->last.load() == -0.9)
        << "Old hold sent after reconnect: " << b.bus->last.load();
}

//! A driver used by the thread of the motors: all it holds is atomic.
class RemoteDriver final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    Identity identity() const override
    {
        asked_from = std::this_thread::get_id();
        return { "", replacement ? "B" : "A" };
    }
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& p_io) noexcept override
    {
        m_healthy = link.load();
        if (m_healthy)
        {
            p_io.measureJoint(0U, q.load(), 0.0);
        }
        ++reads;
        reader = std::this_thread::get_id();
    }
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo& p_io, robotik::Seconds) noexcept override
    {
        if (m_healthy)
        {
            last = p_io.target(0U);
            ++sent;
        }
    }
    // -----------------------------------------------------------------------------
    Health health() const noexcept override
    {
        return m_healthy ? Health{} : Health{ false, "bus unavailable" };
    }
    std::atomic<bool> link{ true }, replacement{ false };
    std::atomic<double> q{ -0.4 }, last{ 99.0 };
    std::atomic<int> reads{ 0 }, sent{ 0 };
    std::atomic<std::thread::id> reader{};
    mutable std::atomic<std::thread::id> asked_from{};

private:

    bool m_healthy = true;
};

//! A robot without calibration, its driver in a thread.
struct RemoteBench
{
    // -----------------------------------------------------------------------------
    RemoteBench()
    {
        robot.hold();
        auto driver = std::make_unique<RemoteDriver>();
        bus = driver.get();
        robot.connect(std::make_unique<robotik::ThreadedBackend>(
            robot.robot().joints(), std::move(driver)));
        robotik::require(robot.activate());
    }
    // -----------------------------------------------------------------------------
    ~RemoteBench()
    {
        robot.deactivate();
    }

    // -----------------------------------------------------------------------------
    //! Waits until the thread did some periods after this call.
    void waitPeriods() const
    {
        const int from = bus->reads.load();
        for (int i = 0; i < 5000 && bus->reads.load() < from + 4; ++i)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    robotik::RobotRuntime robot{ repoFile(
        "tests/data/robots/simple_revolute_robot.urdf") };
    RemoteDriver* bus = nullptr;
};

// -----------------------------------------------------------------------------
TEST(ActivationBoundary, TheThreadSendsNothingWithoutAValidPosition)
{
    RemoteBench b;
    b.robot.step(0.01_s);
    b.bus->link = false;
    b.waitPeriods();
    b.bus->q = std::numeric_limits<double>::quiet_NaN();
    b.bus->link = true;
    b.waitPeriods();
    const int before = b.bus->sent.load();
    for (int i = 0; i < 3; ++i)
    {
        b.robot.step(0.01_s);
        b.waitPeriods();
    }
    EXPECT_EQ(b.bus->sent.load(), before);
    EXPECT_FALSE(b.robot.acknowledge());

    b.bus->q = -0.9;
    b.waitPeriods();
    EXPECT_GT(b.bus->sent.load(), before);
    EXPECT_DOUBLE_EQ(b.bus->last.load(), -0.9);
}

// -----------------------------------------------------------------------------
TEST(ActivationBoundary, AnotherMachineIsSeenWithoutACalibration)
{
    RemoteBench b;
    b.bus->link = false;
    b.waitPeriods();
    b.robot.step(0.01_s);
    b.bus->replacement = true;
    b.bus->link = true;
    b.waitPeriods();
    b.robot.step(0.01_s);
    b.waitPeriods();
    b.robot.step(0.01_s);
    const auto refused = b.robot.acknowledge();
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("now 'B' answers"), std::string::npos)
        << refused.error();
    EXPECT_EQ(b.bus->asked_from.load(), b.bus->reader.load())
        << "one thread only uses the driver";

    // The first machine is plugged again.
    b.bus->replacement = false;
    robotik::require(b.robot.acknowledge());
    EXPECT_TRUE(b.robot.health().ok);

    // The other one may start, as another robot.
    b.robot.deactivate();
    b.bus->replacement = true;
    robotik::require(b.robot.activate());
}

// -----------------------------------------------------------------------------
TEST(ActivationBoundary, AJointBackInsideItsLimitsIsAccepted)
{
    BoundaryBench b;
    ASSERT_TRUE(b.robot.activate());
    b.loseLink();
    b.bus->q = 12.0;
    b.robot.step(0.01_s);
    EXPECT_NE(std::string(b.robot.health().why).find("outside its limits"),
              std::string::npos);
    b.bus->q = 1.0;
    b.robot.step(0.01_s);
    robotik::require(b.robot.acknowledge());
    EXPECT_TRUE(b.robot.robot().resources().isAvailable("arm"));
    EXPECT_DOUBLE_EQ(b.robot.robot().joints().target(0), 1.0);
}
} // namespace
