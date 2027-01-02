// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TestRecoveryOutputs.cpp
//! What the drive of a real robot really receives during a fault.
//!
//! The first ten tests come from an audit of the commit e61eb7e. One changed:
//! a program cannot call write() any more, the test uses the door of the
//! libraries. They read the targets given to the driver, not what the runtime
//! says of itself. The encoder does not follow the targets. The last tests are
//! about the thread of the motors, the end of a program and each mode.
// ****************************************************************************

#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Calibration.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/ThreadedBackend.hpp"
#include "main.hpp"
#include "runtime/Robot/RuntimeInternals.hpp"
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace
{
using namespace robotik::literals;
using namespace std::chrono_literals;

//! A position drive that keeps the targets it gets.
class OutputRecorder final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    Identity identity() const override
    {
        return { "simple_revolute_robot", replacement.load() ? "B" : "A" };
    }
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& io) noexcept override
    {
        busOk = online.load();
        if (busOk)
        {
            io.measureJoint(0U, angle.load(), 0.0);
            io.measureFault(0U, hot.load() ? "hot" : "");
        }
        ++reads;
    }
    // -----------------------------------------------------------------------------
    Health health() const noexcept override
    {
        return busOk ? Health{} : Health{ false, "offline" };
    }
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo& io, robotik::Seconds) noexcept override
    {
        // Respect the HAL contract. No writes on reconnection until a good read.
        if (!online.load() || !busOk || !robotik::isPositionMode(io.mode(0U)))
        {
            return;
        }
        const double value = io.target(0U);
        target = value;
        if (!std::isfinite(value) || std::abs(value) > 3.2)
        {
            ++outside;
        }
        ++writes;
    }
    std::atomic<bool> online{ true }, replacement{ false }, hot{ false };
    std::atomic<double> angle{ -0.4 }, target{ 0.0 };
    std::atomic<int> reads{ 0 }, writes{ 0 }, outside{ 0 };

private:

    bool busOk = true;
};

//! The machine A with its calibration, active.
struct OutputBench
{
    // -----------------------------------------------------------------------------
    explicit OutputBench(bool threaded = false)
    {
        runtime.hold();
        runtime.addActuator<robotik::JointGroup>("arm");
        auto driver = std::make_unique<OutputRecorder>();
        log = driver.get();
        if (threaded)
        {
            runtime.connect(std::make_unique<robotik::ThreadedBackend>(
                runtime.robot().joints(),
                std::move(driver),
                robotik::ThreadedBackend::Settings{ .period = 0.002_s }));
        }
        else
        {
            runtime.connect(std::move(driver));
        }
        robotik::require(
            runtime.setCalibration(robotik::require(robotik::parseCalibration(
                "model simple_revolute_robot\n"
                "serial A\noffset revolute_joint 0 rad\n"))));
        robotik::require(runtime.activate());
    }
    // -----------------------------------------------------------------------------
    ~OutputBench()
    {
        runtime.deactivate();
    }

    // -----------------------------------------------------------------------------
    void step()
    {
        runtime.step(0.01_s);
    }
    // -----------------------------------------------------------------------------
    void disconnect()
    {
        log->online = false;
        step();
    }
    // -----------------------------------------------------------------------------
    void reconnect(double position)
    {
        log->angle = position;
        log->online = true;
        step();
    }
    // -----------------------------------------------------------------------------
    bool waitReads(int count) const
    {
        const int goal = log->reads.load() + count;
        const auto limit = std::chrono::steady_clock::now() + 2s;
        while (log->reads.load() < goal)
        {
            if (std::chrono::steady_clock::now() >= limit)
            {
                return false;
            }
            std::this_thread::sleep_for(1ms);
        }
        return true;
    }

    robotik::RobotRuntime runtime{ repoFile(
        "tests/data/robots/simple_revolute_robot.urdf") };
    OutputRecorder* log = nullptr;
};

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, NormalReturnDoesNotReplayTheOldGoal)
{
    OutputBench b;
    b.runtime.robot().joints().moveTo(0U, 0.7);
    b.step();
    b.disconnect();
    b.reconnect(-0.9);
    b.step();
    EXPECT_FALSE(b.runtime.robot().resources().isAvailable("arm"));
    EXPECT_DOUBLE_EQ(b.log->target.load(), -0.9);
    EXPECT_TRUE(b.runtime.acknowledge());
}

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, ACableBackBetweenTwoStepsSendsNoOldTarget)
{
    // A simple driver: it sends what it gets, and does not wait for a read.
    class SimpleDrive final: public robotik::RobotBackend
    {
    public:

        // -----------------------------------------------------------------------------
        void attach(robotik::RobotIo&) override {}
        // -----------------------------------------------------------------------------
        void reset(robotik::RobotIo&) override {}
        // -----------------------------------------------------------------------------
        void write(robotik::RobotIo& p_io, robotik::Seconds) noexcept override
        {
            angle = plugged ? p_io.target(0U) : angle;
        }
        // -----------------------------------------------------------------------------
        void read(robotik::RobotIo& p_io) noexcept override
        {
            if (plugged)
            {
                p_io.measureJoint(0U, angle, 0.0);
            }
        }
        // -----------------------------------------------------------------------------
        Health health() const noexcept override
        {
            return plugged ? Health{} : Health{ false, "unplugged" };
        }

        double angle = -0.4;
        bool plugged = true;
    };

    robotik::RobotRuntime runtime{ repoFile(
        "tests/data/robots/simple_revolute_robot.urdf") };
    runtime.hold();
    auto driver = std::make_unique<SimpleDrive>();
    SimpleDrive& arm = *driver;
    runtime.connect(std::move(driver));
    robotik::require(runtime.activate());
    runtime.step(0.01_s);

    arm.plugged = false;
    runtime.step(0.01_s);
    arm.angle = -0.9; // pushed by hand
    arm.plugged = true;
    for (int i = 0; i < 3; ++i)
    {
        runtime.step(0.01_s);
        EXPECT_DOUBLE_EQ(arm.angle, -0.9) << "step " << i;
    }
    robotik::require(runtime.acknowledge());
    runtime.step(0.01_s);
    EXPECT_DOUBLE_EQ(arm.angle, -0.9);
}

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, RejectedOutOfRangePositionMustNeverBecomeATarget)
{
    OutputBench b;
    b.disconnect();
    b.reconnect(12.0); // URDF limits are approximately +/- pi.
    ASSERT_FALSE(b.runtime.acknowledge());
    b.log->angle = 1.0; // the new encoder sample is back in range
    b.step();
    b.step();
    EXPECT_EQ(b.log->outside.load(), 0)
        << "last target = " << b.log->target.load();
}

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, FastLoopAlsoRejectsOutOfRangeHold)
{
    OutputBench b(true);
    b.log->online = false;
    ASSERT_TRUE(b.waitReads(4));
    b.step();
    ASSERT_FALSE(b.runtime.health().ok);
    b.log->angle = 12.0;
    b.log->online = true;
    ASSERT_TRUE(b.waitReads(5));
    // No mission step during those motor periods.
    EXPECT_EQ(b.log->outside.load(), 0)
        << "last target = " << b.log->target.load();
}

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, RejectedReplacementReceivesNoMorePositionTargets)
{
    OutputBench b;
    b.disconnect();
    b.log->replacement = true;
    b.reconnect(0.8);
    ASSERT_FALSE(b.runtime.acknowledge());
    const int before = b.log->writes.load();
    b.step();
    b.step();
    EXPECT_EQ(b.log->writes.load(), before);
}

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, AcknowledgementCannotRestoreAStalePosition)
{
    OutputBench b;
    b.disconnect();
    b.reconnect(-0.9);
    b.log->angle = 0.1; // changed between last step and operator confirmation
    const int before = b.log->writes.load();
    if (b.runtime.acknowledge())
    {
        b.step();
        EXPECT_TRUE(b.log->writes.load() == before ||
                    b.log->target.load() == 0.1)
            << "last target = " << b.log->target.load();
    }
}

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, MotorFaultDoesNotKeepDrivingToADistantGoal)
{
    OutputBench b;
    b.runtime.robot().joints().moveTo(0U, 0.7);
    b.log->hot = true;
    b.step();
    ASSERT_FALSE(b.runtime.robot().resources().isAvailable("arm"));
    const int before = b.log->writes.load();
    b.step();
    EXPECT_TRUE(b.log->writes.load() == before || b.log->target.load() != 0.7)
        << "faulted JointGroup still receives the motion target";
}

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, RuntimeWriteAfterDeactivateCannotForwardCommands)
{
    // Public low-level API hardening. Deliberate use outside the normal step path.
    OutputBench b;
    b.runtime.deactivate();
    const int before = b.log->writes.load();
    robotik::RuntimeInternals::write(b.runtime, 0.01_s);
    EXPECT_EQ(b.log->writes.load(), before);
}
// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, ExpiredPositionGoalIsNotForwardedForever)
{
    OutputBench b(true);
    b.runtime.robot().joints().moveTo(0U, 0.7);
    b.step();
    ASSERT_TRUE(b.waitReads(4));
    ASSERT_DOUBLE_EQ(b.log->target.load(), 0.7);
    // Default patience = 100 ms. The position encoder remains at -0.4 rad.
    std::this_thread::sleep_for(160ms);
    const int before = b.log->writes.load();
    ASSERT_TRUE(b.waitReads(5));
    EXPECT_TRUE(b.log->writes.load() == before || b.log->target.load() != 0.7)
        << "mission silent for more than 100 ms, target still forwarded";
}
// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, ReleasedAxisMustNotBeEnabledByLinkFailure)
{
    OutputBench b;
    b.runtime.robot().joints().release(0U);
    b.step();
    b.disconnect();
    const int before = b.log->writes.load();
    b.reconnect(-0.9);
    b.step();
    EXPECT_EQ(b.log->writes.load(), before);
}

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, StartPoseCannotRestartTheWorkerWithAPendingGoal)
{
    OutputBench b(true);
    b.log->online = false;
    ASSERT_TRUE(b.waitReads(4));
    b.step();
    b.log->angle = -0.9;
    b.log->online = true;
    ASSERT_TRUE(b.waitReads(4));
    b.step();
    ASSERT_FALSE(b.runtime.health().ok);
    ASSERT_FALSE(b.runtime.robot().resources().isAvailable("arm"));
    b.runtime.robot().joints().moveTo(0U, 0.7);
    // A simulator setup operation must not forward a pending goal on hardware.
    try
    {
        b.runtime.setStartPose(robotik::Pose{});
    }
    catch (std::logic_error const&)
    {
        // Rejecting the operation, like reset(), is also a valid solution.
    }
    ASSERT_TRUE(b.waitReads(5));
    EXPECT_NE(b.log->target.load(), 0.7) << "no acknowledgement was given";
}

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, TheThreadSendsNothingToARefusedMachine)
{
    OutputBench b(true);
    b.log->online = false;
    ASSERT_TRUE(b.waitReads(4));
    b.step();
    b.log->replacement = true;
    b.log->online = true;
    ASSERT_TRUE(b.waitReads(4));
    b.step();
    ASSERT_TRUE(b.waitReads(4));
    b.step();
    ASSERT_FALSE(b.runtime.acknowledge());
    EXPECT_STREQ(b.runtime.health().why, "the machine is not the one expected");
    b.step();
    ASSERT_TRUE(b.waitReads(4));
    const int before = b.log->writes.load();
    b.step();
    ASSERT_TRUE(b.waitReads(10));
    EXPECT_EQ(b.log->writes.load(), before);

    // The right machine again, and a person who agrees.
    b.log->replacement = false;
    robotik::require(b.runtime.acknowledge());
    b.step();
    ASSERT_TRUE(b.waitReads(4));
    EXPECT_GT(b.log->writes.load(), before);
    EXPECT_DOUBLE_EQ(b.log->target.load(), -0.4);
}

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, ARefusalStopsTheTargetsWithoutAnotherStep)
{
    // From an audit of the commit ce57f40: the mission waits for a person, and
    // does not call step() any more.
    OutputBench b(true);
    b.log->online = false;
    ASSERT_TRUE(b.waitReads(4));
    b.step();
    b.log->replacement = true;
    b.log->online = true;
    ASSERT_TRUE(b.waitReads(4));
    b.step();
    ASSERT_FALSE(b.runtime.acknowledge());
    int const before = b.log->writes.load();
    ASSERT_TRUE(b.waitReads(12));
    EXPECT_EQ(b.log->writes.load(), before);

    // Lost and back: the agreement is still missing.
    b.log->online = false;
    ASSERT_TRUE(b.waitReads(4));
    b.step();
    b.log->online = true;
    for (int i = 0; i < 3; ++i)
    {
        ASSERT_TRUE(b.waitReads(4));
        b.step();
    }
    ASSERT_TRUE(b.waitReads(4));
    EXPECT_EQ(b.log->writes.load(), before);

    b.log->replacement = false;
    robotik::require(b.runtime.acknowledge());
    b.step();
    ASSERT_TRUE(b.waitReads(4));
    EXPECT_GT(b.log->writes.load(), before);
}

//! A drive that answers late to the question "which machine are you?".
class SlowIdentity final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    Identity identity() const override
    {
        while (stuck.load())
        {
            std::this_thread::sleep_for(1ms);
        }
        return {};
    }
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& p_io) noexcept override
    {
        m_ok = online.load();
        p_io.measureJoint(0U, 0.1, 0.0);
        ++reads;
    }
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo&, robotik::Seconds) noexcept override
    {
        ++writes;
    }
    // -----------------------------------------------------------------------------
    Health health() const noexcept override
    {
        return m_ok ? Health{} : Health{ false, "offline" };
    }
    std::atomic<bool> online{ true }, stuck{ false };
    std::atomic<int> reads{ 0 }, writes{ 0 };

private:

    bool m_ok = true;
};

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, ADriveThatDoesNotAnswerDoesNotBlockTheMission)
{
    robotik::RobotRuntime runtime{ repoFile(
        "tests/data/robots/simple_revolute_robot.urdf") };
    auto owned = std::make_unique<SlowIdentity>();
    SlowIdentity& drive = *owned;
    runtime.connect(std::make_unique<robotik::ThreadedBackend>(
        runtime.robot().joints(),
        std::move(owned),
        robotik::ThreadedBackend::Settings{ .period = 0.002_s,
                                            .answer_patience = 0.02_s }));
    robotik::require(runtime.activate());
    const auto stepUntil = [&](char const* p_why)
    {
        for (int i = 0; i < 2000; ++i)
        {
            runtime.step(0.01_s);
            if (std::string(runtime.health().why).find(p_why) !=
                std::string::npos)
            {
                return true;
            }
            std::this_thread::sleep_for(1ms);
        }
        return false;
    };
    drive.online = false;
    ASSERT_TRUE(stepUntil("offline"));
    drive.online = true;
    ASSERT_TRUE(stepUntil("acknowledge"));

    drive.stuck = true;
    const auto refused = runtime.acknowledge();
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("does not answer"), std::string::npos)
        << refused.error();
    runtime.step(0.01_s);
    EXPECT_FALSE(runtime.health().ok);

    // It answers at last: this is not an agreement, and no target goes out.
    int const before = drive.writes.load();
    drive.stuck = false;
    ASSERT_TRUE(stepUntil("acknowledge"));
    EXPECT_EQ(drive.writes.load(), before);
    robotik::require(runtime.acknowledge());
    runtime.deactivate();
}

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, TheEndOfAProgramStopsTheDrives)
{
    class Powered final: public robotik::RobotBackend
    {
    public:

        // -----------------------------------------------------------------------------
        explicit Powered(bool& p_power) : m_power(p_power) {}
        // -----------------------------------------------------------------------------
        void attach(robotik::RobotIo&) override {}
        // -----------------------------------------------------------------------------
        void reset(robotik::RobotIo&) override {}
        // -----------------------------------------------------------------------------
        bool activate(robotik::RobotIo&) noexcept override
        {
            m_power = true;
            return true;
        }
        // -----------------------------------------------------------------------------
        void deactivate(robotik::RobotIo&) noexcept override
        {
            m_power = false;
        }
        // -----------------------------------------------------------------------------
        void read(robotik::RobotIo& p_io) noexcept override
        {
            p_io.measureJoint(0U, 0.1, 0.0);
        }
        // -----------------------------------------------------------------------------
        void write(robotik::RobotIo&, robotik::Seconds) noexcept override {}

    private:

        bool& m_power;
    };
    bool power = false;
    {
        robotik::RobotRuntime runtime{ repoFile(
            "tests/data/robots/simple_revolute_robot.urdf") };
        runtime.addActuator<robotik::JointGroup>("arm");
        runtime.connect(std::make_unique<Powered>(power));
        robotik::require(runtime.activate());
        EXPECT_TRUE(power);
    }
    EXPECT_FALSE(power);
}

// -----------------------------------------------------------------------------
TEST(RecoveryOutputs, AStoppedJointStaysWhereItWasAtTheFirstCall)
{
    OutputBench b;
    robotik::JointSet& joints = b.runtime.robot().joints();
    robotik::Revolute const joint = joints.requireRevolute(0U);
    joints.moveTo(0U, 0.7);
    joints.stop(0U);
    EXPECT_DOUBLE_EQ(joints.target(0U), -0.4);
    // It sags a little under its weight: the target does not follow it.
    robotik::RuntimeInternals::measureJoint(b.runtime,
                                            joint,
                                            robotik::Radians(-0.41),
                                            robotik::AngularVelocity(0.0));
    joints.stop(0U);
    EXPECT_DOUBLE_EQ(joints.target(0U), -0.4);
    // A command given during the fault is forgotten at the next step.
    joints.moveTo(0U, 0.7);
    joints.stop(0U);
    EXPECT_DOUBLE_EQ(joints.target(0U), -0.41);

    joints.push(0U, 3.0);
    joints.stop(0U);
    EXPECT_EQ(joints.mode(0U), robotik::JointMode::Position);
    joints.release(0U);
    joints.stop(0U);
    EXPECT_EQ(joints.mode(0U), robotik::JointMode::Disabled);
}
} // namespace
