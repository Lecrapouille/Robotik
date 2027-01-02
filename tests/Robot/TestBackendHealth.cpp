// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"
#include "RobotIK/Robot/ThreadedBackend.hpp"
#include "runtime/Robot/RuntimeInternals.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace robotik::literals;

//! A hardware driver without hardware: the joints follow their targets, and
//! the test cuts the link.
class FakeDriver final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo&, robotik::Seconds) noexcept override {}
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& p_io) noexcept override
    {
        p_io.followPositionTargets();
        p_io.measureFault(broken, why);
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] Health health() const noexcept override
    {
        return link ? Health{} : Health{ false, "link lost" };
    }

    bool link = true;            //!< The test cuts it.
    robotik::JointId broken = 0; //!< The motor that @ref why is about.
    char const* why = "";        //!< Its fault.
};

// ----------------------------------------------------------------------------
TEST(BackendHealth, ALostLinkFailsTheActuatorsUntilAPersonAgrees)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    runtime.addActuator<robotik::JointGroup>("arm");
    auto owned = std::make_unique<FakeDriver>();
    FakeDriver& driver = *owned;
    runtime.connect(std::move(owned));
    robotik::require(runtime.activate());
    robotik::ResourceManager const& resources = runtime.robot().resources();

    // A driver is not a simulated world.
    EXPECT_EQ(runtime.physics(), nullptr);

    runtime.step(0.01_s);
    EXPECT_TRUE(runtime.health().ok);
    EXPECT_TRUE(resources.isAvailable("arm"));

    driver.link = false;
    runtime.step(0.01_s);
    EXPECT_FALSE(runtime.health().ok);
    EXPECT_STREQ(runtime.health().why, "link lost");
    EXPECT_FALSE(resources.isAvailable("arm"));
    EXPECT_FALSE(runtime.acknowledge()) << "the link is still lost";

    // The link is back, which is not enough.
    driver.link = true;
    for (int i = 0; i < 10; ++i)
    {
        EXPECT_EQ(runtime.step(0.01_s),
                  robotik::RobotRuntime::StepStatus::UNHEALTHY);
    }
    EXPECT_NE(std::string(runtime.health().why).find("acknowledge"),
              std::string::npos);
    EXPECT_FALSE(resources.isAvailable("arm"));

    robotik::require(runtime.acknowledge());
    EXPECT_TRUE(runtime.health().ok);
    EXPECT_EQ(runtime.step(0.01_s), robotik::RobotRuntime::StepStatus::OK);
    EXPECT_TRUE(runtime.health().ok);
    EXPECT_TRUE(resources.isAvailable("arm"));
}

// ----------------------------------------------------------------------------
TEST(BackendHealth, AFaultOfTheScenarioStaysAfterTheLinkIsBack)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    runtime.addActuator<robotik::JointGroup>("arm");
    auto owned = std::make_unique<FakeDriver>();
    FakeDriver& driver = *owned;
    runtime.connect(std::move(owned));
    robotik::require(runtime.activate());

    runtime.resources().fail("arm"); // a fault, before the loss
    driver.link = false;
    runtime.step(0.01_s);
    driver.link = true;
    runtime.step(0.01_s);
    robotik::require(runtime.acknowledge());
    EXPECT_FALSE(runtime.robot().resources().isAvailable("arm"));
}

// ----------------------------------------------------------------------------
TEST(BackendHealth, AFaultDuringTheLossStaysAfterTheLinkIsBack)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    runtime.addActuator<robotik::JointGroup>("arm");
    auto owned = std::make_unique<FakeDriver>();
    FakeDriver& driver = *owned;
    runtime.connect(std::move(owned));
    robotik::require(runtime.activate());
    robotik::ResourceManager& resources = runtime.resources();

    driver.link = false;
    runtime.step(0.01_s);
    resources.fail("arm"); // a fault of the scenario, during the loss
    EXPECT_TRUE(
        resources.hasFault(resources.find("arm"), robotik::FaultCause::LINK));
    driver.link = true;
    runtime.step(0.01_s);
    robotik::require(runtime.acknowledge());
    EXPECT_FALSE(resources.isAvailable("arm"));
    EXPECT_FALSE(
        resources.hasFault(resources.find("arm"), robotik::FaultCause::LINK));

    // A reset of the scenario ends its faults, not a lost link.
    driver.link = false;
    runtime.step(0.01_s);
    resources.restoreAll();
    EXPECT_FALSE(resources.isAvailable("arm"));
    driver.link = true;
    runtime.step(0.01_s);
    robotik::require(runtime.acknowledge());
    EXPECT_TRUE(resources.isAvailable("arm"));
}

// ----------------------------------------------------------------------------
//! One motor in fault stops its actuator, not the rest of the robot, even when
//! a group holds every joint.
TEST(BackendHealth, AMotorInFaultFailsItsActuatorAlone)
{
    robotik::RoboticCell team;
    robotik::RobotRuntime& arm = team.addRobot(
        "arm",
        repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf"));
    using Names = std::vector<std::string>;
    arm.addActuator<robotik::JointGroup>("whole");
    arm.addActuator<robotik::JointGroup>("shoulder",
                                         Names{ "joint1", "joint2" });
    arm.addActuator<robotik::JointGroup>("wrist", Names{ "joint5", "joint6" });
    auto owned = std::make_unique<FakeDriver>();
    FakeDriver& driver = *owned;
    arm.connect(std::move(owned));
    robotik::require(team.activate());
    robotik::ResourceManager& resources = arm.resources();
    robotik::JointSet const& joints = arm.robot().joints();
    auto const failed = [&resources](char const* p_name)
    { return resources.hasFailed(resources.find(p_name)); };

    using Status = robotik::RobotRuntime::StepStatus;
    EXPECT_EQ(team.step(0.01_s), Status::OK);
    EXPECT_TRUE(team.describeFaults().empty());

    // The robot is still driven: only the wrist, and the group that contains
    // it, cannot be used.
    driver.broken = joints.require("joint5");
    driver.why = "too hot";
    EXPECT_EQ(team.step(0.01_s), Status::OK);
    EXPECT_TRUE(failed("arm.wrist"));
    EXPECT_FALSE(failed("arm.whole"));
    EXPECT_FALSE(resources.isAvailable("arm.whole"));
    EXPECT_TRUE(resources.isAvailable("arm.shoulder"));
    EXPECT_EQ(team.describeFaults(), Names{ "arm: joint5: too hot" });

    // A new run does not repair a motor; the driver says when it works.
    resources.restoreAll();
    EXPECT_TRUE(failed("arm.wrist"));
    driver.why = "";
    EXPECT_EQ(team.step(0.01_s), Status::OK);
    EXPECT_TRUE(resources.isAvailable("arm.whole"));

    // A fault of the scenario stays when the motor is repaired.
    driver.why = "too hot";
    team.step(0.01_s);
    resources.fail("arm.wrist");
    driver.why = "";
    team.step(0.01_s);
    EXPECT_FALSE(resources.isAvailable("arm.wrist"));
}

// ----------------------------------------------------------------------------
//! A driver whose drives may refuse to start, and that keeps what it got
//! when it stopped.
class DriveDriver final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo&, robotik::Seconds) noexcept override
    {
        ++writes;
    }
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& p_io) noexcept override
    {
        p_io.followPositionTargets();
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] bool activate(robotik::RobotIo&) noexcept override
    {
        powered = ready;
        return ready;
    }

    // -----------------------------------------------------------------------------
    void deactivate(robotik::RobotIo& p_robot) noexcept override
    {
        powered = false;
        stopped_mode = p_robot.mode(0);
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] Health health() const noexcept override
    {
        return ready ? Health{} : Health{ false, "drive not ready" };
    }

    bool ready = false; //!< The test makes the drives ready.
    bool powered = false;
    int writes = 0;
    robotik::JointMode stopped_mode = robotik::JointMode::Position;
};

// ----------------------------------------------------------------------------
TEST(RuntimeLifecycle, TheBackendStartsAndStopsWithTheRobot)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_diff_drive_robot.urdf"));
    auto& motor = runtime.addActuator<robotik::Motor>(
        "left_motor", runtime.robot().joints().name(0));
    auto owned = std::make_unique<DriveDriver>();
    DriveDriver& driver = *owned;
    runtime.connect(std::move(owned));
    using Status = robotik::RobotRuntime::StepStatus;

    // The drives refuse: the robot stays prepared, the refusal says why.
    robotik::Result<void> const refused = runtime.activate();
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("drive not ready"), std::string::npos);
    EXPECT_EQ(runtime.stage(), robotik::RobotRuntime::Stage::PREPARED);
    EXPECT_STREQ(runtime.health().why, "drive not ready");
    EXPECT_EQ(runtime.step(0.01_s), Status::NOT_ACTIVE);
    EXPECT_EQ(driver.writes, 0);

    driver.ready = true;
    robotik::require(runtime.activate());
    EXPECT_EQ(runtime.stage(), robotik::RobotRuntime::Stage::ACTIVE);
    EXPECT_TRUE(driver.powered);
    EXPECT_EQ(runtime.step(0.01_s), Status::OK);
    EXPECT_EQ(driver.writes, 1);

    // Stopped: the driver gets the safe state of the actuators, then stops.
    motor.axis().spin(robotik::AngularVelocity(2.0));
    runtime.deactivate();
    EXPECT_FALSE(driver.powered);
    EXPECT_EQ(driver.stopped_mode, robotik::JointMode::Disabled);
}

// ----------------------------------------------------------------------------
TEST(RuntimeLifecycle, DevicesAreFixedWhileTheRobotIsPrepared)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    EXPECT_EQ(runtime.stage(), robotik::RobotRuntime::Stage::CONFIGURED);
    runtime.addActuator<robotik::JointGroup>("arm");
    runtime.connect(std::make_unique<FakeDriver>());

    robotik::require(runtime.prepare());
    EXPECT_EQ(runtime.stage(), robotik::RobotRuntime::Stage::PREPARED);
    EXPECT_THROW(runtime.addActuator<robotik::JointGroup>("hand"),
                 std::logic_error);
    EXPECT_THROW(runtime.connect(std::make_unique<FakeDriver>()),
                 std::logic_error);

    robotik::require(runtime.activate());
    EXPECT_EQ(runtime.stage(), robotik::RobotRuntime::Stage::ACTIVE);
    EXPECT_THROW(runtime.cleanup(), std::logic_error)
        << "an active robot is stopped first";

    // Back to the start: devices may be added again.
    runtime.deactivate();
    EXPECT_EQ(runtime.stage(), robotik::RobotRuntime::Stage::PREPARED);
    runtime.cleanup();
    EXPECT_EQ(runtime.stage(), robotik::RobotRuntime::Stage::CONFIGURED);
    runtime.addActuator<robotik::JointGroup>("hand");
}

// ----------------------------------------------------------------------------
TEST(RuntimeLifecycle, AStepNeedsAnActiveRobotAndSaysWhatHappened)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    runtime.addActuator<robotik::JointGroup>("arm");
    auto owned = std::make_unique<FakeDriver>();
    FakeDriver& driver = *owned;
    runtime.connect(std::move(owned));

    // Not started: a step moves nothing and does not start the robot.
    using Status = robotik::RobotRuntime::StepStatus;
    EXPECT_EQ(runtime.step(0.01_s), Status::NOT_ACTIVE);
    EXPECT_EQ(runtime.stage(), robotik::RobotRuntime::Stage::CONFIGURED);
    EXPECT_DOUBLE_EQ(runtime.time().value(), 0.0);

    robotik::require(runtime.activate());
    EXPECT_EQ(runtime.step(0.01_s), Status::OK);

    // A bad period moves nothing and throws nothing.
    double const nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(runtime.step(0.0_s), Status::INVALID_PERIOD);
    EXPECT_EQ(runtime.step(robotik::Seconds(-0.01)), Status::INVALID_PERIOD);
    EXPECT_EQ(runtime.step(robotik::Seconds(nan)), Status::INVALID_PERIOD);
    EXPECT_DOUBLE_EQ(runtime.time().value(), 0.01);

    driver.link = false;
    EXPECT_EQ(runtime.step(0.01_s), Status::UNHEALTHY);
    driver.link = true;
    EXPECT_EQ(runtime.step(0.01_s), Status::UNHEALTHY);

    // Stopped: the actuators are safe, and a step does not start it again.
    runtime.deactivate();
    EXPECT_EQ(runtime.step(0.01_s), Status::NOT_ACTIVE);
    EXPECT_EQ(runtime.stage(), robotik::RobotRuntime::Stage::PREPARED);
    EXPECT_DOUBLE_EQ(runtime.time().value(), 0.03);
    robotik::require(runtime.activate());
    EXPECT_EQ(runtime.step(0.01_s), Status::OK);
}

// ----------------------------------------------------------------------------
TEST(RuntimeLifecycle, ACellStartsAllItsRobotsOrNone)
{
    std::filesystem::path const urdf =
        repoFile("tests/data/robots/simple_diff_drive_robot.urdf");
    robotik::RoboticCell cell;
    std::vector<DriveDriver*> drivers;
    for (char const* name : { "left", "right" })
    {
        auto owned = std::make_unique<DriveDriver>();
        drivers.push_back(owned.get());
        cell.addRobot(name, urdf).connect(std::move(owned));
    }
    using Status = robotik::RobotRuntime::StepStatus;

    // The second robot refuses: the first one, already started, stops.
    drivers[0]->ready = true;
    robotik::Result<void> const refused = cell.activate();
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("'right' did not start: drive not ready"),
              std::string::npos)
        << refused.error();
    EXPECT_FALSE(cell.isActive());
    EXPECT_FALSE(drivers[0]->powered);
    EXPECT_EQ(cell.step(0.01_s), Status::NOT_ACTIVE);
    EXPECT_EQ(drivers[0]->writes, 0);

    // The drives are ready: the same call starts them all.
    drivers[1]->ready = true;
    robotik::require(cell.activate());
    EXPECT_TRUE(cell.isActive());
    EXPECT_EQ(cell.step(0.01_s), Status::OK);

    // Stopped, then started again: the clock goes on.
    cell.deactivate();
    EXPECT_FALSE(drivers[1]->powered);
    EXPECT_EQ(cell.step(0.01_s), Status::NOT_ACTIVE);
    robotik::require(cell.activate());
    EXPECT_EQ(cell.step(0.01_s), Status::OK);
    EXPECT_NEAR(cell.time().value(), 0.02, 1e-12);
}

// ****************************************************************************
//! An arm that a person can push. Its motor goes to its target at once, and
//! the driver keeps the first target that it got.
// ****************************************************************************
class PushedArm final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo& p_io, robotik::Seconds) noexcept override
    {
        // After a loss, no target goes out before a read (see RobotBackend).
        m_known = m_known && link;
        if (m_known && p_io.mode(0U) == robotik::JointMode::Position)
        {
            angle = p_io.target(0U);
            if (writes == 0)
            {
                first = p_io.target(0U);
            }
            ++writes;
        }
    }
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& p_io) noexcept override
    {
        if (link)
        {
            p_io.measureJoint(0U, angle, 0.0);
            m_known = true;
        }
    }
    // -----------------------------------------------------------------------------
    void deactivate(robotik::RobotIo&) noexcept override
    {
        writes = 0;
    }
    // -----------------------------------------------------------------------------
    [[nodiscard]] Health health() const noexcept override
    {
        return link ? Health{} : Health{ false, "link lost" };
    }

    std::atomic<double> angle = -0.4; //!< Where the arm is.
    std::atomic<double> first = 99.0; //!< First target since the start.
    std::atomic<int> writes = 0;      //!< Targets since the start.
    std::atomic<bool> link = true;    //!< The test cuts it.

private:

    bool m_known = false; //!< The position was read since the last loss.
};

// ****************************************************************************
//! The arm was pushed to -0.4 rad while it was off; its home is 0.3 rad.
// ****************************************************************************
struct PushedBench
{
    //! @param p_apart True to drive the arm from its own thread.
    explicit PushedBench(bool p_apart = false)
    {
        robotik::JointPosture home;
        runtime.hold(home.set("revolute_joint", 0.3_rad));
        auto owned = std::make_unique<PushedArm>();
        arm = owned.get();
        if (p_apart)
        {
            auto thread = std::make_unique<robotik::ThreadedBackend>(
                runtime.robot().joints(),
                std::move(owned),
                robotik::ThreadedBackend::Settings{ .period = 0.002_s });
            apart = thread.get();
            runtime.connect(std::move(thread));
        }
        else
        {
            runtime.connect(std::move(owned));
        }
    }

    robotik::RobotRuntime runtime{ repoFile(
        "tests/data/robots/simple_revolute_robot.urdf") };
    PushedArm* arm = nullptr;
    robotik::ThreadedBackend* apart = nullptr; //!< Null without a thread.
};

// ----------------------------------------------------------------------------
TEST(RealStart, TheFirstCommandIsThePositionMeasuredNotHome)
{
    PushedBench bench;
    robotik::JointSet& joints = bench.runtime.robot().joints();
    robotik::require(bench.runtime.activate());
    EXPECT_EQ(bench.arm->writes, 0);
    EXPECT_DOUBLE_EQ(joints.position(0), -0.4) << "known before the first step";
    EXPECT_DOUBLE_EQ(joints.home(0), 0.3) << "home stays a place to go";

    bench.runtime.step(0.01_s);
    EXPECT_DOUBLE_EQ(bench.arm->first, -0.4);

    // The arm goes home when the program asks.
    joints.moveTo(0, joints.home(0));
    bench.runtime.step(0.01_s);
    EXPECT_DOUBLE_EQ(bench.arm->angle, 0.3);
}

// ----------------------------------------------------------------------------
TEST(RealStart, ADriverInItsOwnThreadDoesTheSame)
{
    PushedBench bench(true);
    robotik::require(bench.runtime.activate());
    for (int i = 0; i < 5000 && bench.arm->writes < 5; ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    bench.runtime.step(0.01_s);
    EXPECT_GE(bench.arm->writes, 5);
    EXPECT_DOUBLE_EQ(bench.arm->first, -0.4);
    EXPECT_DOUBLE_EQ(bench.arm->angle, -0.4);
    bench.runtime.deactivate();
}

// ----------------------------------------------------------------------------
TEST(RealStart, AnOldTargetIsForgottenAtTheNextStart)
{
    PushedBench bench;
    robotik::JointSet& joints = bench.runtime.robot().joints();
    robotik::require(bench.runtime.activate());
    joints.moveTo(0, 1.0);
    bench.runtime.deactivate();
    robotik::require(bench.runtime.activate());
    bench.runtime.step(0.01_s);
    EXPECT_DOUBLE_EQ(bench.arm->first, -0.4);
}

// ----------------------------------------------------------------------------
TEST(RealStart, AnArmPushedDuringALostLinkWaitsForAPerson)
{
    PushedBench bench;
    robotik::RobotRuntime& runtime = bench.runtime;
    robotik::JointSet& joints = runtime.robot().joints();
    robotik::require(runtime.activate());
    runtime.step(0.01_s);
    bench.arm->link = false;
    runtime.step(0.01_s);
    bench.arm->angle = -0.9;

    // The read that finds the link comes before the next command.
    robotik::RuntimeInternals::write(runtime, 0.01_s);
    bench.arm->link = true;
    robotik::RuntimeInternals::read(runtime, 0.01_s);

    // A program that gives commands in a loop moves nothing.
    for (int i = 0; i < 10; ++i)
    {
        joints.moveTo(0, 1.0);
        runtime.step(0.01_s);
        EXPECT_DOUBLE_EQ(bench.arm->angle, -0.9);
    }

    // Pushed again while it waits: it holds the place of the agreement.
    bench.arm->angle = -0.7;
    robotik::RuntimeInternals::read(runtime, 0.01_s);
    robotik::require(runtime.acknowledge());
    runtime.step(0.01_s);
    EXPECT_DOUBLE_EQ(bench.arm->angle, -0.7);
    joints.moveTo(0, 1.0);
    runtime.step(0.01_s);
    EXPECT_DOUBLE_EQ(bench.arm->angle, 1.0);
}

// ----------------------------------------------------------------------------
TEST(RealStart, ToStartAgainIsToAcknowledge)
{
    PushedBench bench;
    robotik::require(bench.runtime.activate());
    bench.arm->link = false;
    bench.runtime.step(0.01_s);
    bench.arm->link = true;
    bench.runtime.step(0.01_s);
    bench.runtime.deactivate();
    robotik::require(bench.runtime.activate());
    EXPECT_EQ(bench.runtime.step(0.01_s),
              robotik::RobotRuntime::StepStatus::OK);
}

// ----------------------------------------------------------------------------
//! The thread of the motors sees the link before the mission: it must not use
//! a target that the mission decided before the loss.
TEST(RealStart, TheThreadOfTheMotorsForgetsTheOldTarget)
{
    PushedBench bench(true);
    robotik::RobotRuntime& runtime = bench.runtime;
    robotik::JointSet& joints = runtime.robot().joints();
    auto const waitPeriods = [&]
    {
        std::uint64_t const from = bench.apart->thread().countPeriods();
        for (int i = 0;
             i < 5000 && bench.apart->thread().countPeriods() < from + 5U;
             ++i)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    robotik::require(runtime.activate());
    joints.moveTo(0, 1.0);
    runtime.step(0.01_s);
    waitPeriods();
    ASSERT_DOUBLE_EQ(bench.arm->angle, 1.0);

    // Lost, pushed and back while the mission does nothing.
    bench.arm->link = false;
    waitPeriods();
    bench.arm->angle = -0.9;
    bench.arm->link = true;
    waitPeriods();
    EXPECT_DOUBLE_EQ(bench.arm->angle, -0.9);

    // The mission learns it, even if the link is back already. Its own target,
    // still 1 rad, does not go out.
    for (int i = 0; i < 5; ++i)
    {
        EXPECT_EQ(runtime.step(0.01_s),
                  robotik::RobotRuntime::StepStatus::UNHEALTHY);
        waitPeriods();
        EXPECT_DOUBLE_EQ(bench.arm->angle, -0.9);
    }
    robotik::require(runtime.acknowledge());
    joints.moveTo(0, 0.5);
    EXPECT_EQ(runtime.step(0.01_s), robotik::RobotRuntime::StepStatus::OK);
    waitPeriods();
    EXPECT_DOUBLE_EQ(bench.arm->angle, 0.5);
    runtime.deactivate();
}

// ----------------------------------------------------------------------------
TEST(RealStart, AnEncoderWithoutAValueRefusesTheStart)
{
    for (bool const apart : { false, true })
    {
        PushedBench bench(apart);
        bench.arm->angle = std::numeric_limits<double>::quiet_NaN();
        robotik::Result<void> const started = bench.runtime.activate();
        ASSERT_FALSE(started);
        EXPECT_NE(
            started.error().find("'revolute_joint' has no valid position"),
            std::string::npos)
            << started.error();
        EXPECT_EQ(bench.arm->writes, 0);
        EXPECT_FALSE(bench.runtime.health().ok);

        // The encoder works again: the same call starts the robot.
        bench.arm->angle = -0.4;
        robotik::require(bench.runtime.activate());
        bench.runtime.deactivate();
    }
}

// ----------------------------------------------------------------------------
TEST(RealStart, ALinkLostAtTheStartRefusesIt)
{
    for (bool const apart : { false, true })
    {
        PushedBench bench(apart);
        bench.arm->link = false;
        robotik::Result<void> const started = bench.runtime.activate();
        ASSERT_FALSE(started);
        EXPECT_NE(started.error().find("link lost"), std::string::npos)
            << started.error();
        EXPECT_EQ(bench.arm->writes, 0);

        // Repaired: the health is good at once, before the first step.
        bench.arm->link = true;
        robotik::require(bench.runtime.activate());
        EXPECT_TRUE(bench.runtime.health().ok);
        bench.runtime.deactivate();
    }
}

// ****************************************************************************
//! A driver that forgets to give the positions.
// ****************************************************************************
class SilentDriver final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    bool activate(robotik::RobotIo&) noexcept override
    {
        ADD_FAILURE() << "no power for a robot that is somewhere unknown";
        return true;
    }
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo&, robotik::Seconds) noexcept override {}
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo&) noexcept override {}
};

// ----------------------------------------------------------------------------
TEST(RealStart, ADriverThatMeasuresNothingIsRefused)
{
    for (bool const apart : { false, true })
    {
        robotik::RobotRuntime runtime(
            repoFile("tests/data/robots/simple_revolute_robot.urdf"));
        std::unique_ptr<robotik::RobotBackend> driver =
            std::make_unique<SilentDriver>();
        if (apart)
        {
            driver = std::make_unique<robotik::ThreadedBackend>(
                runtime.robot().joints(), std::move(driver));
        }
        runtime.connect(std::move(driver));
        robotik::Result<void> const started = runtime.activate();
        ASSERT_FALSE(started);
        EXPECT_NE(started.error().find("has no valid position"),
                  std::string::npos)
            << started.error();
    }
}

// ----------------------------------------------------------------------------
TEST(RealStart, ARealRobotIsNeverThrownToAPosture)
{
    for (bool const apart : { false, true })
    {
        PushedBench bench(apart);
        robotik::RobotRuntime& runtime = bench.runtime;
        EXPECT_FALSE(runtime.isSimulated());
        robotik::require(runtime.activate());
        robotik::JointPosture posture;
        posture.set("revolute_joint", 0.3_rad);
        EXPECT_THROW(runtime.reset(), std::logic_error);
        EXPECT_THROW(runtime.hold(posture), std::logic_error);
        EXPECT_THROW(runtime.placeJoint(
                         runtime.robot().joints().requireRevolute(0), 0.3_rad),
                     std::logic_error);
        runtime.hold(); // stay here: this is always allowed
        runtime.step(0.01_s);
        EXPECT_DOUBLE_EQ(bench.arm->angle, -0.4);

        // Stopped, its posture is a data of the program.
        runtime.deactivate();
        EXPECT_NO_THROW(runtime.reset());
        EXPECT_DOUBLE_EQ(bench.arm->angle, -0.4);
    }

    robotik::RoboticCell cell;
    cell.addRobot("arm",
                  repoFile("tests/data/robots/simple_revolute_robot.urdf"))
        .connect(std::make_unique<PushedArm>());
    robotik::require(cell.activate());
    EXPECT_THROW(cell.reset(), std::logic_error);
}

// ----------------------------------------------------------------------------
//! A wheel driven in speed stops, and keeps its mode and the speed measured.
TEST(RealStart, AWheelStaysAWheelAfterALostLink)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_diff_drive_robot.urdf"));
    auto owned = std::make_unique<FakeDriver>();
    FakeDriver& driver = *owned;
    runtime.connect(std::move(owned));
    robotik::JointSet& joints = runtime.robot().joints();
    robotik::Revolute const wheel = joints.requireRevolute(0);
    robotik::require(runtime.activate());
    robotik::Axis(joints, wheel).spin(robotik::AngularVelocity(2.0));
    runtime.step(0.01_s);
    driver.link = false;
    runtime.step(0.01_s);
    driver.link = true;
    runtime.step(0.01_s);
    robotik::require(runtime.acknowledge());
    EXPECT_EQ(joints.mode(0), robotik::JointMode::Velocity);
    EXPECT_DOUBLE_EQ(joints.target(0), 0.0);
}
