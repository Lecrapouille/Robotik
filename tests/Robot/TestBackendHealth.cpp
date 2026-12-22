// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

#include <limits>
#include <memory>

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
    void read(robotik::RobotIo&) noexcept override {}

    // -----------------------------------------------------------------------------
    [[nodiscard]] Health getHealth() const noexcept override
    {
        return link ? Health{} : Health{ false, "link lost" };
    }

    bool link = true; //!< The test cuts it.
};

// ----------------------------------------------------------------------------
TEST(BackendHealth, ALostLinkFailsTheActuatorsUntilItIsBack)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    runtime.addActuator<robotik::JointGroup>("arm");
    auto owned = std::make_unique<FakeDriver>();
    FakeDriver& driver = *owned;
    runtime.connect(std::move(owned));
    runtime.activate();
    robotik::ResourceManager const& resources = runtime.robot().getResources();

    // A driver is not a simulated world.
    EXPECT_EQ(runtime.getPhysics(), nullptr);

    runtime.step(0.01_s);
    EXPECT_TRUE(runtime.getHealth().ok);
    EXPECT_TRUE(resources.isAvailable("arm"));

    driver.link = false;
    runtime.step(0.01_s);
    EXPECT_FALSE(runtime.getHealth().ok);
    EXPECT_STREQ(runtime.getHealth().why, "link lost");
    EXPECT_FALSE(resources.isAvailable("arm"));

    driver.link = true;
    runtime.step(0.01_s);
    EXPECT_TRUE(runtime.getHealth().ok);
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
    runtime.activate();

    runtime.getResources().fail("arm"); // a fault, before the loss
    driver.link = false;
    runtime.step(0.01_s);
    driver.link = true;
    runtime.step(0.01_s);
    EXPECT_FALSE(runtime.robot().getResources().isAvailable("arm"));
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
    runtime.activate();
    robotik::ResourceManager& resources = runtime.getResources();

    driver.link = false;
    runtime.step(0.01_s);
    resources.fail("arm"); // a fault of the scenario, during the loss
    EXPECT_TRUE(resources.hasFault(resources.find("arm"), robotik::FaultCause::LINK));
    driver.link = true;
    runtime.step(0.01_s);
    EXPECT_FALSE(resources.isAvailable("arm"));
    EXPECT_FALSE(resources.hasFault(resources.find("arm"), robotik::FaultCause::LINK));

    // A reset of the scenario ends its faults, not a lost link.
    driver.link = false;
    runtime.step(0.01_s);
    resources.restoreAll();
    EXPECT_FALSE(resources.isAvailable("arm"));
    driver.link = true;
    runtime.step(0.01_s);
    EXPECT_TRUE(resources.isAvailable("arm"));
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
    void read(robotik::RobotIo&) noexcept override {}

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
        stopped_mode = p_robot.getMode(0);
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] Health getHealth() const noexcept override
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
        "left_motor", runtime.robot().getJoints().getName(0));
    auto owned = std::make_unique<DriveDriver>();
    DriveDriver& driver = *owned;
    runtime.connect(std::move(owned));
    using Status = robotik::RobotRuntime::StepStatus;

    // The drives refuse: the robot stays prepared, the health says why.
    runtime.activate();
    EXPECT_EQ(runtime.getStage(), robotik::RobotRuntime::Stage::PREPARED);
    EXPECT_STREQ(runtime.getHealth().why, "drive not ready");
    EXPECT_EQ(runtime.step(0.01_s), Status::NOT_ACTIVE);
    EXPECT_EQ(driver.writes, 0);

    driver.ready = true;
    runtime.activate();
    EXPECT_EQ(runtime.getStage(), robotik::RobotRuntime::Stage::ACTIVE);
    EXPECT_TRUE(driver.powered);
    EXPECT_EQ(runtime.step(0.01_s), Status::OK);
    EXPECT_EQ(driver.writes, 1);

    // Stopped: the driver gets the safe state of the actuators, then stops.
    motor.spin(robotik::AngularVelocity(2.0));
    runtime.deactivate();
    EXPECT_FALSE(driver.powered);
    EXPECT_EQ(driver.stopped_mode, robotik::JointMode::Disabled);
}

// ----------------------------------------------------------------------------
TEST(RuntimeLifecycle, DevicesAreFixedWhileTheRobotIsPrepared)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    EXPECT_EQ(runtime.getStage(), robotik::RobotRuntime::Stage::CONFIGURED);
    runtime.addActuator<robotik::JointGroup>("arm");
    runtime.connect(std::make_unique<FakeDriver>());

    runtime.prepare();
    EXPECT_EQ(runtime.getStage(), robotik::RobotRuntime::Stage::PREPARED);
    EXPECT_THROW(runtime.addActuator<robotik::JointGroup>("hand"),
                 std::logic_error);
    EXPECT_THROW(runtime.connect(std::make_unique<FakeDriver>()),
                 std::logic_error);

    runtime.activate();
    EXPECT_EQ(runtime.getStage(), robotik::RobotRuntime::Stage::ACTIVE);
    EXPECT_THROW(runtime.cleanup(), std::logic_error)
        << "an active robot is stopped first";

    // Back to the start: devices may be added again.
    runtime.deactivate();
    EXPECT_EQ(runtime.getStage(), robotik::RobotRuntime::Stage::PREPARED);
    runtime.cleanup();
    EXPECT_EQ(runtime.getStage(), robotik::RobotRuntime::Stage::CONFIGURED);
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
    EXPECT_EQ(runtime.getStage(), robotik::RobotRuntime::Stage::CONFIGURED);
    EXPECT_DOUBLE_EQ(runtime.getTime().value(), 0.0);

    runtime.activate();
    EXPECT_EQ(runtime.step(0.01_s), Status::OK);

    // A bad period moves nothing and throws nothing.
    double const nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(runtime.step(0.0_s), Status::INVALID_PERIOD);
    EXPECT_EQ(runtime.step(robotik::Seconds(-0.01)), Status::INVALID_PERIOD);
    EXPECT_EQ(runtime.step(robotik::Seconds(nan)), Status::INVALID_PERIOD);
    EXPECT_DOUBLE_EQ(runtime.getTime().value(), 0.01);

    driver.link = false;
    EXPECT_EQ(runtime.step(0.01_s), Status::UNHEALTHY);
    driver.link = true;
    EXPECT_EQ(runtime.step(0.01_s), Status::OK);

    // Stopped: the actuators are safe, and a step does not start it again.
    runtime.deactivate();
    EXPECT_EQ(runtime.step(0.01_s), Status::NOT_ACTIVE);
    EXPECT_EQ(runtime.getStage(), robotik::RobotRuntime::Stage::PREPARED);
    EXPECT_DOUBLE_EQ(runtime.getTime().value(), 0.03);
    runtime.activate();
    EXPECT_EQ(runtime.step(0.01_s), Status::OK);
}
