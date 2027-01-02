// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/Calibration.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/RobotSetup.hpp"
#include "RobotIK/Robot/ThreadedBackend.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace robotik::literals;

static constexpr char const* FILE_OF_A42 = R"(# Measured in the workshop.
model simple_revolute_robot
serial A0042

offset revolute_joint 0.25 rad
)";

// ****************************************************************************
//! A machine whose encoder reads 0.25 rad less than the truth.
// ****************************************************************************
class WrongEncoder final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    [[nodiscard]] Identity identity() const override
    {
        return machine;
    }
    // -----------------------------------------------------------------------------
    bool activate(robotik::RobotIo&) noexcept override
    {
        powered = true;
        return true;
    }
    // -----------------------------------------------------------------------------
    void deactivate(robotik::RobotIo&) noexcept override
    {
        powered = false;
    }
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo& p_io, robotik::Seconds) noexcept override
    {
        if (p_io.mode(0U) == robotik::JointMode::Position)
        {
            truth = p_io.target(0U) + 0.25;
            ++writes;
        }
    }
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& p_io) noexcept override
    {
        p_io.measureJoint(0U, truth - 0.25, 0.0);
    }

    Identity machine{ "", "A0042" };
    std::atomic<double> truth = -0.4; //!< Where the joint really is.
    std::atomic<int> writes = 0;
    bool powered = false;
};

// ****************************************************************************
//! A robot with its machine and the calibration of A0042.
// ****************************************************************************
struct CalibratedBench
{
    // -----------------------------------------------------------------------------
    //! @param p_apart True to drive it from its own thread.
    explicit CalibratedBench(bool p_apart = false)
    {
        auto owned = std::make_unique<WrongEncoder>();
        machine = owned.get();
        if (p_apart)
        {
            runtime.connect(std::make_unique<robotik::ThreadedBackend>(
                runtime.robot().joints(), std::move(owned)));
        }
        else
        {
            runtime.connect(std::move(owned));
        }
        runtime.hold();
        robotik::require(runtime.setCalibration(calibration));
    }

    robotik::Calibration calibration =
        robotik::require(robotik::parseCalibration(FILE_OF_A42));
    robotik::RobotRuntime runtime{ repoFile(
        "tests/data/robots/simple_revolute_robot.urdf") };
    WrongEncoder* machine = nullptr;
};

// ----------------------------------------------------------------------------
TEST(Calibration, ItsTextIsReadBackWithoutAChange)
{
    robotik::Calibration calibration;
    calibration.model = "my arm";
    calibration.serial = "A 7";
    calibration.offsets.set("b", robotik::Radians(1.0 / 3.0))
        .set("a", -0.1_rad);
    calibration.offsets.set("rail", 0.002_m);
    std::string const text = robotik::toText(calibration);
    robotik::Calibration const read =
        robotik::require(robotik::parseCalibration(text));
    EXPECT_EQ(read.model, "my arm");
    EXPECT_EQ(read.serial, "A 7");
    EXPECT_EQ(read.offsets.angles.at("b").value(), 1.0 / 3.0);
    EXPECT_EQ(read.offsets.lengths.at("rail").value(), 0.002);
    EXPECT_EQ(robotik::toText(read), text);
}

// ----------------------------------------------------------------------------
TEST(Calibration, AWrongLineIsNamed)
{
    auto const why = [](std::string const& p_text)
    {
        robotik::Result<robotik::Calibration> const read =
            robotik::parseCalibration(p_text);
        return read ? std::string("accepted") : read.error();
    };
    EXPECT_NE(why("serial 1\n").find("'model <name>' is missing"),
              std::string::npos);
    EXPECT_NE(
        why("model a\noffset j 1 deg\n").find("line 2: unknown unit 'deg'"),
        std::string::npos);
    EXPECT_NE(why("model a\noffset j rad\n").find("line 2: expected"),
              std::string::npos);
    EXPECT_NE(why("model a\noffset j nan rad\n").find("line 2: expected"),
              std::string::npos);
    EXPECT_NE(why("model a\noffset j 1 rad\noffset j 2 rad\n")
                  .find("line 3: joint 'j' is written two times"),
              std::string::npos);
    EXPECT_NE(why("model a\nofset j 1 rad\n").find("unknown word 'ofset'"),
              std::string::npos);
    EXPECT_FALSE(robotik::loadCalibration("no/such/file"));
}

// ----------------------------------------------------------------------------
//! The robot has the true position, and the driver what its encoder reads.
TEST(Calibration, TheRobotHasThePositionsOfItsModel)
{
    for (bool const apart : { false, true })
    {
        SCOPED_TRACE(apart ? "in its own thread" : "in the cycle");
        CalibratedBench bench(apart);
        robotik::JointSet& joints = bench.runtime.robot().joints();
        robotik::require(bench.runtime.activate());
        EXPECT_NEAR(joints.position(0), -0.4, 1e-12);

        // The start does not move it, and a target is a place of the model.
        bench.runtime.step(0.01_s);
        EXPECT_NEAR(bench.machine->truth, -0.4, 1e-12);
        joints.moveTo(0, 0.5);
        for (int i = 0; i < 5000 && bench.machine->truth < 0.4; ++i)
        {
            bench.runtime.step(0.01_s);
            std::this_thread::sleep_for(
                std::chrono::milliseconds(apart ? 1 : 0));
        }
        EXPECT_NEAR(bench.machine->truth, 0.5, 1e-12);
        bench.runtime.deactivate();
    }
}

// ----------------------------------------------------------------------------
TEST(Calibration, AnotherMachineIsRefusedBeforeItHasPower)
{
    CalibratedBench bench;
    bench.machine->machine.serial = "B0007";
    robotik::Result<void> refused = bench.runtime.activate();
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("'A0042', this one is 'B0007'"),
              std::string::npos)
        << refused.error();
    EXPECT_FALSE(bench.machine->powered);
    EXPECT_FALSE(bench.runtime.health().ok);

    bench.machine->machine.serial = "";
    refused = bench.runtime.activate();
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("does not give its number"),
              std::string::npos);

    // Another model: refused without a calibration too.
    bench.machine->machine = { "big_arm", "A0042" };
    refused = bench.runtime.activate();
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("is a 'big_arm'"), std::string::npos);

    bench.machine->machine = { "simple_revolute_robot", "A0042" };
    robotik::require(bench.runtime.activate());
    EXPECT_TRUE(bench.machine->powered);
}

// ----------------------------------------------------------------------------
TEST(Hardware, ARealMachineMustHaveWhatTheProfileAsks)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    auto owned = std::make_unique<WrongEncoder>();
    WrongEncoder& machine = *owned;
    robotik::RobotSetup setup;
    setup.hardware.motors.push_back({ "revolute_joint", 7, 100.0, true });
    setup.hardware.revision = "B";
    setup.hardware.needs_serial = true;
    setup.hardware.needs_calibration = true;
    robotik::require(robotik::configure(runtime, setup));
    EXPECT_EQ(runtime.hardware().motors.front().id, 7);
    runtime.connect(std::move(owned));

    auto const why = [&runtime]
    {
        robotik::Result<void> const started = runtime.activate();
        return started ? std::string("started") : started.error();
    };
    EXPECT_THAT(why(), HasSubstr("asks for the calibration"));
    robotik::Calibration calibration =
        robotik::require(robotik::parseCalibration(FILE_OF_A42));
    calibration.serial.clear();
    robotik::require(runtime.setCalibration(calibration));
    machine.machine = { "", "", "B" };
    EXPECT_THAT(why(), HasSubstr("asks for a serial number"));
    machine.machine = { "", "A0042", "B" };
    EXPECT_THAT(why(), HasSubstr("its calibration has no serial number"));
    calibration.serial = "A0042";
    robotik::require(runtime.setCalibration(calibration));
    machine.machine = { "", "A0042", "" };
    EXPECT_THAT(why(), HasSubstr("does not give its own"));
    machine.machine = { "", "A0042", "A" };
    EXPECT_THAT(why(), HasSubstr("revision 'B', the machine is 'A'"));
    EXPECT_FALSE(machine.powered);
    machine.machine.revision = "B";
    EXPECT_EQ(why(), "started");
}

// ----------------------------------------------------------------------------
TEST(Hardware, TheMotorsThatAnswerAreThoseOfTheProfile)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    auto owned = std::make_unique<WrongEncoder>();
    WrongEncoder& machine = *owned;
    robotik::RobotSetup setup;
    setup.hardware.motors.push_back({ "revolute_joint", 7, 100.0, false });
    setup.hardware.needs_motors = true;
    robotik::require(robotik::configure(runtime, setup));
    runtime.connect(std::move(owned));
    auto const why = [&runtime]
    {
        robotik::Result<void> const started = runtime.activate();
        return started ? std::string("started") : started.error();
    };
    EXPECT_THAT(why(), HasSubstr("the driver does not say it"));
    machine.machine.motors = { { 3, 100.0 } };
    EXPECT_THAT(why(),
                HasSubstr("the motor 7 (revolute_joint) does not answer"));
    machine.machine.motors = { { 3, 100.0 }, { 7, 50.0 } };
    EXPECT_THAT(why(), HasSubstr("has a gearbox of 50"));
    EXPECT_FALSE(machine.powered);
    machine.machine.motors[1].ratio = 0.0; // it answers, and does not know
    EXPECT_EQ(why(), "started");
}

// ----------------------------------------------------------------------------
TEST(Hardware, AProfileThatDoesNotFitIsRefused)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_diff_drive_robot.urdf"));
    std::string const left = runtime.robot().joints().name(0);
    std::string const right = runtime.robot().joints().name(1);
    using Motor = robotik::HardwareProfile::Motor;
    auto const why = [&runtime](std::vector<Motor> p_motors)
    {
        robotik::RobotSetup setup;
        setup.hardware.motors = std::move(p_motors);
        robotik::Result<void> const fits = robotik::checkSetup(runtime, setup);
        return fits ? std::string() : fits.error();
    };
    EXPECT_EQ(why({ { left, 1 }, { right, 2 } }), "");
    EXPECT_THAT(why({ { left, 1 }, { right, 1 } }), HasSubstr("another motor"));
    EXPECT_THAT(why({ { left, 1 }, { left, 2 } }),
                HasSubstr("has a motor already"));
    EXPECT_THAT(why({ { "elbow", 1 } }), HasSubstr("unknown joint"));
    EXPECT_THAT(why({ { left, 1, 0.0 } }), HasSubstr("must be positive"));
}

// ----------------------------------------------------------------------------
TEST(Hardware, AGearIsBetweenTheMotorAndItsJoint)
{
    robotik::HardwareProfile::Motor const motor{ "j", 1, 100.0, true };
    EXPECT_DOUBLE_EQ(robotik::toMotor(motor, 0.5_rad).value(), -50.0);
    EXPECT_DOUBLE_EQ(robotik::toJoint(motor, robotik::Radians(-50.0)).value(),
                     0.5);
}

// ----------------------------------------------------------------------------
TEST(Calibration, AJointOutsideItsLimitsStopsTheStart)
{
    CalibratedBench bench;
    bench.machine->truth = 3.5; // the limit is 3.14 rad
    robotik::Result<void> const refused = bench.runtime.activate();
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("'revolute_joint' is outside its limits"),
              std::string::npos)
        << refused.error();
    EXPECT_FALSE(bench.machine->powered);
    EXPECT_EQ(bench.machine->writes, 0);

    // Without a calibration too: the robot is not where its model can be.
    robotik::RobotRuntime bare(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    auto owned = std::make_unique<WrongEncoder>();
    owned->truth = 12.0;
    bare.connect(std::move(owned));
    EXPECT_FALSE(bare.activate());
    EXPECT_DOUBLE_EQ(bare.robot().joints().position(0), 11.75)
        << "what was read can be used to calibrate";

    // A little further than the limit is not an error.
    bench.machine->truth = 3.16;
    robotik::require(bench.runtime.activate());
}

// ----------------------------------------------------------------------------
TEST(Calibration, WhatDoesNotFitTheRobotIsRefused)
{
    CalibratedBench bench;
    robotik::Calibration other = bench.calibration;
    other.model = "big_arm";
    EXPECT_FALSE(bench.runtime.setCalibration(other));
    other = bench.calibration;
    other.offsets.set("elbow", 0.1_rad);
    EXPECT_FALSE(bench.runtime.setCalibration(other)) << "no such joint";
    other = {};
    other.model = bench.calibration.model;
    other.offsets.set("revolute_joint", 0.1_m);
    EXPECT_FALSE(bench.runtime.setCalibration(other)) << "it turns";

    // A file cut in the middle.
    other.offsets = {};
    robotik::Result<void> const cut = bench.runtime.setCalibration(other);
    ASSERT_FALSE(cut);
    EXPECT_NE(cut.error().find("'revolute_joint' has no offset"),
              std::string::npos)
        << cut.error();

    // The refused ones changed nothing.
    robotik::require(bench.runtime.activate());
    EXPECT_NEAR(bench.runtime.robot().joints().position(0), -0.4, 1e-12);
    EXPECT_FALSE(bench.runtime.setCalibration(bench.calibration)) << "active";
}

// ----------------------------------------------------------------------------
TEST(Calibration, ASimulatorHasNone)
{
    auto arm = robotik::require(robotik::RobotScene::open(
        repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf")
            .string()));
    robotik::RobotRuntime& runtime = arm->runtime();
    runtime.deactivate();
    robotik::Calibration calibration;
    calibration.model = runtime.robot().model().name;
    robotik::JointSet const& joints = runtime.robot().joints();
    for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
    {
        calibration.offsets.set(joints.name(id), 0.0_rad);
    }
    robotik::require(runtime.setCalibration(calibration));
    robotik::Result<void> const refused = runtime.activate();
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("a simulator has no encoder"),
              std::string::npos);
}
