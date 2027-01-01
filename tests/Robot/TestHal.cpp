// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Hal/Clock.hpp"
#include "RobotIK/Hal/Pacer.hpp"
#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <array>
#include <cmath>
#include <string>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! Counts the calls of RobotIo::control.
static void countControl(void* p_calls, robotik::Seconds /*p_dt*/)
{
    ++*static_cast<int*>(p_calls);
}

// ----------------------------------------------------------------------------
TEST(RobotIo, IsAViewOnPlainArrays)
{
    std::array<std::string, 2> const names{ "wheel", "lift" };
    std::array<robotik::JointType, 2> const types{
        robotik::JointType::Continuous, robotik::JointType::Prismatic };
    std::array<robotik::JointMode, 2> const modes{
        robotik::JointMode::Velocity, robotik::JointMode::Position };
    std::array<double, 2> const targets{ 2.0, 0.1 };
    std::array<double, 2> const efforts{ 0.0, 0.0 };
    std::array<double, 2> positions{ 0.0, 0.0 };
    std::array<double, 2> velocities{ 0.0, 0.0 };
    robotik::BaseState base;
    int calls = 0;
    robotik::RobotIo io({ names, types, modes, targets, efforts, positions,
                          velocities, {}, {} },
                        base,
                        &countControl,
                        &calls);

    ASSERT_EQ(io.countJoints(), 2U);
    robotik::Revolute const wheel = io.requireRevolute("wheel");
    robotik::Prismatic const lift = io.requirePrismatic("lift");
    EXPECT_THROW((void)io.requireRevolute("lift"), std::invalid_argument);
    EXPECT_EQ(io.findJoint("none"), robotik::NO_JOINT);
    EXPECT_EQ(io.mode(wheel.id()), robotik::JointMode::Velocity);

    io.control(0.01_s);
    EXPECT_EQ(calls, 1);
    io.measureJoint(wheel, robotik::Radians(0.02), robotik::AngularVelocity(2.0));
    io.measureJoint(lift, robotik::Length(0.1), robotik::LinearVelocity(0.0));
    EXPECT_DOUBLE_EQ(positions[0], 0.02); // written in the arrays of the robot
    EXPECT_DOUBLE_EQ(velocities[0], 2.0);
    EXPECT_DOUBLE_EQ(io.position(lift.id()), 0.1);
    io.measureJoint(lift.id(), 0.2, 0.5); // a loop over joints of any kind
    EXPECT_DOUBLE_EQ(positions[1], 0.2);
    EXPECT_DOUBLE_EQ(velocities[1], 0.5);
    EXPECT_THROW(io.measureJoint(robotik::Revolute{},
                                 robotik::Radians(0.0),
                                 robotik::AngularVelocity(0.0)),
                 std::logic_error);

    EXPECT_FALSE(io.takeBaseMeasured());
    io.measureBase({ robotik::Pose{ robotik::Vector3(1.0, 0.0, 0.0),
                                    robotik::Quaternion{} },
                     {} });
    EXPECT_DOUBLE_EQ(base.pose.position.x, 1.0);
    EXPECT_TRUE(io.takeBaseMeasured());
    EXPECT_FALSE(io.takeBaseMeasured()); // taken once
}

// ----------------------------------------------------------------------------
TEST(Clock, SimulatedTimeMovesOnlyByItsSteps)
{
    robotik::SimulatedClock clock;
    EXPECT_DOUBLE_EQ(clock.now().value(), 0.0);
    clock.advance(0.01_s);
    clock.advance(0.01_s);
    EXPECT_NEAR(clock.now().value(), 0.02, 1e-12);
    clock.set(1.5_s);
    EXPECT_DOUBLE_EQ(clock.now().value(), 1.5);
    clock.reset();
    EXPECT_DOUBLE_EQ(clock.now().value(), 0.0);
}

// ----------------------------------------------------------------------------
TEST(Pacer, GivesTheSimulatedTimeAHostMayRun)
{
    robotik::Seconds const frame = 0.02_s;
    robotik::Pacer const twice{ robotik::Pacer::Mode::RealTime, 2.0 };
    EXPECT_DOUBLE_EQ(robotik::allowedTime(twice, frame).value(), 0.04);
    robotik::Pacer const bus{ robotik::Pacer::Mode::Hardware, 5.0 };
    EXPECT_DOUBLE_EQ(robotik::allowedTime(bus, frame).value(), 0.02);
    robotik::Pacer const ci{};
    EXPECT_TRUE(std::isinf(robotik::allowedTime(ci, frame).value()));
    EXPECT_DOUBLE_EQ(robotik::allowedTime(twice, robotik::Seconds(-1.0)).value(),
                     0.0);
}

//! A clock the test moves by hand, as the wall clock of a real robot.
class HandClock final: public robotik::Clock
{
public:

    // -----------------------------------------------------------------------------
    [[nodiscard]] robotik::Seconds now() const noexcept override
    {
        return m_now;
    }
    // -----------------------------------------------------------------------------
    [[nodiscard]] robotik::Seconds timeOfDay() const noexcept override
    {
        return robotik::Seconds(36000.0) + m_now;
    }
    // -----------------------------------------------------------------------------
    void reset() override
    {
        m_now = robotik::Seconds{};
    }
    robotik::Seconds m_now{};
};

// ----------------------------------------------------------------------------
TEST(Clock, GivesTheHourOfTheDay)
{
    EXPECT_DOUBLE_EQ(robotik::parseTimeOfDay("09:40").take().value(), 34800.0);
    EXPECT_DOUBLE_EQ(robotik::parseTimeOfDay("23:59:30").take().value(),
                     86370.0);
    for (char const* const wrong :
         { "9:40", "24:00", "09:60", "09:40:", "ten" })
    {
        EXPECT_FALSE(robotik::parseTimeOfDay(wrong)) << wrong;
    }
    EXPECT_EQ(robotik::formatTimeOfDay(robotik::Seconds(34800.0)), "09:40");
    EXPECT_EQ(robotik::formatTimeOfDay(robotik::Seconds(34830.0)), "09:40:30");
    robotik::SimulatedClock clock;
    clock.setStartOfDay(robotik::Seconds(86340.0)); // 23:59
    clock.advance(robotik::Seconds(90.0));
    EXPECT_EQ(robotik::formatTimeOfDay(clock.timeOfDay()), "00:00:30")
        << "midnight starts the day again";
    clock.reset();
    EXPECT_EQ(robotik::formatTimeOfDay(clock.timeOfDay()), "23:59");
    robotik::SteadyClock wall;
    EXPECT_GE(wall.timeOfDay().value(), 0.0);
    EXPECT_LT(wall.timeOfDay().value(), robotik::Clock::DAY_S);
}

// ----------------------------------------------------------------------------
TEST(Clock, TheCellReadsOneClockForTheMission)
{
    robotik::EntityDesc arm;
    arm.id = "arm";
    arm.type = robotik::EntityDesc::Type::Robot;
    arm.model = repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf");
    robotik::CellDesc desc;
    desc.entities = { arm };
    auto opened =
        robotik::require(robotik::Simulation::openWorld(std::move(desc)));
    robotik::Simulation& simulation = *opened;

    // By default: the time of the physics.
    simulation.step(0.01_s);
    simulation.step(0.01_s);
    EXPECT_NEAR(simulation.cell().time().value(), 0.02, 1e-9);
    EXPECT_NEAR(simulation.cell().time().value(),
                simulation.cell().runtime().time().value(),
                1e-12);

    // Another clock: the simulation and the skills read it, not the robot.
    HandClock wall;
    simulation.cell().useClock(wall);
    simulation.reset();
    EXPECT_DOUBLE_EQ(simulation.cell().time().value(), 0.0);
    wall.m_now = 5.0_s;
    simulation.step(0.01_s);
    EXPECT_DOUBLE_EQ(simulation.cell().time().value(), 5.0);
    EXPECT_DOUBLE_EQ(simulation.mission().requireContext().time.value(), 5.0);
    EXPECT_DOUBLE_EQ(simulation.cell().time().value(), 5.0);
}
