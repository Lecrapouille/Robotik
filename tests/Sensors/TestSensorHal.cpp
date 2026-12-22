// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The hardware abstraction of the sensors: a sensor simulated in MuJoCo and
// the same sensor fed by a driver (a fake one here) keep the same contract.
// Their readings have a header, a latency, an age, and go invalid when the
// resource of the sensor fails.

#include "main.hpp"

#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/ForceTorqueSensor.hpp"
#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Robot/Sensors/RangeScanner.hpp"
#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"

#include <cmath>
#include <functional>
#include <string>

using namespace robotik::literals;

//! The period of the steps of these tests.
static constexpr double STEP = 0.01;
//! The latency of every sensor of these tests.
static constexpr double LATENCY = 0.02;

// -----------------------------------------------------------------------------
//! Fills an IMU reading as a driver does: the values it received.
static void fill(robotik::ImuReading& p_reading)
{
    p_reading.acceleration.z = robotik::LinearAcceleration(9.5);
    p_reading.angular_velocity.x = robotik::AngularVelocity(0.25);
}

// -----------------------------------------------------------------------------
//! Fills a scan as a driver does: one distance per beam, already sized.
static void fill(robotik::RangeScanReading& p_scan)
{
    for (robotik::Lengthf& range : p_scan.ranges)
    {
        range = robotik::Lengthf(1.5f);
    }
}

// -----------------------------------------------------------------------------
//! Fills a force reading as a driver does.
static void fill(robotik::ForceTorqueReading& p_reading)
{
    p_reading.wrench.force.z = robotik::Force(2.0);
}

// ****************************************************************************
//! A driver without hardware: it gives fixed values while it is online.
// ****************************************************************************
template <class Reading>
class FakeSource final: public robotik::SensorSource<Reading>
{
public:

    // -----------------------------------------------------------------------------
    bool capture(Reading& p_reading) noexcept override
    {
        if (!online)
        {
            return false;
        }
        fill(p_reading);
        return true;
    }

    //! False: the driver has nothing new (a cable pulled).
    bool online = true;
};

// -----------------------------------------------------------------------------
//! The contract of every sensor reading, simulated or from a driver.
//! @param p_step Advances the robot by one period.
//! @param p_runtime Runtime that carries the sensor (resources).
//! @param p_sensor Sensor at 100 Hz with a latency of LATENCY.
//! @param p_frame Frame name expected in the reading.
template <class Sensor>
static void expectContract(std::function<void()> const& p_step,
                           robotik::RobotRuntime& p_runtime,
                           Sensor const& p_sensor,
                           std::string const& p_frame)
{
    double now = 0.0;
    auto step = [&]()
    {
        p_step();
        now += STEP;
    };
    // Captured at the first step, delivered after the latency.
    step();
    step();
    EXPECT_FALSE(p_sensor.getReading().valid) << "delivered before its latency";
    step();
    ASSERT_TRUE(p_sensor.getReading().valid);
    EXPECT_EQ(p_sensor.getReading().frame, p_frame);
    EXPECT_EQ(p_sensor.getReading().sequence, 1U);
    EXPECT_NEAR(p_sensor.getReading().stamp.value(), STEP, 1e-9);

    // One new reading per step, each as old as the latency.
    for (int i = 0; i < 10; ++i)
    {
        std::uint64_t const before = p_sensor.getReading().sequence;
        step();
        robotik::Seconds const clock(now);
        ASSERT_TRUE(p_sensor.getReading().valid);
        EXPECT_EQ(p_sensor.getReading().sequence, before + 1U);
        EXPECT_NEAR(robotik::getAge(p_sensor.getReading(), clock).value(),
                    LATENCY,
                    1e-9);
        EXPECT_TRUE(robotik::isFresh(
            p_sensor.getReading(), clock, robotik::Seconds(LATENCY + 1e-6)));
        EXPECT_FALSE(robotik::isFresh(
            p_sensor.getReading(), clock, robotik::Seconds(LATENCY / 2.0)));
    }
    EXPECT_EQ(p_sensor.countDropped(), 0U);

    // A failed resource makes the reading invalid, a restored one valid.
    p_runtime.getResources().fail(p_sensor.getName());
    step();
    EXPECT_FALSE(p_sensor.getReading().valid);
    p_runtime.getResources().restore(p_sensor.getName());
    for (int i = 0; i < 4; ++i)
    {
        step();
    }
    EXPECT_TRUE(p_sensor.getReading().valid);
}

// -----------------------------------------------------------------------------
//! The 6-axis arm in MuJoCo.
static robotik::StandaloneRobot simulatedArm()
{
    return robotik::require(robotik::StandaloneRobot::open(
        "robotik.robots.generic.arm6.robot_6axis"));
}

// -----------------------------------------------------------------------------
//! A robot without physics: its sensors read only their drivers.
static std::string bareRobot()
{
    return repoFile("tests/data/robots/simple_revolute_robot.urdf");
}

// -----------------------------------------------------------------------------
static robotik::ImuDesc imuDesc(std::string p_parent)
{
    robotik::ImuDesc desc;
    desc.parent = std::move(p_parent);
    desc.frequency = robotik::Frequency(100.0);
    desc.latency = robotik::Seconds(LATENCY);
    desc.gyroscope = robotik::gaussianNoise(robotik::AngularVelocity(0.1));
    return desc;
}

// -----------------------------------------------------------------------------
static robotik::RangeScannerDesc rangeDesc(std::string p_parent)
{
    robotik::RangeScannerDesc desc;
    desc.parent = std::move(p_parent);
    desc.beams = 16;
    desc.frequency = robotik::Frequency(100.0);
    desc.latency = robotik::Seconds(LATENCY);
    return desc;
}

// -----------------------------------------------------------------------------
static robotik::ForceTorqueDesc forceDesc(std::string p_link)
{
    robotik::ForceTorqueDesc desc;
    desc.link = std::move(p_link);
    desc.frequency = robotik::Frequency(100.0);
    desc.latency = robotik::Seconds(LATENCY);
    return desc;
}

// -----------------------------------------------------------------------------
TEST(SensorHal, ASimulatedImuKeepsTheContract)
{
    robotik::StandaloneRobot arm = simulatedArm();
    robotik::Imu& imu =
        arm.runtime().addSensor<robotik::Imu>("imu", imuDesc("link6"));
    expectContract(
        [&]() { arm.step(robotik::Seconds(STEP)); }, arm.runtime(), imu, "imu");
}

// -----------------------------------------------------------------------------
TEST(SensorHal, AnImuFedByADriverKeepsTheContractAndItsValues)
{
    robotik::RobotRuntime runtime(bareRobot());
    robotik::Imu& imu =
        runtime.addSensor<robotik::Imu>("imu", imuDesc("arm_link"));
    FakeSource<robotik::ImuReading> driver;
    imu.setSource(&driver);
    runtime.activate();
    expectContract(
        [&]() { runtime.step(robotik::Seconds(STEP)); }, runtime, imu, "imu");
    // The values of the driver, without the noise of the simulation.
    EXPECT_DOUBLE_EQ(imu.getReading().acceleration.z.value(), 9.5);
    EXPECT_DOUBLE_EQ(imu.getReading().angular_velocity.x.value(), 0.25);

    // A driver with nothing new: no sample, the reading gets older.
    driver.online = false;
    std::uint64_t const last = imu.countSamples();
    for (int i = 0; i < 5; ++i)
    {
        runtime.step(robotik::Seconds(STEP));
    }
    EXPECT_EQ(imu.countSamples(), last);
    EXPECT_FALSE(robotik::isFresh(
        imu.getReading(), runtime.getTime(), robotik::Seconds(LATENCY + 1e-6)));
}

// -----------------------------------------------------------------------------
TEST(SensorHal, ASimulatedRangeScannerKeepsTheContract)
{
    robotik::StandaloneRobot arm = simulatedArm();
    robotik::RangeScanner& range =
        arm.runtime().addSensor<robotik::RangeScanner>("range",
                                                       rangeDesc("link6"));
    expectContract([&]() { arm.step(robotik::Seconds(STEP)); },
                   arm.runtime(),
                   range,
                   "range");
    EXPECT_EQ(range.getReading().ranges.size(), 16U);
}

// -----------------------------------------------------------------------------
TEST(SensorHal, ARangeScannerFedByADriverKeepsTheContractAndItsBeams)
{
    robotik::RobotRuntime runtime(bareRobot());
    robotik::RangeScanner& range = runtime.addSensor<robotik::RangeScanner>(
        "range", rangeDesc("arm_link"));
    FakeSource<robotik::RangeScanReading> driver;
    range.setSource(&driver);
    runtime.activate();
    expectContract([&]() { runtime.step(robotik::Seconds(STEP)); },
                   runtime,
                   range,
                   "range");
    // The driver found one distance per beam: the scan was sized before.
    ASSERT_EQ(range.getReading().ranges.size(), 16U);
    EXPECT_FLOAT_EQ(range.getReading().ranges[7].value(), 1.5f);
    EXPECT_DOUBLE_EQ(range.getReading().max_range.value(),
                     range.getConfig().max_range.value());
}

// -----------------------------------------------------------------------------
TEST(SensorHal, ASimulatedForceSensorKeepsTheContract)
{
    robotik::StandaloneRobot arm = simulatedArm();
    robotik::ForceTorqueSensor& force =
        arm.runtime().addSensor<robotik::ForceTorqueSensor>("wrist",
                                                            forceDesc("link6"));
    expectContract([&]() { arm.step(robotik::Seconds(STEP)); },
                   arm.runtime(),
                   force,
                   "link6");
}

// -----------------------------------------------------------------------------
TEST(SensorHal, AForceSensorNeedsAPhysicsOrADriver)
{
    robotik::RobotRuntime runtime(bareRobot());
    robotik::ForceTorqueSensor& force =
        runtime.addSensor<robotik::ForceTorqueSensor>("wrist",
                                                      forceDesc("arm_link"));
    // No physics and no driver: nothing to measure.
    runtime.activate();
    runtime.step(robotik::Seconds(STEP));
    EXPECT_EQ(force.countSamples(), 0U);

    // Same sensor with its driver: the same contract as in MuJoCo.
    robotik::RobotRuntime wired(bareRobot());
    robotik::ForceTorqueSensor& wired_force =
        wired.addSensor<robotik::ForceTorqueSensor>("wrist",
                                                    forceDesc("arm_link"));
    FakeSource<robotik::ForceTorqueReading> driver;
    wired_force.setSource(&driver);
    wired.activate();
    expectContract([&]() { wired.step(robotik::Seconds(STEP)); },
                   wired,
                   wired_force,
                   "arm_link");
    EXPECT_DOUBLE_EQ(wired_force.getReading().wrench.force.z.value(), 2.0);
}

// -----------------------------------------------------------------------------
TEST(LatencyBuffer, AReservedBufferDropsItsOldestSampleWhenFull)
{
    robotik::LatencyBuffer<robotik::ImuReading> buffer;
    buffer.setLatency(robotik::Seconds(1.0));
    buffer.reserve(2, robotik::ImuReading{});
    for (int i = 0; i < 3; ++i)
    {
        robotik::ImuReading& slot = buffer.acquire(robotik::Seconds(i * 0.1));
        slot.stamp = robotik::Seconds(i * 0.1);
        slot.sequence = static_cast<std::uint64_t>(i + 1);
        slot.valid = true;
    }
    EXPECT_EQ(buffer.countDropped(), 1U);
    EXPECT_TRUE(buffer.advance(robotik::Seconds(1.15)));
    EXPECT_EQ(buffer.getCurrent().sequence, 2U) << "the first one was dropped";
    EXPECT_TRUE(buffer.advance(robotik::Seconds(1.25)));
    EXPECT_EQ(buffer.getCurrent().sequence, 3U);

    buffer.clear();
    EXPECT_FALSE(buffer.getCurrent().valid);
    EXPECT_EQ(buffer.countDropped(), 0U);
}
