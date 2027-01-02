// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 07-FollowTrajectory.cpp
//! Play the same trajectory with two settings and record both in CSV files.
//!
//! In lesson 2 you gave one target after the other. A trajectory is a list of
//! postures (waypoints). The player calculates smooth moves between them, then
//! gives the motors a reference at each step.
//!
//! Two groups of settings change the movement:
//! @li The limits (speed, acceleration, jerk) change the plan. The jerk is the
//!     change of the acceleration: a low jerk gives a soft start.
//! @li The gains (kp, kd) change how the motor follows the plan. kp is a spring
//!     that pulls to the reference, kd is a damper that stops the vibrations.
//!
//! Give a folder as argument to choose where the CSV files go.
// ****************************************************************************

#include "generated/robots/Arm6.hpp"

#include "RobotIK/Robot/Motion/MotionMonitor.hpp"
#include "RobotIK/Robot/TrajectoryPlayer.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Lesson.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace robotik::literals;

// ****************************************************************************
//! What we change between the two runs.
// ****************************************************************************
struct Settings
{
    std::string name;                          //!< Name of the CSV file.
    robotik::AngularAcceleration acceleration; //!< Largest acceleration.
    robotik::AngularJerk jerk;                 //!< Largest jerk.
    robotik::JointGains gains;                 //!< Tuning of the motor loop.
};

// ****************************************************************************
//! What we measure during a run.
// ****************************************************************************
struct Measures
{
    robotik::Seconds duration{};    //!< Time until the arm is at the end.
    double peak_angle = 0.0;        //!< Highest angle (rad).
    double peak_acceleration = 0.0; //!< Largest acceleration (rad/s²).
    double worst_error = 0.0;       //!< Largest |reference - angle| (rad).
};

// -----------------------------------------------------------------------------
//! Plays the trajectory once, on a new robot, and writes one line per step.
static Measures play(Settings const& p_settings,
                     std::filesystem::path const& p_csv)
{
    auto const [scene, arm] =
        robotik::require(robotik::simulate<robots::arm6::View>());
    robotik::Axis<robotik::Radians> const shoulder = arm.shoulder();
    robotik::Robot& robot = arm.robot();

    // Step 1: the limits. The URDF file gives the largest speed of a joint, but
    // not its acceleration nor its jerk. Take them from the data sheet of the
    // motor. Without them, RobotIK uses cautious values made from the speed.
    robot.joints().setRateLimits(
        shoulder.handle(), p_settings.acceleration, p_settings.jerk);

    // Step 2: the gains. Change them before the first step.
    robot.joints().gains(shoulder.handle()) = p_settings.gains;

    // Step 3: the trajectory. A waypoint has a label for messages and a posture.
    // The arm goes from one to the next as fast as the limits allow. To make a
    // move last longer, add a duration: { "raise", high.named(), 2.0_s }.
    // `named` gives the joints their names: a trajectory can also come from a
    // file, or from a robot that the build does not know.
    robots::arm6::Posture high = arm.posture();
    high.joint2 = 0.3_rad;
    robots::arm6::Posture low = high;
    low.joint2 = 0.1_rad;
    robotik::JointTrajectory const path{ { { "raise", high.named() },
                                           { "lower", low.named() } } };

    // Plan all the moves now, before the loop: the calculation is long compared
    // with a step. A posture that the robot cannot take is refused here.
    robotik::TrajectoryPlayer player;
    robotik::require(player.play(robot, path));

    // Step 4: open the file. The names of the columns contain the units.
    std::ofstream csv(p_csv);
    if (!csv)
    {
        throw std::runtime_error("Cannot write " + p_csv.string());
    }
    csv << "time_s,reference_rad,angle_rad,speed_rad_s,acceleration_rad_s2,"
           "jerk_rad_s3,torque_nm\n";

    // An encoder gives the angle and the speed. The monitor derives the
    // acceleration and the jerk from this speed. Each robot has one and updates
    // it at each step. A scenario reads it too, to refuse a move that shakes.
    robotik::MotionMonitor const& monitor = scene->runtime().motionMonitor();
    robotik::JointId const id = shoulder.handle().id();

    // Step 5: the control loop, 10 ms per turn, 10 s at most. First the player
    // writes a reference, as base.follow() does in lesson 3. The robot
    // then advances one step.
    Measures measures;
    for (int tick = 0; tick < 1000; ++tick)
    {
        player.update(robot, 0.01_s);
        if (scene->step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
        {
            throw std::runtime_error("The robot stopped before the end");
        }

        // Step 6: record what was asked and what was measured.
        robotik::Seconds const now = scene->runtime().time();
        double const reference = robot.joints().target(id);
        double const angle = shoulder.position().value();
        double const acceleration = monitor.acceleration(id);
        csv << now.value() << ',' << reference << ',' << angle << ','
            << shoulder.velocity().value() << ',' << acceleration << ','
            << monitor.jerk(id) << ',' << shoulder.effort().value() << '\n';

        measures.peak_angle = std::max(measures.peak_angle, angle);
        measures.peak_acceleration =
            std::max(measures.peak_acceleration, std::abs(acceleration));
        measures.worst_error =
            std::max(measures.worst_error, std::abs(reference - angle));

        // The player stops after its last reference. The motor is a little late:
        // wait until the measured angle is also at the target.
        if (!player.isPlaying() && shoulder.hasReached(0.02_rad))
        {
            measures.duration = now;
            return measures;
        }
    }
    throw std::runtime_error("The trajectory did not settle in 10 s");
}

// -----------------------------------------------------------------------------
//! Prints the results of a run on one line.
static void print(Settings const& p_settings, Measures const& p_measures)
{
    std::cout << p_settings.name << ": " << p_measures.duration.value()
              << " s, peak angle " << p_measures.peak_angle
              << " rad, peak acceleration " << p_measures.peak_acceleration
              << " rad/s^2, worst error " << p_measures.worst_error << " rad\n";
}

// -----------------------------------------------------------------------------
static int example(int p_argc, char* p_argv[])
{
    std::filesystem::path const folder =
        p_argc == 2 ? std::filesystem::path(p_argv[1])
                    : std::filesystem::temp_directory_path();

    // The soft settings are good for a full glass, the quick ones for a
    // short cycle time. A quick movement needs a stiffer motor loop.
    Settings const soft{ "soft",
                         robotik::AngularAcceleration(1.0),
                         robotik::AngularJerk(5.0),
                         { .kp = 150.0, .kd = 15.0 } };
    Settings const quick{ "quick",
                          robotik::AngularAcceleration(6.0),
                          robotik::AngularJerk(60.0),
                          { .kp = 300.0, .kd = 30.0 } };

    std::filesystem::path const soft_csv = folder / "trajectory_soft.csv";
    std::filesystem::path const quick_csv = folder / "trajectory_quick.csv";
    Measures const slow = play(soft, soft_csv);
    Measures const fast = play(quick, quick_csv);
    print(soft, slow);
    print(quick, fast);
    std::cout << "Records: " << soft_csv.string() << " and "
              << quick_csv.string() << '\n';

    // Both runs visit "raise" (0.3 rad). Higher limits give a shorter
    // movement and a larger acceleration.
    bool const visited = slow.peak_angle > 0.25 && fast.peak_angle > 0.25;
    bool const quicker = fast.duration < slow.duration &&
                         fast.peak_acceleration > slow.peak_acceleration;
    return visited && quicker ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main(int p_argc, char* p_argv[])
{
    return lesson::run(example, p_argc, p_argv);
}
