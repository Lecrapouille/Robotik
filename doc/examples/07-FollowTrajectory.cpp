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

#include "RobotIK/Robot/Motion/MotionMeter.hpp"
#include "RobotIK/Robot/TrajectoryPlayer.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Lesson.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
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
    std::unique_ptr<robotik::RobotScene> arm =
        robotik::require(robotik::RobotScene::open(robots::arm6::MODEL));
    robotik::Robot& robot = arm->robot();
    robotik::JointSet& joints = robot.joints();
    // The settings of a joint need its handle: a small number, found once.
    robotik::Revolute const joint =
        robotik::require(robots::arm6::view(robot)).shoulder().handle();

    // Step 1: the limits. The URDF file gives the largest speed of a joint, but
    // not its acceleration nor its jerk. Take them from the data sheet of the
    // motor. Without them, RobotIK uses cautious values made from the speed.
    joints.setRateLimits(joint, p_settings.acceleration, p_settings.jerk);

    // Step 2: the gains. Change them before the first step.
    joints.gains(joint) = p_settings.gains;

    // Step 3: the trajectory. A waypoint has a label for messages, a posture and
    // a duration. Here there is no duration: the arm goes as fast as the limits
    // allow. With a duration, for example 2.0_s, the move is slower.
    robotik::JointTrajectory path;
    robotik::JointPosture raise;
    raise.set("joint2", 0.3_rad);
    robotik::JointPosture lower;
    lower.set("joint2", 0.1_rad);
    path.waypoints = { { "raise", raise, {} }, { "lower", lower, {} } };

    // Plan all the moves now, before the loop: the calculation is long compared
    // with a step. `false` means: do not start again after the last waypoint.
    robotik::TrajectoryPlayer player;
    if (!player.play(robot, path, false))
    {
        throw std::runtime_error(player.error());
    }

    // Step 4: open the file. The names of the columns contain the units.
    std::ofstream csv(p_csv);
    if (!csv)
    {
        throw std::runtime_error("Cannot write " + p_csv.string());
    }
    csv << "time_s,reference_rad,angle_rad,speed_rad_s,acceleration_rad_s2,"
           "jerk_rad_s3,torque_nm\n";

    // The meter derives the acceleration and the jerk from the measured speed.
    // The robot updates it at each step, so it costs nothing here.
    robotik::MotionMeter const& meter = arm->runtime().motionMeter();

    // Step 5: the control loop, 10 ms per turn, 10 s at most. First the player
    // writes a reference, as base.follow() does in lesson 3. The robot
    // then advances one step.
    Measures measures;
    for (int tick = 0; tick < 1000; ++tick)
    {
        player.update(robot, 0.01_s);
        if (arm->step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
        {
            throw std::runtime_error("The robot stopped before the end");
        }

        // Step 6: record what was asked and what was measured.
        robotik::Seconds const now = arm->runtime().time();
        double const reference = joints.target(joint.id());
        double const angle = joints.position(joint).value();
        double const acceleration = meter.acceleration(joint.id());
        csv << now.value() << ',' << reference << ',' << angle << ','
            << joints.velocity(joint).value() << ',' << acceleration << ','
            << meter.jerk(joint.id()) << ',' << joints.effort(joint).value()
            << '\n';

        measures.peak_angle = std::max(measures.peak_angle, angle);
        measures.peak_acceleration =
            std::max(measures.peak_acceleration, std::abs(acceleration));
        measures.worst_error =
            std::max(measures.worst_error, std::abs(reference - angle));

        // The player stops after its last reference. The motor is a little late:
        // wait until the measured angle is also at the target.
        if (!player.isPlaying() && std::abs(angle - 0.1) <= 0.02)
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
