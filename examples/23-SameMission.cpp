// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 23-SameMission.cpp
//! Run one mission in the simulator, then on the driver of a robot.
//!
//! You write and test a mission in the simulator. Then you connect the real
//! robot and change nothing in the mission. Only the program around it changes:
//! who owns the robot, and what moves it.
//!
//! The real robot is not here, so this program uses a virtual drive. It behaves
//! as a motor controller on a bus: the joints follow their targets with some
//! delay, their speed is limited, and the cable can be unplugged. Replace
//! it by your driver (lesson 21).
// ****************************************************************************

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/Run.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <utility>

using namespace robotik::literals;

//! Where the mission puts joint2.
static constexpr robotik::Radians TARGET{ 0.8 };

// -----------------------------------------------------------------------------
//! The mission. It sees skills and a robot, never a simulator nor a driver.
//! This function is the part that you do not write twice.
static robotik::SkillId prepare(robotik::Mission& p_mission)
{
    return p_mission.skills().add<robotik::MoveJointSkill>(
        { .name = "Raise" }, "joint2", TARGET);
}

// ****************************************************************************
//! The driver of a robot that does not exist.
// ****************************************************************************
class VirtualDrive final: public robotik::RobotBackend
{
public:

    //! Removes the cable, or puts it back.
    void plug(bool p_plugged)
    {
        m_plugged = p_plugged;
    }

    // -----------------------------------------------------------------------------
    // A real driver opens its bus here.
    void attach(robotik::RobotIo&) override {}

    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}

    // -----------------------------------------------------------------------------
    // A real driver sends the targets, and the motors move by themselves.
    void write(robotik::RobotIo&, robotik::Seconds p_dt) noexcept override
    {
        m_dt = p_dt.value();
    }

    // -----------------------------------------------------------------------------
    // A real driver reads the encoders. Here the speed of a joint is its distance
    // to the target divided by 30 ms, at 2 rad/s at most: after 30 ms the joint
    // did 63 % of a small step. This is a time constant, the inertia of a motor
    // and its loop. It is not the time of a message on the bus: here the command
    // arrives at once.
    void read(robotik::RobotIo& p_io) noexcept override
    {
        if (!m_plugged)
        {
            return; // no new measure: the last ones stay
        }
        for (robotik::JointId id = 0; id < p_io.countJoints(); ++id)
        {
            double const angle = p_io.position(id);
            double speed = 0.0;
            if (robotik::isPositionMode(p_io.mode(id)))
            {
                double const late = p_io.target(id) - angle;
                speed = std::clamp(late / TIME_CONSTANT, -2.0, 2.0);
            }
            p_io.measureJoint(id, angle + speed * m_dt, speed);
        }
    }

    // -----------------------------------------------------------------------------
    // A lost link is a status, not an exception: the robot then goes to its safe
    // state and the skills that use it fail.
    [[nodiscard]] Health health() const noexcept override
    {
        return m_plugged ? Health{} : Health{ false, "the cable is unplugged" };
    }

private:

    static constexpr double TIME_CONSTANT = 0.03; //!< Of the motors (s).
    double m_dt = 0.0;     //!< Duration of the period (s).
    bool m_plugged = true; //!< False without cable.
};

// -----------------------------------------------------------------------------
//! Adds the robot and its driver to a cell, then starts the cell.
//! @return The driver, to unplug it.
static VirtualDrive& addRobot(robotik::RoboticCell& p_cell)
{
    robotik::RobotRuntime& robot = p_cell.addRobot(
        "robot",
        std::filesystem::path(
            "data/packs/robotik.robots.generic.arm6/robot_6axis.urdf"));
    // The name that the skills reserve: the same as in the simulation.
    robot.addActuator<robotik::JointGroup>("arm");
    std::unique_ptr<VirtualDrive> drive = std::make_unique<VirtualDrive>();
    VirtualDrive& kept = *drive;
    robot.connect(std::move(drive));
    robotik::require(p_cell.activate());
    return kept;
}

// -----------------------------------------------------------------------------
//! Prints the result of a run and checks the measured angle.
static bool report(char const* p_where,
                   robotik::SkillState p_state,
                   robotik::RoboticCell const& p_cell)
{
    robotik::JointSet const& joints = p_cell.robot().joints();
    robotik::Radians const angle =
        joints.position(joints.requireRevolute("joint2"));
    std::cout << p_where << ": " << robotik::toString(p_state) << " at "
              << p_cell.time().value() << " s, joint2 at " << angle.value()
              << " rad\n";
    return p_state == robotik::SkillState::Succeeded &&
           std::abs((angle - TARGET).value()) <= 0.02;
}

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Step 1: in the simulator. The simulation owns the cell and the mission.
        std::unique_ptr<robotik::Simulation> simulation =
            robotik::require(robotik::Simulation::openRobot(
                "robotik.robots.generic.arm6.arm_6axis"));
        robotik::SkillId const simulated = prepare(simulation->mission());
        robotik::SkillState const physics =
            robotik::run(*simulation, simulated, 10.0_s);
        bool const first = report("Simulator", physics, simulation->cell());

        // Step 2: on the driver. Your program owns the cell, and the mission
        // borrows it. There is no physics and no true position of the objects.
        robotik::RoboticCell cell;
        addRobot(cell);
        robotik::Mission mission(cell, {});
        robotik::SkillId const driven = prepare(mission);
        robotik::SkillState const bench = robotik::run(mission, driven, 10.0_s);
        bool const second = report("Driver", bench, cell);

        // Step 3: test what a simulator does not show, a cable that is unplugged
        // during the movement. `stepMission` makes one period. On a real robot,
        // call it at the rate of the motors, every 10 ms here.
        robotik::RoboticCell broken;
        VirtualDrive& drive = addRobot(broken);
        robotik::Mission unlucky(broken, {});
        robotik::SkillId const lost = prepare(unlucky);
        unlucky.start();
        unlucky.skills().request(lost);
        for (int tick = 0; tick < 20; ++tick)
        {
            robotik::stepMission(unlucky, 0.01_s);
        }
        drive.plug(false);

        // The program does not stop at the first bad status. It continues to make
        // periods: this is how it sees that the link is back. During this time the
        // runtime puts the arm in its safe state, which is to stay where it is, and
        // the scheduler ends the skill and frees the arm.
        robotik::RobotRuntime::StepStatus status =
            robotik::RobotRuntime::StepStatus::OK;
        for (int tick = 0; tick < 10; ++tick)
        {
            status = robotik::stepMission(unlucky, 0.01_s);
        }
        robotik::SkillScheduler const& skills = unlucky.skills();
        std::cout << "Unplugged: " << robotik::toString(skills.state(lost)) << ", "
                  << robotik::toString(skills.reason(lost)) << '\n';
        bool const third =
            status == robotik::RobotRuntime::StepStatus::UNHEALTHY &&
            skills.state(lost) == robotik::SkillState::Failed &&
            skills.reason(lost) == robotik::SkillReason::ResourceLost &&
            skills.holder(broken.resources().require("arm").id) ==
                robotik::NO_SKILL;

        // Step 4: put the cable back. This is not enough: a person may have a hand
        // in the robot. The arm holds its position, and the cell stays unhealthy.
        drive.plug(true);
        for (int tick = 0; tick < 100; ++tick)
        {
            status = robotik::stepMission(unlucky, 0.01_s);
        }
        robotik::JointSet const& joints = broken.robot().joints();
        double const waiting =
            joints.position(joints.requireRevolute("joint2")).value();
        std::cout << "Plugged again: joint2 waits at " << waiting << " rad\n";
        for (std::string const& fault : broken.describeFaults())
        {
            std::cout << "  " << fault << '\n';
        }
        bool const fourth =
            status == robotik::RobotRuntime::StepStatus::UNHEALTHY &&
            waiting < TARGET.value() / 2.0;

        // Step 5: the person looks at the robot, then agrees. In your program this
        // call is behind a button, never in a loop. The old movement does not
        // start again: the program asks for a new one.
        robotik::require(broken.acknowledge());
        bool const fifth =
            report("New request", robotik::run(unlucky, lost, 10.0_s), broken);
        return first && second && third && fourth && fifth ? EXIT_SUCCESS
                                                          : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
