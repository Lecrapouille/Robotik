// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 25-CalibrateRobot.cpp
//! Measure the errors of the encoders of one machine, then start it safely.
//!
//! Two robots of the same model run the same program, but their encoders are not
//! mounted at the exact same angle. Each machine has a small file with its own
//! errors: its calibration. If you take the file of another machine, the robot is
//! not where it believes. So the file has the serial number of its machine, and
//! the runtime compares it with the one that the driver reads.
//!
//! This program runs without hardware: the machine is simulated below.
// ****************************************************************************

#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Robot/Calibration.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include <array>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>

using namespace robotik::literals;

// ****************************************************************************
//! An arm that exists without the program: it stays where it is when the program
//! ends, and a person can push it.
// ****************************************************************************
struct Machine
{
    std::string serial;             //!< Number on its plate.
    std::array<double, 6> angles{}; //!< Where its joints really are (rad).
    //! Error of each encoder: what it reads minus the truth (rad).
    std::array<double, 6> errors{};
};

// ****************************************************************************
//! The driver. It gives and receives the angles of the encoders, and does not
//! know that they are wrong: the calibration is not its job.
// ****************************************************************************
class Driver final: public robotik::RobotBackend
{
public:

    //! @param p_machine At the end of the cable. It must live longer.
    explicit Driver(Machine& p_machine) : m_machine(p_machine) {}

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}

    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}

    // -----------------------------------------------------------------------------
    // A real driver reads the number in the memory of a motor. The runtime asks
    // for it before the motors have power.
    [[nodiscard]] Identity identity() const override
    {
        return { "", m_machine.serial };
    }

    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo& p_io, robotik::Seconds) noexcept override
    {
        for (robotik::JointId id = 0; id < p_io.countJoints(); ++id)
        {
            if (robotik::isPositionMode(p_io.mode(id)))
            {
                m_machine.angles[id] = p_io.target(id) - m_machine.errors[id];
            }
        }
    }

    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& p_io) noexcept override
    {
        for (robotik::JointId id = 0; id < p_io.countJoints(); ++id)
        {
            p_io.measureJoint(
                id, m_machine.angles[id] + m_machine.errors[id], 0.0);
        }
    }

private:

    Machine& m_machine;
};

// -----------------------------------------------------------------------------
//! Adds the robot and the driver of a machine to a cell.
static robotik::RobotRuntime& connect(robotik::RoboticCell& p_cell,
                                      Machine& p_machine)
{
    robotik::RobotRuntime& arm = p_cell.addRobot(
        "arm",
        std::filesystem::path(
            "data/packs/robotik.robots.generic.arm6/robot_6axis.urdf"));
    // The motors hold the joints from the start. Without this line the joints are
    // released, and a real arm would fall.
    arm.hold();
    arm.connect(std::make_unique<Driver>(p_machine));
    return arm;
}

// -----------------------------------------------------------------------------
//! In the workshop: a person puts the arm at zero with the marks on its joints.
//! What the encoders read is then their error.
static robotik::Calibration calibrate(Machine& p_machine)
{
    p_machine.angles.fill(0.0);
    robotik::RoboticCell cell;
    robotik::RobotRuntime& arm = connect(cell, p_machine);
    // `activate` reads the encoders, and moves nothing.
    robotik::require(cell.activate());

    robotik::Calibration calibration;
    calibration.model = arm.robot().model().name;
    calibration.serial = p_machine.serial;
    robotik::JointSet const& joints = arm.robot().joints();
    for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
    {
        // offset = known position - position read. The known position is 0 here.
        robotik::Radians const read =
            joints.position(joints.requireRevolute(id));
        calibration.offsets.set(joints.name(id), -read);
    }
    return calibration;
}

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Step 1: measure the errors one time, and keep them in a file. It is a
        // text that you can read. Keep a copy: it is as useful as the robot.
        Machine machine{ "A0042",
                         {},
                         { 0.02, -0.25, 0.01, 0.0, 0.03, -0.01 } };
        std::filesystem::path const file =
            std::filesystem::temp_directory_path() / "A0042.calibration";
        std::filesystem::remove(file); // never the one of another day
        std::ofstream out(file);
        out << robotik::toText(calibrate(machine));
        out.close(); // A full disk is seen here.
        if (!out)
        {
            std::cerr << "Cannot write " << file.string() << '\n';
            return EXIT_FAILURE;
        }
        std::cout << "Calibration: " << file.string() << '\n';

        // Step 2: another day. The arm was off, and a person moved joint2.
        machine.angles[1] = 0.4;
        robotik::RoboticCell cell;
        robotik::RobotRuntime& arm = connect(cell, machine);
        robotik::require(arm.setCalibration(
            robotik::require(robotik::loadCalibration(file))));

        // Step 3: start. The runtime checks the number of the machine, reads the
        // encoders, and holds the arm where it is. It does not jump to its home.
        robotik::require(cell.activate());
        robotik::JointSet& joints = arm.robot().joints();
        robotik::Revolute const shoulder = joints.requireRevolute("joint2");
        double const believed = joints.position(shoulder).value();
        cell.step(0.01_s);
        std::cout << "joint2 believed at " << believed << " rad, really at "
                  << machine.angles[1] << " rad\n";
        bool const started = std::abs(believed - 0.4) <= 1e-9 &&
                             std::abs(machine.angles[1] - 0.4) <= 1e-9;

        // Step 4: a target is an angle of the model. The arm really goes there.
        joints.moveTo(shoulder, 0.1_rad);
        cell.step(0.01_s);
        std::cout << "Target 0.1 rad, really at " << machine.angles[1]
                  << " rad\n";
        bool const moved = std::abs(machine.angles[1] - 0.1) <= 1e-9;

        // Step 5: the same file with another machine. The robot does not start,
        // and its motors never had power.
        Machine other{ "B0007", {}, {} };
        robotik::RoboticCell wrong;
        robotik::require(connect(wrong, other)
                             .setCalibration(robotik::require(
                                 robotik::loadCalibration(file))));
        robotik::Result<void> const refused = wrong.activate();
        std::cout << (refused ? "Accepted" : refused.error()) << '\n';
        return started && moved && !refused ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
