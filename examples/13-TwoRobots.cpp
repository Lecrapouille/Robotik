// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 13-TwoRobots.cpp
//! Two arms in one cell: they work together, then one copies the other.
//!
//! A cell can contain several robots. They share one clock, one physics and one
//! scheduler of skills. Each robot keeps its own joints and its own devices, so
//! the two arms can both have a joint named `joint1`.
// ****************************************************************************

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Mission/Run.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <utility>

using namespace robotik::literals;

//! The same arm two times. Only the name and the place are different.
static constexpr char const* TWO_ARMS = R"(
entities:
  - id: left
    use: robotik.robots.generic.arm6.arm_6axis
    pose: { position: [0.0, 0.6, 0.0] }
  - id: right
    use: robotik.robots.generic.arm6.arm_6axis
    pose: { position: [0.0, -0.6, 0.0] }
)";

// ****************************************************************************
//! The right arm does the movement of the left arm, as in a mirror.
//!
//! A skill commands one robot only, the one of its context. It can read the
//! others: this is how two robots coordinate their movements.
//!
//! The joints are found once, before the movement: a tick makes no search. A
//! handle belongs to its robot. With the handle of the left arm, the right arm
//! throws: the same number can be another joint there.
// ****************************************************************************
class Mirror final: public robotik::Skill
{
public:

    //! @param p_left The arm to copy. It must live longer than the skill.
    //! @param p_right The arm that moves, to find its joint.
    //! @param p_end Angle of the left arm at the end of the movement.
    Mirror(robotik::Robot const& p_left,
           robotik::Robot const& p_right,
           robotik::Radians p_end)
        : m_leader(p_left.joints()),
          m_leader_base(p_left.joints().requireRevolute("joint1")),
          m_base(p_right.joints().requireRevolute("joint1")),
          m_end(p_end)
    {
    }

    //! One step: read the left arm, command the right one.
    robotik::Status tick(robotik::RobotContext& p_context, robotik::Seconds) override
    {
        robotik::Radians const angle = m_leader.position(m_leader_base);
        robotik::JointSet& joints = p_context.robot.joints();
        joints.moveTo(m_base, -angle);

        // The end: the left arm is at its target, and this arm too.
        bool const led = std::abs((angle - m_end).value()) <= 0.02;
        return led && joints.hasReached(m_base, 0.02_rad)
                   ? robotik::Status::SUCCESS
                   : robotik::Status::RUNNING;
    }

    //! The skill must stop now: stay where the arm is.
    void cancel(robotik::RobotContext& p_context) override
    {
        p_context.robot.joints().hold();
    }

private:

    robotik::JointSet const& m_leader; //!< Joints of the left arm, read only.
    robotik::Revolute m_leader_base;   //!< Its first joint.
    robotik::Revolute m_base;          //!< First joint of the right arm.
    robotik::Radians m_end;            //!< Angle of the left arm at the end.
};

// -----------------------------------------------------------------------------
//! Asks for two skills at the same time and waits for both.
//! @param[out] p_together Steps during which the two skills were running.
//! @return True when both succeeded within 10 s.
static bool runBoth(robotik::Simulation& p_simulation,
                    robotik::SkillId p_first,
                    robotik::SkillId p_second,
                    int& p_together)
{
    robotik::SkillScheduler& skills = p_simulation.mission().skills();
    // `request` does not wait. The scheduler starts the two skills in the same
    // step because they do not need the same arm.
    skills.request(p_first);
    skills.request(p_second);
    p_together = 0;
    for (int tick = 0; tick < 1000; ++tick)
    {
        // One step for the whole cell: both robots move.
        p_simulation.step(0.01_s);
        robotik::SkillState const first = skills.state(p_first);
        robotik::SkillState const second = skills.state(p_second);
        if (first == robotik::SkillState::Running &&
            second == robotik::SkillState::Running)
        {
            ++p_together;
        }
        if (first == robotik::SkillState::Succeeded &&
            second == robotik::SkillState::Succeeded)
        {
            return true;
        }
    }
    return false;
}

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Step 1: open the world. With several robots, always give a name:
        // `cell().robot()` throws, because it does not know which one you want.
        std::unique_ptr<robotik::Simulation> simulation =
            robotik::require(robotik::Simulation::openWorld(
                robotik::require(robotik::parseWorld(TWO_ARMS))));
        robotik::SimulatedCell& cell = simulation->cell();
        for (robotik::Robot const* robot : cell.robots())
        {
            std::cout << "Robot " << robot->id() << ": "
                      << robot->joints().countJoints() << " joints\n";
        }
        robotik::JointSet const& left = cell.requireRobot("left").joints();
        robotik::JointSet const& right = cell.requireRobot("right").joints();

        // Step 2: one skill for each arm. `robot` says which arm the skill
        // drives. Each skill reserves the arm of its robot: left.arm, right.arm.
        robotik::Mission& mission = simulation->mission();
        mission.start();
        robotik::SkillId const raise_left =
            mission.skills().add<robotik::MoveJointSkill>(
                { .name = "RaiseLeft", .robot = "left" }, "joint2", 0.6_rad);
        robotik::SkillId const raise_right =
            mission.skills().add<robotik::MoveJointSkill>(
                { .name = "RaiseRight", .robot = "right" }, "joint2", 0.0_rad);

        // Step 3: run them at the same time.
        int together = 0;
        if (!runBoth(*simulation, raise_left, raise_right, together) || together == 0)
        {
            std::cerr << "The two arms did not move together\n";
            return EXIT_FAILURE;
        }
        std::cout << "Two skills together during " << together << " steps\n";

        // Step 4: now the right arm depends on the left one.
        robotik::SkillId const turn =
            mission.skills().add<robotik::MoveJointSkill>(
                { .name = "TurnLeft", .robot = "left" }, "joint1", 0.5_rad);
        robotik::SkillSpec spec;
        spec.name = "MirrorLeft";
        spec.robot = "right";
        spec.resources = { cell.resources().require("right.arm") };
        robotik::SkillId const mirror =
            mission.skills().add<Mirror>(std::move(spec),
                                         cell.requireRobot("left"),
                                         cell.requireRobot("right"),
                                         0.5_rad);
        if (!runBoth(*simulation, turn, mirror, together))
        {
            std::cerr << "The right arm did not copy the left arm\n";
            return EXIT_FAILURE;
        }

        // Step 5: check the angles, and that the arms did not touch.
        double const angle_left =
            left.position(left.requireRevolute("joint1")).value();
        double const angle_right =
            right.position(right.requireRevolute("joint1")).value();
        std::cout << "joint1: left " << angle_left << " rad, right " << angle_right
                  << " rad\n";
        bool const symmetric = std::abs(angle_left + angle_right) <= 0.05;
        bool const safe =
            simulation->requireQuery("collision_count", { "left" }) == 0.0;
        return symmetric && safe ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
