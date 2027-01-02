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

#include "robots/Arm6.hpp"

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Mission/Run.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include "Lesson.hpp"

#include <cstdlib>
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
//! An axis is a joint with its robot. The skill keeps two of them, one of each
//! arm: a tick makes no search, and cannot mix the two robots.
// ****************************************************************************
class Mirror final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_leader The joint to copy. Its robot must live longer.
    //! @param p_follower The joint that moves, on the robot of the skill.
    //! @param p_end Angle of the leader at the end of the movement.
    Mirror(robotik::Axis<robotik::Radians> p_leader,
           robotik::Axis<robotik::Radians> p_follower,
           robotik::Radians p_end)
        : m_leader(p_leader), m_follower(p_follower), m_end(p_end)
    {
    }

    // -----------------------------------------------------------------------------
    //! One step: read the left arm, command the right one.
    robotik::Status tick(robotik::RobotContext&, robotik::Seconds) override
    {
        robotik::Radians const angle = m_leader.position();
        m_follower.moveTo(-angle);

        // The end: the left arm is at its target, and this arm too.
        return robotik::isNear(angle, m_end, 0.02_rad) &&
                       m_follower.hasReached(0.02_rad)
                   ? robotik::Status::SUCCESS
                   : robotik::Status::RUNNING;
    }

    // -----------------------------------------------------------------------------
    //! The skill must stop now: stay where the arm is.
    void cancel(robotik::RobotContext& p_context) override
    {
        p_context.robot.joints().hold();
    }

private:

    robotik::Axis<robotik::Radians> m_leader;   //!< Of the left arm.
    robotik::Axis<robotik::Radians> m_follower; //!< Of the right arm.
    robotik::Radians m_end; //!< Angle of the left arm at the end.
};

// -----------------------------------------------------------------------------
//! @return True when a run is over, well or not.
static bool isOver(robotik::SkillState p_state)
{
    return p_state == robotik::SkillState::Succeeded ||
           p_state == robotik::SkillState::Failed ||
           p_state == robotik::SkillState::Cancelled;
}

// -----------------------------------------------------------------------------
//! Waits for two runs. If one fails, the other stops too: here one arm alone has
//! no useful work. Another program may let the second arm finish.
//! @param[out] p_together Steps during which the two skills were running.
//! @return True when both succeeded within 10 s.
static bool waitBoth(robotik::Simulation& p_simulation,
                     robotik::RunId p_first,
                     robotik::RunId p_second,
                     int& p_together)
{
    robotik::SkillScheduler& skills = p_simulation.mission().skills();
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
        if (isOver(first) && isOver(second))
        {
            return first == robotik::SkillState::Succeeded &&
                   second == robotik::SkillState::Succeeded;
        }
        // A cancelled skill stops its arm in the next steps. To cancel a run that
        // is over does nothing.
        if (isOver(first) && first != robotik::SkillState::Succeeded)
        {
            skills.cancel(p_second);
        }
        if (isOver(second) && second != robotik::SkillState::Succeeded)
        {
            skills.cancel(p_first);
        }
    }
    return false;
}

// -----------------------------------------------------------------------------
//! Asks for two skills at the same time and waits for both (see @ref waitBoth).
static bool runBoth(robotik::Simulation& p_simulation,
                    robotik::SkillId p_first,
                    robotik::SkillId p_second,
                    int& p_together)
{
    robotik::SkillScheduler& skills = p_simulation.mission().skills();
    // `request` does not wait. It gives a ticket. The scheduler starts the two
    // skills in the same step because they do not need the same arm.
    robotik::RunId const first = skills.request(p_first);
    robotik::RunId const second = skills.request(p_second);
    return waitBoth(p_simulation, first, second, p_together);
}

// -----------------------------------------------------------------------------
static int example()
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
    // Two robots of one kind: the same class, two views.
    robots::arm6::View const left =
        robotik::require(robots::arm6::view(cell.requireRobot("left")));
    robots::arm6::View const right =
        robotik::require(robots::arm6::view(cell.requireRobot("right")));

    // Step 2: one skill for each arm. `robot` says which arm the skill
    // drives. Each skill reserves the arm of its robot: left.arm, right.arm.
    robotik::Mission& mission = simulation->mission();
    mission.start();
    robotik::SkillId const raise_left =
        mission.skills().add<robotik::MoveJointSkill>(
            { .name = "RaiseLeft", .robot = "left" }, left.shoulder(), 0.6_rad);
    robotik::SkillId const raise_right =
        mission.skills().add<robotik::MoveJointSkill>(
            { .name = "RaiseRight", .robot = "right" },
            right.shoulder(),
            0.0_rad);

    // Step 3: run them at the same time.
    int together = 0;
    if (!runBoth(*simulation, raise_left, raise_right, together) ||
        together == 0)
    {
        std::cerr << "The two arms did not move together\n";
        return EXIT_FAILURE;
    }
    std::cout << "Two skills together during " << together << " steps\n";

    // Step 4: now the right arm depends on the left one.
    robotik::SkillId const turn = mission.skills().add<robotik::MoveJointSkill>(
        { .name = "TurnLeft", .robot = "left" }, left.waist(), 0.5_rad);
    robotik::SkillSpec spec;
    spec.name = "MirrorLeft";
    spec.robot = "right";
    spec.resources = { cell.resources().require("right.arm") };
    robotik::SkillId const mirror = mission.skills().add<Mirror>(
        std::move(spec), left.waist(), right.waist(), 0.5_rad);
    if (!runBoth(*simulation, turn, mirror, together))
    {
        std::cerr << "The right arm did not copy the left arm\n";
        return EXIT_FAILURE;
    }

    // Step 5: check the angles, and that the arms did not touch.
    robotik::Radians const angle_left = left.waist().position();
    robotik::Radians const angle_right = right.waist().position();
    std::cout << "waist: left " << angle_left << ", right " << angle_right
              << '\n';
    bool const symmetric = robotik::isNear(angle_left, -angle_right, 0.05_rad);
    bool const safe =
        simulation->requireQuery("collision_count", { "left" }) == 0.0;

    // Step 6: break the left arm during a movement of both. The right arm is
    // not broken, but it stops too, and the program knows it at once.
    robotik::SkillScheduler& skills = mission.skills();
    robotik::RunId const broken =
        skills.request(skills.add<robotik::MoveJointSkill>(
            { .name = "LowerLeft", .robot = "left" },
            left.shoulder(),
            0.0_rad));
    robotik::RunId const healthy =
        skills.request(skills.add<robotik::MoveJointSkill>(
            { .name = "RaiseRightAgain", .robot = "right" },
            right.shoulder(),
            0.6_rad));
    for (int tick = 0; tick < 10; ++tick)
    {
        simulation->step(0.01_s);
    }
    cell.resources().fail("left.arm");
    bool const finished = waitBoth(*simulation, broken, healthy, together);
    std::cout << "Left arm broken: left "
              << robotik::toString(skills.state(broken)) << ", right "
              << robotik::toString(skills.state(healthy)) << '\n';
    bool const stopped =
        !finished && skills.state(broken) == robotik::SkillState::Failed &&
        skills.state(healthy) == robotik::SkillState::Cancelled;
    return symmetric && safe && stopped ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
