// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// What a const object gives is const: a reader cannot command through it.
// Checked by the compiler; the test body only makes the file a test.

#include "main.hpp"

#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <type_traits>
#include <utility>

//! True when the expression type, references and pointers removed, is const.
template <typename T>
inline constexpr bool CONST_RESULT =
    std::is_const_v<std::remove_pointer_t<std::remove_reference_t<T>>>;

using Actuators = robotik::ActuatorSet;

// A mission always exposes the runtime interface. Only the simulation
// can see the same cell with its additional measurement methods.
static_assert(std::is_final_v<robotik::Mission>);
static_assert(
    std::is_same_v<decltype(std::declval<robotik::Simulation&>().mission()),
                   robotik::Mission&>);
static_assert(std::is_same_v<
              decltype(std::declval<robotik::Simulation const&>().mission()),
              robotik::Mission const&>);
static_assert(std::is_same_v<decltype(std::declval<robotik::Mission&>().cell()),
                             robotik::RoboticCell&>);
static_assert(
    std::is_same_v<decltype(std::declval<robotik::Mission const&>().cell()),
                   robotik::RoboticCell const&>);
static_assert(
    std::is_same_v<decltype(std::declval<robotik::Simulation&>().cell()),
                   robotik::SimulatedCell&>);
static_assert(
    std::is_same_v<decltype(std::declval<robotik::Simulation const&>().cell()),
                   robotik::SimulatedCell const&>);
static_assert(
    CONST_RESULT<decltype(std::declval<robotik::Robot&>().sensors())>);

static_assert(CONST_RESULT<decltype(std::declval<Actuators const&>()[0])>);
static_assert(
    CONST_RESULT<decltype(std::declval<Actuators const&>().find("cup"))>);
static_assert(CONST_RESULT<decltype(std::declval<Actuators const&>()
                                        .find<robotik::VacuumGripper>("cup"))>);
static_assert(CONST_RESULT<decltype(std::declval<Actuators const&>()
                                        .findFirst<robotik::VacuumGripper>())>);
static_assert(
    !CONST_RESULT<decltype(std::declval<Actuators&>()
                               .findFirst<robotik::VacuumGripper>())>);
static_assert(CONST_RESULT<decltype(robotik::Diagnostics{}.planner)>);
static_assert(
    CONST_RESULT<decltype(std::declval<robotik::Robot const&>().kinematics())>);
static_assert(CONST_RESULT<decltype(std::declval<robotik::RobotRuntime const&>()
                                        .backend())>);

// The Robot of the skills reaches nothing of the simulator: no ECS world,
// no entity, no backend, no writable kinematics, no base to write. The
// session (the program that runs the robot) has them. A requires clause is
// only soft in a template, hence the concept.
template <typename R>
concept ReachesSimulator = requires(R& p_robot) { p_robot.world(); } ||
                           requires(R& p_robot) { p_robot.root(); } ||
                           requires(R& p_robot) { p_robot.link("tcp"); } ||
                           requires(R& p_robot) { p_robot.backend(); } ||
                           requires(R& p_robot) { p_robot.urdfFrame(); } ||
                           requires(R& p_robot) { p_robot.measureBase({}); };

static_assert(!ReachesSimulator<robotik::Robot>);
static_assert(ReachesSimulator<robotik::RobotRuntime>);
static_assert(
    CONST_RESULT<decltype(std::declval<robotik::Robot&>().kinematics())>);
static_assert(!CONST_RESULT<
              decltype(std::declval<robotik::RobotRuntime&>().kinematics())>);

// Only the runtime writes sensor readings and device state. A skill cannot
// change a measured joint position, vacuum state, fault, device list or robot
// id.
template <typename R>
concept WritesMeasures =
    requires(R& p_robot) { p_robot.joints().measure(0, 0.0, 0.0); } ||
    requires(R& p_robot) { p_robot.joints().place(0, 0.0); } ||
    requires(R& p_robot) { p_robot.joints().setHome(0, 0.0); } ||
    requires(R& p_robot) { p_robot.resources().fail("arm"); } ||
    requires(R& p_robot) { p_robot.resources().restoreAll(); } ||
    requires(R& p_robot) {
        p_robot.actuators().template add<robotik::VacuumGripper>("cup");
    };

static_assert(!WritesMeasures<robotik::Robot>);
static_assert(WritesMeasures<robotik::RobotRuntime>);

//! A measure of a joint or of a cup comes from a driver (RobotIo) or from the
//! library: a program does not write it, even with the runtime.
template <typename R>
concept InventsMeasures = requires(R& p_robot) {
    p_robot.measureJoint(robotik::Revolute{},
                         robotik::Radians(0.0),
                         robotik::AngularVelocity(0.0));
} || requires(R& p_robot, robotik::VacuumGripper& p_cup) {
    p_robot.measureHolding(p_cup, true);
} || requires(R& p_robot) { p_robot.setId("arm"); };
static_assert(!InventsMeasures<robotik::RobotRuntime>);

//! True when a cup lets anyone write its measured vacuum.
template <typename C>
concept CupWritesVacuum = requires(C& p_cup) { p_cup.measureHolding(true); };
static_assert(!CupWritesVacuum<robotik::VacuumGripper>);

// -----------------------------------------------------------------------------
TEST(ConstAccess, ConstObjectsGiveConstParts)
{
    SUCCEED() << "checked by the static_asserts of this file";
}
