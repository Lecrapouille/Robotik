// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RobotIK.hpp
//! Includes the public RobotIK types that a C++ program uses most often.
//!
//! RobotIK is built as a stack: each level uses the levels below it and
//! works without the levels above it, so a program takes only what it needs.
//! From the bottom (layers and libraries:
//! doc/architecture/02-the-layers.md; words: doc/reference/glossary.md):
//! @li Robot (librobotik-runtime: layers Common, Hal, Robot): what runs on the
//!     robot at every control period. The robots of a team, their joints,
//!     sensors, actuators, kinematics and planned moves, and the hardware
//!     abstraction (HAL) that connects them to a simulator or to drivers.
//!     No physics engine, no file reader. Open it with
//!     @ref robotik::RoboticCell, or with @ref robotik::RobotScene::open
//!     for one simulated robot.
//! @li Mission (librobotik-autonomy: layers Autonomy, Mission): what decides.
//!     Skills on a scheduler with resources, beliefs, a controller
//!     (behavior tree, PDDL planner, GRAFCET) and the dialog. It reads the
//!     beliefs, never the truth, so it runs the same on real robots. Open it
//!     with @ref robotik::Mission on a team, or
//!     @ref std::unique_ptr<robotik::SimulatedMission> in a simulated world.
//! @li Simulation (librobotik-simulation: layers Backends, Sim, Cell,
//!     Package): what only a simulation has. MuJoCo, the simulated world
//!     and its truth (@ref robotik::SimulatedCell), faults, the story of the
//!     people, the YAML files, the plugins and the verdict of a run. Open it
//!     with @ref std::unique_ptr<robotik::SimulatedCell> (a world without a job) or
//!     @ref robotik::Simulation (a scenario file and its assertions).
//!
//! A fourth library, librobotik-viewer, draws a simulation in 3D; this
//! header does not include it (RobotIK/Viewer/).
//!
//! Which one to open: doc/tutorials/02-four-small-programs.md gives one small
//! program for each entry point (std::unique_ptr<RobotScene>, std::unique_ptr<SimulatedCell>,
//! std::unique_ptr<SimulatedMission>, Simulation).
//!
//! Include it for a small application or a test. Inside the library and the
//! plugins, include the precise header: it builds faster.
//!
//! @code
//! #include "RobotIK/RobotIK.hpp"
//!
//! // In a function that returns a robotik::Result
//! robotik::Scenario scenario;
//! ROBOTIK_TRY_ASSIGN(scenario, robotik::loadScenario(path, assets));
//! compages::world::World world;
//! robotik::Simulation simulation(world, std::move(scenario));
//! while (!simulation.finished())
//!     simulation.step(robotik::Seconds(0.01));
//! @endcode
//!
//! @par Contract
//! - Promises: the same API on a simulated and a real robot; files are read
//!   with a @c Result, never an exception.
//! - Expects: skills read beliefs, never the ground truth.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Agents/Agent.hpp"
#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"
#include "RobotIK/Autonomy/Perception/Localization.hpp"
#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Simulation/Backends/Mujoco/MujocoBackend.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Simulation/Faults/Faults.hpp"
#include "RobotIK/Simulation/Learning/Environment.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Robot/Resources.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Robot/Sensors/ForceTorqueSensor.hpp"
#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Robot/Sensors/RangeScanner.hpp"
#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
