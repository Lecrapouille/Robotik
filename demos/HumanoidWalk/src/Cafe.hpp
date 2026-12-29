// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file
//! The LimX serves cups: it walks straight between known stops and carries
//! one cup on a tray that the simulation moves with the pelvis.
//! @par Contract
//! Setup registers the skills, the observers and the bindings of the PDDL
//! domain (scenarios/cafe.domain.pddl) for one robot. The skills read the
//! estimated base and the beliefs only; simulate() alone moves the tray and
//! the cups (it reads the true pelvis). A stop is an entity of the world of
//! @c kind: place, a cup an entity of @c kind: cup.
// ****************************************************************************

#pragma once

#include "../../common/LimxWalk.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Simulation/Package/ScenarioHooks.hpp"

#include <string>
#include <string_view>
#include <vector>

// ****************************************************************************
//! Service of cups by a humanoid without hands, for the PDDL planner.
//!
//! Why: the demo tests a mission (plan, skills, verified effects) on top of a
//! learned walk. The grasp is abstract: a transfer asks the simulation to
//! move the cup, then waits until the beliefs show it on the tray or on the
//! table. No hand, no contact force (see the README of the plugin).
//!
//! How: one @c WalkTo(stop) per stop (turn, advance, face the surface), one
//! @c PickUp(cup, stop) and one @c Place(cup, stop) per cup and surface.
//! Every skill drives the shared WalkDrive, so the robot keeps its balance
//! during a transfer; balance() drives it with zero speed between actions.
//!
//! Limits: straight paths, no obstacle, one drop point per surface.
//!
//! @code
//! m_cafe.setup(p_mission, describe, *m_drive);   // WalkScenario::setup
//! m_cafe.balance(p_context, p_dt);               // WalkScenario::act
//! m_cafe.simulate(p_cell);                       // WalkScenario::simulate
//! @endcode
// ****************************************************************************
class Cafe
{
public:

    //! A place of the world where the robot stops, and where it puts a cup.
    struct Stop
    {
        std::string name;
        //! Pelvis position of the robot at the stop (world frame, m).
        robotik::Vector3 position;
        //! Yaw to face the surface (rad).
        double heading;
        //! Centre of a cup put on the surface (world frame, m).
        robotik::Vector3 surface;
        bool visited = false;
    };

    // -------------------------------------------------------------------------
    //! Registers the skills (with @p p_spec priority and resources), the
    //! observers and the bindings. Each cup named in parameters.cup_looks
    //! gets the URDF of that model id as look, hung on its prop.
    // -------------------------------------------------------------------------
    void setup(robotik::SimulatedMission& p_mission,
               robotik::SkillSpec p_spec,
               WalkDrive& p_drive);
    //! Keeps the policy running with zero speed when no skill drove it.
    void balance(robotik::RobotContext& p_context, robotik::Seconds p_dt);
    //! Moves the tray with the pelvis, and the cup carried or released.
    void simulate(robotik::RoboticCell& p_cell);
    //! Counts the cups that the camera named in each new picture.
    void observe(robotik::SimulatedMission const& p_mission);
    //! Starts a new episode: no visit, empty tray, no fault.
    void reset();
    //! navigation.arrival_error (m), navigation.heading_error (rad): largest
    //! errors at a successful arrival; navigation.visited: stops served
    //! (not the station); navigation.fault: 1 after a fall or a lost IMU;
    //! vision.cup_sightings: cups the camera named, one per cup and picture.
    void measure(robotik::Metrics& p_metrics) const;

    //! Set by Stand when the initial posture has settled.
    bool ready = false;

private:

    void readLayout(robotik::SimulatedMission& p_mission);
    void addSkills(robotik::SimulatedMission& p_mission, robotik::SkillSpec p_spec);
    void dressCups(robotik::SimulatedMission& p_mission);
    void addPlanning(robotik::SimulatedMission& p_mission);
    void addSearch(robotik::SimulatedMission& p_mission);

    class WalkTo;
    class Transfer;
    class Inspect;
    class Watch;

    void drive(robotik::RobotContext& p_context, robotik::Seconds p_dt);
    [[nodiscard]] bool hasFault() const noexcept
    {
        return m_state != WalkDrive::State::Running;
    }
    [[nodiscard]] robotik::WorldObject const*
    getCarriedCup(robotik::RobotContext const& p_context) const;
    //! The belief about a cup that the planner and the skills may use: an
    //! observed one, or the layout before the first step for a cup that
    //! the camera does not have to find.
    [[nodiscard]] robotik::WorldObject const*
    findCup(robotik::CellContext const& p_context,
            std::string_view p_name) const;
    //! Is the cup on the tray? The geometry of its belief for a cup of the
    //! truth; what the robot did for a cup seen by the camera (the tray has
    //! no sensor: it knows what it took, as a vacuum cup knows its label).
    [[nodiscard]] robotik::Truth holds(robotik::CellContext const& p_context,
                                       std::string_view p_cup) const;
    //! True when the head camera, not the simulator, finds the cup.
    [[nodiscard]] bool isSensed(std::string_view p_cup) const;
    //! Adds the eyes for the cups seen by the camera: YOLOX finds a cup, its
    //! colour names it, the depth places it.
    void addEyes(robotik::SimulatedMission& p_mission);
    //! Adds the story action move_cup: a person moves a cup to a surface,
    //! or takes it away.
    void addMoves(robotik::SimulatedMission& p_mission);
    //! @return The stop, or null: it is not a place where the robot stops.
    [[nodiscard]] Stop* findStop(std::string_view p_name);
    //! @return A stop that may hold a cup: any but the station; or null.
    [[nodiscard]] Stop const* findSurface(std::string_view p_name);
    [[nodiscard]] Stop const& requireStop(std::string_view p_name) const;

    WalkDrive* m_drive = nullptr;
    robotik::PlanarVelocity m_command{};
    WalkDrive::State m_state = WalkDrive::State::Running;
    //! True when a skill drove the robot during this step.
    bool m_driven = false;

    //! Built once at setup: the skills keep references to the stops.
    std::vector<Stop> m_stops;
    std::vector<std::string> m_cups;
    //! The cups found by the head camera (perception: sensed).
    std::vector<std::string> m_sensed;

    // Requests of the skills to the simulation.
    //! Cup on the tray (empty: none).
    std::string_view m_carry;
    //! Index of the carried cup in the beliefs.
    std::size_t m_slot = 0;
    //! Cup put down this step, and where.
    std::string_view m_release;
    Stop const* m_drop = nullptr;
    //! Cups a person moved this step (story), and where (world frame).
    struct Move
    {
        std::string_view cup;
        robotik::Vector3 to;
    };
    std::vector<Move> m_moves;

    double m_max_error = 0.0;
    double m_max_heading = 0.0;
    //! Cups named by the camera, and the time of the last picture counted.
    double m_sightings = 0.0;
    robotik::Seconds m_counted{ -1.0 };
};
