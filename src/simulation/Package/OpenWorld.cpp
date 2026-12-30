// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"
#include "runtime/Common/Text.hpp"

#include <stdexcept>
#include <utility>

#include "Compages/World/World.hpp"

namespace robotik
{

// ****************************************************************************
//! A scenario logic that is only its setup function.
// ****************************************************************************
class SetupLogic final: public ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_setup Called with the mission, before the physics is built.
    explicit SetupLogic(std::function<void(Mission&)> p_setup)
        : m_setup(std::move(p_setup))
    {
    }

    // -----------------------------------------------------------------------------
    //! Calls the function.
    void setup(Mission& p_mission) override
    {
        m_setup(p_mission);
    }

private:

    //! The function of the program.
    std::function<void(Mission&)> m_setup;
};

// ----------------------------------------------------------------------------
Result<std::unique_ptr<Simulation>>
Simulation::openRobot(std::string_view p_robot)
{
    // A robot of a pack has its posture and its devices.
    std::string const id(p_robot);
    std::string entity = "use: " + jsonText(id);
    if (!AssetResolver::standard().resolveRobot(id))
    {
        // A model alone has joints only. One group for all of them: without an
        // actuator the robot would have no Stop, and two skills could move the
        // same joint.
        entity = "type: robot, model: " + jsonText(id) +
                 ", actuators: { joints: { type: joint_group } }";
    }
    ROBOTIK_TRY_LET(world,
                    parseWorld("entities: [{ id: robot, " + entity + " }]"));
    return openWorld(std::move(world));
}

// -----------------------------------------------------------------------------
Result<std::unique_ptr<Simulation>>
Simulation::openWorld(std::filesystem::path const& p_path,
                      MissionSpec p_spec,
                      std::function<void(Mission&)> p_setup)
{
    ROBOTIK_TRY_LET(cell, loadWorld(p_path, AssetResolver::standard()));
    return openWorld(std::move(cell), std::move(p_spec), std::move(p_setup));
}

// -----------------------------------------------------------------------------
Result<std::unique_ptr<Simulation>>
Simulation::openWorld(CellDesc p_desc,
                      MissionSpec p_spec,
                      std::function<void(Mission&)> p_setup)
{
    Scenario scenario;
    scenario.cell = std::move(p_desc);
    scenario.mission = std::move(p_spec);
    std::unique_ptr<ScenarioLogic> logic;
    if (p_setup)
    {
        logic = std::make_unique<SetupLogic>(std::move(p_setup));
    }
    // The logic lives as long as the simulation: the skills it added may use
    // what the function captured.
    ROBOTIK_TRY_LET(simulation, open(std::move(scenario), logic.get()));
    simulation->m_owned_logic = std::move(logic);
    return std::move(simulation);
}

} // namespace robotik
