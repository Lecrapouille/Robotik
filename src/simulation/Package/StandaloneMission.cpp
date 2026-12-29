// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/StandaloneMission.hpp"

#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"
#include "runtime/Common/Text.hpp"

#include <stdexcept>
#include <utility>

namespace robotik
{

// ****************************************************************************
//! A scenario logic that is only its setup function.
// ****************************************************************************
class SetupLogic final: public ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    explicit SetupLogic(std::function<void(SimulatedMission&)> p_setup)
        : m_setup(std::move(p_setup))
    {
    }

    // -----------------------------------------------------------------------------
    void setup(SimulatedMission& p_mission) override
    {
        m_setup(p_mission);
    }

private:

    std::function<void(SimulatedMission&)> m_setup;
};

// ----------------------------------------------------------------------------
StandaloneMission::StandaloneMission()
    : m_world(std::make_unique<compages::world::World>())
{
}

// ----------------------------------------------------------------------------
StandaloneMission::~StandaloneMission()
{
    // The mission refers to its logic and to the world: it goes first.
    m_mission.reset();
}

// ----------------------------------------------------------------------------
Result<StandaloneMission> StandaloneMission::openRobot(std::string_view p_robot)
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
    return open(std::move(world));
}

// -----------------------------------------------------------------------------
Result<StandaloneMission>
StandaloneMission::openWorld(std::filesystem::path const& p_path,
                             SimulatedMissionSpec p_spec,
                             std::function<void(SimulatedMission&)> p_setup)
{
    ROBOTIK_TRY_LET(cell, loadWorld(p_path, AssetResolver::standard()));
    if (!p_setup)
    {
        return open(std::move(cell), std::move(p_spec));
    }
    return open(std::move(cell), std::move(p_spec), std::move(p_setup));
}

// -----------------------------------------------------------------------------
Result<StandaloneMission> StandaloneMission::open(CellDesc p_desc,
                                                  SimulatedMissionSpec p_spec,
                                                  ScenarioLogic* p_logic)
{
    // A wrong description is a message, before anything is built.
    ROBOTIK_TRY(validate(p_desc, p_spec));
    // A model file that cannot be loaded still throws in the backends.
    try
    {
        StandaloneMission opened;
        opened.m_mission = std::make_unique<SimulatedMission>(
            *opened.m_world, std::move(p_desc), std::move(p_spec), p_logic);
        return opened;
    }
    catch (std::exception const& error)
    {
        return failure(error.what());
    }
}

// ----------------------------------------------------------------------------
Result<StandaloneMission>
StandaloneMission::open(CellDesc p_desc,
                        SimulatedMissionSpec p_spec,
                        std::function<void(SimulatedMission&)> p_setup)
{
    auto logic = std::make_unique<SetupLogic>(std::move(p_setup));
    Result<StandaloneMission> opened =
        open(std::move(p_desc), std::move(p_spec), logic.get());
    if (opened)
    {
        opened.value().m_logic = std::move(logic);
    }
    return opened;
}

} // namespace robotik
