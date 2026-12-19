// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/StandaloneMission.hpp"

#include <stdexcept>

namespace robotik
{

// ----------------------------------------------------------------------------
StandaloneMission::StandaloneMission()
    : m_world(std::make_unique<compages::world::World>())
{
}

// ----------------------------------------------------------------------------
StandaloneMission::~StandaloneMission()
{
    // The cell refers to the world: it goes first.
    m_mission.reset();
}

// ----------------------------------------------------------------------------
Result<StandaloneMission> StandaloneMission::open(CellDesc p_desc,
                                                  SimulatedMissionSpec p_spec,
                                                  ScenarioLogic* p_logic,
                                                  ViewMaker const& p_view)
{
    // A wrong description is a message, before anything is built.
    ROBOTIK_TRY(validate(p_desc, p_spec));
    // A model file that cannot be loaded still throws in the backends.
    try
    {
        StandaloneMission opened;
        if (p_view)
        {
            opened.m_view = p_view(*opened.m_world);
        }
        opened.m_mission = std::make_unique<SimulatedMission>(*opened.m_world,
                                                              std::move(p_desc),
                                                              std::move(p_spec),
                                                              opened.m_view.get(),
                                                              p_logic);
        if (opened.m_view)
        {
            opened.m_view->start(opened.m_mission->cell().worldFrame(), ViewFraming{});
        }
        return opened;
    }
    catch (std::exception const& error)
    {
        return failure(error.what());
    }
}

} // namespace robotik
