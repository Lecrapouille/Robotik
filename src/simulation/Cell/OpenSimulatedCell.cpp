// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Cell/SimulatedCell.hpp"

#include <exception>
#include <utility>

#include "Compages/World/World.hpp"

namespace robotik
{

// ----------------------------------------------------------------------------
Result<std::unique_ptr<SimulatedCell>> SimulatedCell::open(CellDesc p_desc,
                                                           Seed p_seed)
{
    // A wrong description is a message, before anything is built.
    ROBOTIK_TRY(validate(p_desc));
    // A model file that cannot be loaded still throws in the backends: this
    // is the border where it becomes a message.
    try
    {
        auto world = std::make_unique<compages::world::World>();
        auto cell = std::make_unique<SimulatedCell>(*world, std::move(p_desc));
        cell->m_owned_world = std::move(world);
        ROBOTIK_TRY(cell->activate());
        cell->reset(p_seed);
        return cell;
    }
    catch (std::exception const& error)
    {
        return failure(error.what());
    }
}

} // namespace robotik
