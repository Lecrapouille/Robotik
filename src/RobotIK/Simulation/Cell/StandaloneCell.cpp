// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Cell/StandaloneCell.hpp"

#include <exception>
#include <utility>

namespace robotik
{

// ----------------------------------------------------------------------------
StandaloneCell::StandaloneCell()
    : m_world(std::make_unique<compages::world::World>())
{
}

// ----------------------------------------------------------------------------
StandaloneCell::~StandaloneCell()
{
    // The cell refers to the world: it goes first.
    m_cell.reset();
}

// ----------------------------------------------------------------------------
Result<StandaloneCell> StandaloneCell::open(CellDesc p_desc, Seed p_seed)
{
    // A wrong description is a message, before anything is built.
    ROBOTIK_TRY(validate(p_desc));
    // A model file that cannot be loaded still throws in the backends: this
    // is the border where it becomes a message.
    try
    {
        StandaloneCell opened;
        opened.m_cell = std::make_unique<RoboticCell>(*opened.m_world,
                                                      std::move(p_desc));
        opened.m_cell->connect();
        opened.m_cell->reset(p_seed);
        return opened;
    }
    catch (std::exception const& error)
    {
        return failure(error.what());
    }
}

} // namespace robotik
