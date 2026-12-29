// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file WorldFacts.hpp
//! What the description of an object says without a sensor: its color and
//! whether it is bigger than another one. Private to @ref robotik::Knowledge.
//!
//! The world file gives the color and the size of a box. A person says "the red
//! one", and a domain may want (red ?c). Without this file, an engineer writes
//! one fact per object and per color, and forgets one.
//!
//! @par Contract
//! - Promises: a value that the description does not give is unknown, never
//!   false: a mug drawn from a mesh has no color here.
//! - Limits: a color has one name. The limits between two names are those of
//!   @c colorName: a turquoise box is blue.
//! - Not real time: it runs at the decisions of the mission.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/Knowledge.hpp"

#include <array>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace robotik
{

// ----------------------------------------------------------------------------
//! @param p_rgb Red, green, blue in [0, 1].
//! @return @c red, @c orange, @c yellow, @c green, @c blue, @c purple,
//!   @c pink, @c brown, @c black, @c white or @c gray.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string_view colorName(std::array<double, 3> const& p_rgb);

// ****************************************************************************
//! The facts that the descriptions of the entities give.
//!
//! @code
//! WorldFacts const facts(entities);
//! facts.read({ "red", { "red_brick" } });   // Truth::True
//! @endcode
// ****************************************************************************
class WorldFacts
{
public:

    //! @param p_entities The entities of the world.
    explicit WorldFacts(std::span<PlanningEntity const> p_entities);

    //! @return True for a word that this file can answer: a color with one
    //!   argument, @c bigger with two.
    [[nodiscard]] static bool isWord(std::string_view p_predicate,
                                     std::size_t p_arguments);

    //! @param p_atom A predicate of @ref isWord and names in lower case.
    [[nodiscard]] Truth read(Atom const& p_atom) const;

private:

    //! What is known of one entity.
    struct Thing
    {
        std::string_view color{}; //!< Empty: not known.
        std::optional<double> volume{};
    };

    //! @return The entity with this name, or null.
    [[nodiscard]] Thing const* find(std::string const& p_name) const;

    std::map<std::string, Thing> m_things; //!< By name in lower case.
};

} // namespace robotik
