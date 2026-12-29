// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "WorldFacts.hpp"

#include <algorithm>
#include <cmath>

namespace robotik
{

static constexpr std::array<std::string_view, 11> COLORS{
    "red",  "orange", "yellow", "green", "blue", "purple",
    "pink", "brown",  "black",  "white", "gray"
};
static constexpr std::string_view BIGGER = "bigger";

// -----------------------------------------------------------------------------
std::string_view colorName(std::array<double, 3> const& p_rgb)
{
    auto const [red, green, blue] = p_rgb;
    double const most = std::max({ red, green, blue });
    double const range = most - std::min({ red, green, blue });
    if (most < 0.15)
    {
        return "black";
    }
    if (range < 0.15 * most)
    {
        return most > 0.85 ? "white" : "gray";
    }
    // The hue, an angle on the color wheel: 0 red, 120 green, 240 blue.
    double const sector = most == red     ? (green - blue) / range
                          : most == green ? 2.0 + (blue - red) / range
                                          : 4.0 + (red - green) / range;
    double const hue = std::fmod(60.0 * sector + 360.0, 360.0);
    if (hue < 15.0 || hue >= 345.0)
    {
        return "red";
    }
    if (hue < 45.0)
    {
        return most < 0.65 ? "brown" : "orange";
    }
    return hue < 70.0    ? "yellow"
           : hue < 165.0 ? "green"
           : hue < 260.0 ? "blue"
           : hue < 300.0 ? "purple"
                         : "pink";
}

// -----------------------------------------------------------------------------
WorldFacts::WorldFacts(std::span<PlanningEntity const> p_entities)
{
    for (PlanningEntity const& entity : p_entities)
    {
        Thing& thing = m_things[lowerCase(entity.id)];
        thing.color = entity.color ? colorName(*entity.color) : "";
        if (entity.size)
        {
            thing.volume = entity.size->x.value() * entity.size->y.value() *
                           entity.size->z.value();
        }
    }
}

// -----------------------------------------------------------------------------
bool WorldFacts::isWord(std::string_view p_predicate, std::size_t p_arguments)
{
    return p_predicate == BIGGER
               ? p_arguments == 2U
               : p_arguments == 1U &&
                     std::ranges::find(COLORS, p_predicate) != COLORS.end();
}

// -----------------------------------------------------------------------------
WorldFacts::Thing const* WorldFacts::find(std::string const& p_name) const
{
    auto const found = m_things.find(p_name);
    return found == m_things.end() ? nullptr : &found->second;
}

// -----------------------------------------------------------------------------
Truth WorldFacts::read(Atom const& p_atom) const
{
    Thing const* const thing = find(p_atom.args.front());
    if (p_atom.predicate == BIGGER)
    {
        Thing const* const other = find(p_atom.args.back());
        return thing != nullptr && other != nullptr && thing->volume &&
                       other->volume
                   ? truth(*thing->volume > *other->volume)
                   : Truth::Unknown;
    }
    return thing == nullptr || thing->color.empty()
               ? Truth::Unknown
               : truth(thing->color == p_atom.predicate);
}

} // namespace robotik
