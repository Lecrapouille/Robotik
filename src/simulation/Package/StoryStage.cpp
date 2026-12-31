// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "StoryStage.hpp"

#include "RobotIK/Simulation/Scene/Components/Objects.hpp"

#include <algorithm>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace robotik
{

// -----------------------------------------------------------------------------
//! Where @c move_object puts its object: an entity, or the numbers of a point.
static Result<std::variant<std::string, std::vector<double>>>
moveTarget(ConfigNode const& p_to)
{
    if (p_to.isScalar())
    {
        return std::variant<std::string, std::vector<double>>(p_to.scalar());
    }
    std::vector<double> numbers;
    for (ConfigNode const& item : p_to.items())
    {
        std::optional<double> const number = item.asNumber();
        if (!number)
        {
            return failure("move_object: 'to' is an entity, [x, y] or "
                           "[x, y, z]");
        }
        numbers.push_back(*number);
    }
    if (numbers.size() != 2U && numbers.size() != 3U)
    {
        return failure("move_object: 'to' is an entity, [x, y] or [x, y, z]");
    }
    return std::variant<std::string, std::vector<double>>(std::move(numbers));
}

// -----------------------------------------------------------------------------
CustomStoryAction moveObject(SimulatedCell& p_cell)
{
    auto isProp = [&p_cell](std::string const& p_id)
    {
        auto const& entities = p_cell.desc().entities;
        auto const found = std::ranges::find(entities, p_id, &EntityDesc::id);
        return found != entities.end() && found->type == EntityDesc::Type::Prop;
    };
    return { .keyword = "move_object",
             .check = [&p_cell,
                       isProp](ConfigNode const& p_options) -> Result<void>
             {
                 std::string object;
                 ROBOTIK_TRY(p_options.read("move_object",
                                            { { "object", object }, "to" }));
                 if (!isProp(object))
                 {
                     return failure("move_object: '" + object +
                                    "' is not an object of the world");
                 }
                 ROBOTIK_TRY_LET(to, moveTarget(p_options.at("to")));
                 if (auto const* const entity = std::get_if<std::string>(&to);
                     entity != nullptr && !p_cell.entity(*entity))
                 {
                     return failure("move_object: 'to': no entity '" + *entity +
                                    "'");
                 }
                 return success();
             },
             .play =
                 [&p_cell](CustomStoryAction::Step const& p_step)
             {
                 compages::world::Entity object =
                     p_cell.entity(p_step.options.text("object"));
                 auto const to = require(moveTarget(p_step.options.at("to")));
                 auto at = object.position();
                 if (auto const* const entity = std::get_if<std::string>(&to))
                 {
                     Vector3 const place = p_cell.requirePose(*entity).position;
                     at.x = static_cast<float>(place.x);
                     at.y = static_cast<float>(place.y);
                 }
                 else
                 {
                     auto const& numbers = std::get<std::vector<double>>(to);
                     at.x = static_cast<float>(numbers[0]);
                     at.y = static_cast<float>(numbers[1]);
                     at.z = numbers.size() == 3U
                                ? static_cast<float>(numbers[2])
                                : at.z;
                 }
                 object.position(at);
                 return StoryOutcome::Done;
             } };
}

} // namespace robotik
