// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PickPlacePlanning.hpp"

#include "PickPlaceSkills.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Autonomy/Context.hpp"

#include <cmath>

//! A belief older than this says nothing about where the object is now: the
//! camera may be down since.
static constexpr double FRESH_BELIEF = 0.5;

// -----------------------------------------------------------------------------
void registerPlanning(robotik::PlanningDomain& p_domain)
{
    using robotik::Args;
    using robotik::CellContext;
    using robotik::Truth;

    // --- State, from the beliefs only --------------------------------------
    p_domain.observe("seen",
                     [](CellContext const& p_context, Args p_args)
                     {
                         robotik::WorldObject const* object =
                             p_context.beliefs.find(p_args[0]);
                         return robotik::truth(object != nullptr &&
                                               observed(*object));
                     });
    p_domain.observe("holding",
                     [](CellContext const& p_context, Args p_args)
                     {
                         return robotik::truth(
                             robotik::heldObject(robotik::onlyRobot(p_context)) == p_args[0]);
                     });
    p_domain.observe("hand_empty",
                     [](CellContext const& p_context, Args)
                     {
                         robotik::VacuumGripper const* gripper =
                             robotik::findGripper(robotik::onlyRobot(p_context), {});
                         if (gripper == nullptr)
                         {
                             return Truth::Unknown;
                         }
                         // The vacuum, not the label: a cup holding an
                         // object nobody named is not empty.
                         return robotik::truth(!gripper->isHolding());
                     });
    // Inside the footprint of the bin, not held. Height is ignored: right
    // after the release the object is still falling. Not observed lately:
    // unknown, not false.
    p_domain.observe(
        "in",
        [](CellContext const& p_context, Args p_args)
        {
            robotik::WorldObject const* object =
                p_context.beliefs.find(p_args[0]);
            robotik::WorldObject const* bin =
                p_context.beliefs.find(p_args[1]);
            if (object == nullptr || bin == nullptr)
            {
                return Truth::Unknown;
            }
            if (robotik::heldObject(robotik::onlyRobot(p_context)) == p_args[0])
            {
                return Truth::False;
            }
            if (!observed(*object) ||
                (p_context.time - object->seen).value() > FRESH_BELIEF)
            {
                return Truth::Unknown;
            }
            bool const inside = std::abs(object->position.x - bin->position.x) <
                                    0.5 * bin->size.x &&
                                std::abs(object->position.y - bin->position.y) <
                                    0.5 * bin->size.y;
            return robotik::truth(inside);
        });

    // --- Actions, as skills of PickPlaceLogic -----------------------------
    p_domain.bind("detect", { "Detect({0})" });
    p_domain.bind(
        "pick",
        { "Approach({0})", "Reach({0})", "Grasp({0})", "Approach({0})" });
    p_domain.bind("place", { "Transit({1})", "Approach({1})", "Release" });

    // --- What a person may ask in words (scenario pick_and_place_chat) -----
    // "Put the red cube in the bin" is the goal (in red_cube box); seen,
    // holding and hand_empty stay inner facts of the plan.
    p_domain.offer("in");
}
