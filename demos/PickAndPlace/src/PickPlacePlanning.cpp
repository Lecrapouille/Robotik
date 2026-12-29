// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PickPlacePlanning.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Planning/Observers.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"

//! A belief older than this says nothing about where the object is now: the
//! camera may be down since.
static constexpr double FRESH_BELIEF = 0.5;

// -----------------------------------------------------------------------------
//! (in object bin): above the footprint of the bin, not held. Height is
//! ignored: right after the release the object is still falling. Not observed
//! lately: unknown, not false.
static robotik::Truth isIn(robotik::CellContext const& p_context,
                           robotik::Args p_args)
{
    robotik::WorldObject const* object = p_context.beliefs.find(p_args[0]);
    bool const lost =
        object != nullptr &&
        robotik::heldObject(robotik::onlyRobot(p_context)) != p_args[0] &&
        (!observed(*object) ||
         (p_context.time - object->seen).value() > FRESH_BELIEF);
    return lost ? robotik::Truth::Unknown
                : robotik::observers::isInside(p_context, p_args);
}

// -----------------------------------------------------------------------------
void registerPlanning(robotik::PlanningDomain& p_domain)
{
    // --- State, from the beliefs only --------------------------------------
    p_domain.observe("seen", robotik::observers::isSeen);
    p_domain.observe("holding", robotik::observers::isHolding);
    p_domain.observe("hand_empty", robotik::observers::isHandEmpty);
    p_domain.observe("in", isIn);

    // --- Actions, as skills of PickPlaceScenario -----------------------------
    // detect needs no line: it runs the skill of the same name.
    p_domain.bind(
        "pick",
        { "Approach({0})", "Reach({0})", "Grasp({0})", "Approach({0})" });
    p_domain.bind("place", { "Transit({1})", "Approach({1})", "Release" });

    // --- What a person may ask in words (scenario pick_and_place_chat) -----
    // "Put the red cube in the bin" is the goal (in red_cube box); seen,
    // holding and hand_empty stay inner facts of the plan.
    p_domain.offer("in");
}
