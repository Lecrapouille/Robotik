// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Resolution.hpp
//! Finds which objects a goal is about, or says what is missing to know it.
//!
//! A goal may describe its objects by what is true now (@ref
//! robotik::Goal::now): the cup that is on table2, on table1. Before a plan,
//! the description must become a name. This file does the reasoning alone: it
//! reads the beliefs and answers. What to do with the answer (work, ask, look,
//! give up) is the decision of the mission, or of your program.
//!
//! @par Contract
//! - Promises: it changes nothing, and asks nobody. The same goal and the same
//!   beliefs give the same answer.
//! - Expects: a goal that @ref robotik::Knowledge::complete accepted.
//! - Not real time: it runs when a goal starts, and allocates.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/Knowledge.hpp"
#include "RobotIK/Autonomy/Planning/Pddl.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! What the beliefs say of the objects of a goal.
//!
//! @code
//! robotik::Resolution const found = robotik::resolve(goal, knowledge, now);
//! if (found.outcome == robotik::Resolution::Outcome::Several)
//!     show("which one?", found.objects);   // "red_cup", "blue_cup"
//! @endcode
// ****************************************************************************
struct Resolution
{
    //! The four answers.
    enum class Outcome : std::uint8_t
    {
        Found,   //!< Each object has a name: the goal is ready for a plan.
        Several, //!< More than one object fits: only who gave the goal knows.
        Unknown, //!< Nothing is known to fit, and something may: look or ask.
        None,    //!< The robot knows that nothing fits.
    };

    Outcome outcome = Outcome::Found; //!< The answer.
    //! The goal with the objects found until now. Its description is gone when
    //! the outcome is @c Found.
    Goal goal{};
    //! The variable without an object yet. Empty when the goal has none to
    //! choose: its description is then a condition to start.
    std::optional<Parameter> variable{};
    //! What @ref variable may be, as entity ids: the objects that fit
    //! (@c Several), or that may fit (@c Unknown).
    std::vector<std::string> objects{};
    //! The facts that would settle an @c Unknown, as entity ids.
    std::vector<Atom> missing{};
};

// ----------------------------------------------------------------------------
//! Gives a name to each object that a goal describes, one after the other,
//! until one of them has no single answer.
//!
//! An object known to fit is taken although another one may fit too: the robot
//! does not search the whole house when it sees the cup.
//!
//! @param p_goal The goal.
//! @param p_knowledge What the robot can tell.
//! @param p_context Beliefs and time.
// ----------------------------------------------------------------------------
[[nodiscard]] Resolution resolve(Goal p_goal,
                                 Knowledge const& p_knowledge,
                                 CellContext const& p_context);

} // namespace robotik
