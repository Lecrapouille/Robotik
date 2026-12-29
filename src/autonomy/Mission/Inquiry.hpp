// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Inquiry.hpp
//! Finds the question whose answer would let the robot reach a goal: where the
//! rules meet the words. Private to the mission.
//!
//! The planner searched everything and found no plan. A piece of knowledge may
//! be missing, and a person may have it (@ref robotik::PlanningDomain::ask).
//! Before it disturbs somebody, the robot supposes every answer in a copy of
//! its beliefs and plans again: when there is still no plan, no answer helps
//! and nothing is asked.
//!
//! @code
//! no plan for (tidy giraffe)
//!   -> what may be told about the giraffe?  (belongs giraffe ?)
//!   -> suppose (belongs giraffe brick_box) and (belongs giraffe animal_box)
//!   -> a plan now?  yes: "Where does the giraffe go?"   no: next question
//! @endcode
//!
//! @par Contract
//! - Promises: the beliefs of the robot do not change; one search per
//!   question.
//! - Expects: the planner failed for this goal and still holds it.
//! - Not real time: it runs at the decisions of the mission, and allocates.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "RobotIK/Mission/Agenda.hpp"

#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! The questions about one goal, examined one after the other.
// ****************************************************************************
class Inquiry
{
public:

    //! A question the robot could ask.
    struct Question
    {
        AskRule const* rule = nullptr;    //!< What a person may tell.
        std::vector<std::string> known{}; //!< Arguments known, as entity ids.
        std::string key{};                //!< "expected espresso".
    };

    // -------------------------------------------------------------------------
    //! @param p_domain What a person may tell; it outlives this object.
    //! @param p_planner Searches with the supposed beliefs; it outlives this
    //!   object.
    // -------------------------------------------------------------------------
    Inquiry(PlanningDomain const& p_domain, PlanExecutor& p_planner)
        : m_domain(p_domain),
          m_knowledge(p_planner.getKnowledge()),
          m_planner(p_planner)
    {
    }

    // -------------------------------------------------------------------------
    //! Lists the questions about the objects of a goal, those asked already
    //! left out.
    // -------------------------------------------------------------------------
    void start(AgendaGoal const& p_goal, CellContext const& p_now);

    // -------------------------------------------------------------------------
    //! Examines the questions in order. Call it at each decision until it
    //! answers.
    //! @return True when @ref getQuestion is worth asking, false when no
    //!   question is left, nothing while the planner searches.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<bool> search(CellContext const& p_now);

    //! @return The question found by @ref search.
    [[nodiscard]] Question const& getQuestion() const
    {
        return m_questions.front();
    }

private:

    //! The beliefs of the robot if every answer to a question came: one search
    //! in place of one per answer. When even that gives no plan, no answer
    //! alone does.
    [[nodiscard]] Beliefs suppose(Question const& p_question,
                                  Beliefs const& p_beliefs) const;

    PlanningDomain const& m_domain;
    Knowledge const& m_knowledge;
    PlanExecutor& m_planner;
    std::deque<Question> m_questions; //!< Not examined yet.
};

} // namespace robotik
