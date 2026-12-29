// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Inquiry.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"

#include <algorithm>
#include <span>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
void Inquiry::start(AgendaGoal const& p_goal, CellContext const& p_now)
{
    m_questions.clear();
    // The objects of what is not done yet: no question about the others.
    std::vector<PlanningObject> concerned;
    for (Literal const& literal : p_goal.goal.literals)
    {
        // A variable is nobody: the question is about the objects with a name.
        Goal const one{ { literal }, p_goal.goal.variables };
        if (m_knowledge.evaluate(one, p_now) == Truth::True)
        {
            continue;
        }
        for (std::string const& arg : literal.atom.args)
        {
            std::ranges::copy_if(
                m_knowledge.getObjects(),
                std::back_inserter(concerned),
                [name = lowerCase(arg)](PlanningObject const& p_object)
                { return p_object.name == name; });
        }
    }
    for (AskRule const& rule : m_domain.getAsked())
    {
        // The last argument is what the person tells. The first one tells
        // the question: one per object concerned.
        std::vector<std::string> types =
            m_knowledge.getSchema().predicates.at(rule.predicate).types;
        types.pop_back();
        std::size_t const count = types.empty() ? 1U : concerned.size();
        for (std::size_t first = 0U; first < count; ++first)
        {
            Question question{ &rule, {}, rule.predicate };
            for (std::string const& type : types)
            {
                std::span<PlanningObject const> objects(concerned);
                if (question.known.empty())
                {
                    objects = objects.subspan(first, 1U);
                }
                auto const fit = std::ranges::find_if(
                    objects,
                    [&](PlanningObject const& p_object)
                    {
                        return isA(m_knowledge.getSchema(),
                                   p_object.type,
                                   type) &&
                               std::ranges::find(question.known, p_object.id) ==
                                   question.known.end();
                    });
                if (fit == objects.end())
                {
                    break;
                }
                question.known.push_back(fit->id);
                question.key += " " + fit->id;
            }
            if (question.known.size() == types.size() &&
                std::ranges::find(p_goal.asked, question.key) ==
                    p_goal.asked.end() &&
                std::ranges::find(m_questions, question.key, &Question::key) ==
                    m_questions.end())
            {
                m_questions.push_back(std::move(question));
            }
        }
    }
}

// -----------------------------------------------------------------------------
std::optional<bool> Inquiry::search(CellContext const& p_now)
{
    while (!m_questions.empty())
    {
        if (!m_planner.isProbing())
        {
            Beliefs supposed = suppose(m_questions.front(), p_now.beliefs);
            m_planner.probe(CellContext{ .beliefs = supposed,
                                         .time = p_now.time,
                                         .dt = p_now.dt,
                                         .team = p_now.team,
                                         .devices = p_now.devices,
                                         .id = p_now.id,
                                         .time_of_day = p_now.time_of_day,
                                         .belief_frame = p_now.belief_frame });
        }
        std::optional<bool> const helps = m_planner.getProbe(p_now);
        if (!helps || *helps)
        {
            return helps;
        }
        m_questions.pop_front();
    }
    return false;
}

// -----------------------------------------------------------------------------
Beliefs Inquiry::suppose(Question const& p_question,
                         Beliefs const& p_beliefs) const
{
    AskRule const& rule = *p_question.rule;
    std::string const& type =
        m_knowledge.getSchema().predicates.at(rule.predicate).types.back();
    Beliefs supposed = p_beliefs;
    for (std::string const& answer :
         m_knowledge.ids(m_knowledge.getNames(type)))
    {
        std::vector<std::string> args = p_question.known;
        args.push_back(answer);
        supposed.suppose({ rule.predicate, args });
        if (rule.revise)
        {
            rule.revise(supposed, args);
        }
    }
    return supposed;
}

} // namespace robotik
