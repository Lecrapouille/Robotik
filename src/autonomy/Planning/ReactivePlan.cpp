// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// PA-BT (planner.method: pabt): the part of PlanExecutor that grows a tree
// backwards from the goal, in place of a search. Backchaining.hpp holds the
// tree as data; here it becomes a behavior tree.

#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "autonomy/Planning/Backchaining.hpp"
#include "autonomy/Planning/TreeText.hpp"

#include "RobotIK/Autonomy/Context.hpp"

#include <algorithm>

//! Most actions put under one condition: the ones that need the fewest
//! changes first.
static constexpr std::size_t MAX_ACHIEVERS = 16U;
//! Most actions in the whole tree.
static constexpr std::size_t MAX_ACTIONS = 512U;

namespace robotik
{

// -----------------------------------------------------------------------------
bool PlanExecutor::acting(std::size_t p_action) const
{
    return p_action < m_acting.size() && m_acting[p_action] != nullptr &&
           m_acting[p_action]->status() == bt::Status::RUNNING;
}

// -----------------------------------------------------------------------------
bool PlanExecutor::holds(Literal const& p_literal) const
{
    Truth const value = now(p_literal);
    return p_literal.positive ? value == Truth::True : value != Truth::False;
}

// -----------------------------------------------------------------------------
bt::Status PlanExecutor::condition(std::size_t p_condition)
{
    BackchainCondition const& condition = m_backchain.conditions[p_condition];
    // An action checks its start conditions when it starts. Its expected result
    // is checked when it ends. While it runs, its nodes keep the status of the
    // latest update. This follows the PDDL rule that an action is one complete
    // operation.
    if (acting(condition.action))
    {
        return bt::Status::SUCCESS;
    }
    if (std::ranges::any_of(condition.achievers,
                            [this](std::size_t p_action)
                            { return acting(p_action); }))
    {
        return bt::Status::FAILURE;
    }
    if (holds(condition.literal))
    {
        return bt::Status::SUCCESS;
    }
    m_failed.push_back(p_condition);
    return bt::Status::FAILURE;
}

// -----------------------------------------------------------------------------
bool PlanExecutor::grow()
{
    struct Candidate
    {
        GroundAction action;
        std::vector<Literal> preconditions;
        std::size_t missing = 0U;
    };
    DomainSchema const& schema = m_knowledge.getSchema();
    for (std::size_t const index : m_failed)
    {
        if (m_backchain.conditions[index].expanded)
        {
            continue;
        }
        m_backchain.conditions[index].expanded = true;
        Literal const literal = m_backchain.conditions[index].literal;
        std::vector<Literal> const above = ancestors(m_backchain, index);
        std::vector<Candidate> candidates;
        for (GroundAction& action : achievers(schema, m_typed, literal))
        {
            Candidate candidate{ std::move(action), {}, 0U };
            candidate.preconditions =
                groundPreconditions(schema, candidate.action);
            // A static condition that is false stays false; one that is being
            // made true above would go round in a circle.
            bool const useless = std::ranges::any_of(
                candidate.preconditions,
                [&](Literal const& p_precondition)
                {
                    bool const true_now = holds(p_precondition);
                    candidate.missing += true_now ? 0U : 1U;
                    return (!true_now &&
                            m_static.contains(p_precondition.atom.predicate)) ||
                           std::ranges::find(above, p_precondition) !=
                               above.end();
                });
            if (!useless)
            {
                candidates.push_back(std::move(candidate));
            }
        }
        std::ranges::stable_sort(candidates, {}, &Candidate::missing);
        candidates.resize(std::min(candidates.size(), MAX_ACHIEVERS));
        if (candidates.empty())
        {
            m_failure = "no action makes " + toString(literal) + " true";
            continue;
        }
        if (m_backchain.actions.size() + candidates.size() > MAX_ACTIONS)
        {
            m_failure =
                "the tree grown from the goal is too large (more than " +
                std::to_string(MAX_ACTIONS) + " actions)";
            return false;
        }
        for (Candidate& candidate : candidates)
        {
            (void)attach(m_backchain,
                         index,
                         std::move(candidate.action),
                         candidate.preconditions);
        }
        m_failure = toString(literal) + " is false: put " +
                    std::to_string(candidates.size()) + " action(s) under it";
        return true;
    }
    return false;
}

// -----------------------------------------------------------------------------
void PlanExecutor::compileBackchain(std::string p_cause)
{
    // The steps are the actions of the tree; the ones done stay done.
    for (std::size_t k = m_plan.size(); k < m_backchain.actions.size(); ++k)
    {
        GroundAction const& action = m_backchain.actions[k].action;
        m_plan.push_back({ action.name, m_knowledge.ids(action.args) });
    }
    m_steps.resize(m_plan.size(), StepStatus::Pending);
    m_order.assign(m_plan.size(), {});
    m_started.assign(m_plan.size(), false);
    m_start_times.assign(m_plan.size(), Seconds(0.0));

    // Keep a trace, as for a plan of the planner: when, why, what was seen.
    PlanningRecord record;
    record.time = m_now;
    record.cause = std::move(p_cause);
    record.observed = m_knowledge.observe(*m_context);
    record.result.status = PlanningResult::Status::Solved;
    record.result.steps = m_plan;
    m_history.push_back(std::move(record));

    TreeText text(m_factory);
    // Writes a condition, then under it the actions that make it true, each
    // one after its own conditions.
    auto const write = [&](auto const& p_self, std::size_t p_index) -> void
    {
        BackchainCondition const& condition = m_backchain.conditions[p_index];
        std::string const name = toString(condition.literal);
        auto const ask = [&, p_index]
        {
            text.leaf(name + "? #" + std::to_string(p_index + 1U),
                      [this, p_index] { return this->condition(p_index); });
        };
        if (condition.achievers.empty())
        {
            ask();
            return;
        }
        text.node("ReactiveSelector",
                  name,
                  [&]
                  {
                      ask();
                      for (std::size_t const k : condition.achievers)
                      {
                          text.node(
                              "ReactiveSequence",
                              title(k),
                              [&]
                              {
                                  for (std::size_t const need :
                                       m_backchain.actions[k].preconditions)
                                  {
                                      p_self(p_self, need);
                                  }
                                  text.call("Do " + title(k),
                                            "action_" + std::to_string(k),
                                            parameters(m_plan[k]));
                              });
                      }
                  });
    };

    // The main tree: every condition of the goal, one after the other.
    text.tree("BehaviorTree",
              [&]
              {
                  text.node("ReactiveSequence",
                            "Goal",
                            [&]
                            {
                                for (std::size_t const goal : m_backchain.goal)
                                {
                                    write(write, goal);
                                }
                            });
              });

    // An action has its own subtree: its skills, then the mark that it is
    // done.
    auto const work = [&](std::size_t k)
    {
        for (std::string const& node : nodes(m_plan[k]))
        {
            text.action(node);
        }
        text.leaf("Done " + title(k),
                  [this, k]
                  {
                      finish(k, StepStatus::Done);
                      return bt::Status::SUCCESS;
                  });
    };
    if (!m_plan.empty())
    {
        text.subtrees(
            [&]
            {
                for (std::size_t k = 0U; k < m_plan.size(); ++k)
                {
                    text.tree(
                        "action_" + std::to_string(k),
                        [&]
                        { text.node("Sequence", title(k), [&] { work(k); }); });
                }
            });
    }

    // Read the text as a tree, then find the node of each action: the state
    // of a step is the state of its node.
    build(text.get());
    m_acting.assign(m_plan.size(), nullptr);
    if (!m_tree)
    {
        return;
    }
    for (bt::Node const* node : m_tree->nodes())
    {
        for (std::size_t k = 0U; k < m_plan.size() && node != nullptr; ++k)
        {
            if (node->name == "Do " + title(k))
            {
                m_acting[k] = node;
            }
        }
    }
}

} // namespace robotik
