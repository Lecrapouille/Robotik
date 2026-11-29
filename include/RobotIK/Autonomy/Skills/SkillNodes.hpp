// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file SkillNodes.hpp
/// Behavior tree nodes that run a skill through the scheduler.
///
/// This is the only RobotIK header that includes BlackThorn. Include it to
/// write your own tree nodes (@ref robotik::Mission::factory) or to walk a tree
/// (@ref robotik::Mission::tree); the rest of the API names the tree types only
/// (TreeTypes.hpp) and answers with @ref robotik::Status.
///
/// The tree decides what to do; the node only asks the scheduler, so resources
/// and priorities stay checked (see doc/reference/glossary.md: "Behavior
/// tree").
///
/// It also gives the condition nodes written as text
/// (`Condition: { name: "(approaching ${person})" }`), which read the beliefs
/// of the robot (Perception/BeliefQueries.hpp).
///
/// @par Contract
/// - Promises: a node asks the scheduler for its skill and returns its state; a
///   halted node cancels the skill. A condition node is checked when it is
///   registered: a typo is an error before the run.
/// - Expects: the skill is registered in the scheduler.
#pragma once

#include "RobotIK/Autonomy/Status.hpp"
#include "RobotIK/Common/Condition.hpp"

#include <span>
#include <string>

#include "BlackThorn/BlackThorn.hpp"

namespace robotik
{

class SkillScheduler;

// ----------------------------------------------------------------------------
/// Registers one BlackThorn action per skill of @p_scheduler, named after its
/// @ref SkillSpec::name.
///
/// The tree decides what should be done, the scheduler what can be done: a
/// tick requests the skill and reports @c RUNNING while it waits or runs,
/// @c SUCCESS once it succeeded, @c FAILURE if it failed, was preempted or
/// cancelled. Resetting the node cancels a run still in progress.
///
/// Call it after every skill is added to the scheduler: a skill added later
/// has no node.
///
/// @code
/// scheduler.add<PickSkill>({ .name = "Pick" });
/// registerSkills(factory, scheduler);
/// // A .bt.yaml can now use the action "Pick".
/// @endcode
///
/// @param p_factory BlackThorn factory that receives the actions.
/// @param p_scheduler Scheduler running the skills. It must outlive the
///   factory and the trees it builds.
// ----------------------------------------------------------------------------
void registerSkills(bt::NodeFactory& p_factory, SkillScheduler& p_scheduler);

// ----------------------------------------------------------------------------
/// Registers one BlackThorn condition per text, named after the text: the
/// node evaluates the condition at each tick and answers @c SUCCESS when it
/// holds, @c FAILURE when it does not or cannot be measured.
///
/// Why: with a @c ReactiveSequence, the condition is read again at each tick
/// and the branch stops (its skills are cancelled) as soon as it is false;
/// with a @c ReactiveSelector, the first branch whose condition holds runs.
/// This is how a tree says "greet a person who comes, unless an alarm
/// rings" without a state machine (doc/concepts/04-skills-and-behavior-trees.md,
/// "Reactive behaviors").
///
/// A text may name a key of the blackboard as @c ${key}: the node replaces
/// it by the string value of the key at each tick (a node that chooses the
/// person writes @c person), and fails while the key is missing.
///
/// @code
/// std::vector<std::string> const texts{ "(approaching ${person})" };
/// ROBOTIK_TRY(registerConditions(factory, texts,
///                                beliefVocabulary(context),
///                                [&] { return beliefMetrics(context); }));
/// // A .bt.yaml can now use  Condition: { name: "(approaching ${person})" }
/// @endcode
///
/// @param p_factory BlackThorn factory that receives the conditions.
/// @param p_texts The conditions, as written in the tree.
/// @param p_vocabulary What they may name; give the beliefs only
///   (@ref beliefVocabulary), never the truth.
/// @param p_metrics The metrics read at each tick (at least @c time).
/// @return An error naming the condition that does not compile.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void>
registerConditions(bt::NodeFactory& p_factory,
                   std::span<std::string const> p_texts,
                   ConditionVocabulary const& p_vocabulary,
                   std::function<Metrics()> p_metrics);

// ----------------------------------------------------------------------------
/// Converts a BlackThorn status into the RobotIK one.
/// @param p_status Status of a tree or a node; @c INVALID (not ticked yet)
///   becomes @c IDLE.
/// @return The status of the same name.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Status toStatus(bt::Status p_status)
{
    switch (p_status)
    {
        case bt::Status::RUNNING:
            return Status::RUNNING;
        case bt::Status::SUCCESS:
            return Status::SUCCESS;
        case bt::Status::FAILURE:
            return Status::FAILURE;
        case bt::Status::INVALID:
            break;
    }
    return Status::IDLE;
}

} // namespace robotik
