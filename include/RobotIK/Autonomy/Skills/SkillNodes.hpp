// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file SkillNodes.hpp
//! Connects the decisions of a behavior tree to skills managed by the
//! scheduler.
//!
//! This is the only RobotIK header that includes BlackThorn. Include it to
//! write your own tree nodes (@ref robotik::Mission::factory) or to walk a tree
//! (@ref robotik::Mission::getDiagnostics); the rest of the API names the tree types only
//! (TreeTypes.hpp) and answers with @ref robotik::Status.
//!
//! The tree decides what to do; the node only asks the scheduler, so resources
//! and priorities stay checked (see doc/reference/glossary.md: "Behavior
//! tree").
//!
//! A name may hold keys of the blackboard (@c Detect(${object})): one tree
//! then serves every object.
//!
//! It also gives the condition nodes written as text
//! (`Condition: { name: "(approaching ${person})" }`), which read the beliefs
//! of the robot (Perception/BeliefQueries.hpp).
//!
//! @par Contract
//! - Promises: a node asks the scheduler for its skill and returns its state; a
//!   halted node cancels the skill. A condition node is checked when it is
//!   registered: a typo is an error before the run.
//! - Expects: the skill is registered in the scheduler.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Status.hpp"
#include "RobotIK/Common/Condition.hpp"

#include <functional>
#include <optional>
#include <span>
#include <string>

#include "BlackThorn/BlackThorn.hpp"

namespace robotik
{

class SkillScheduler;

// ----------------------------------------------------------------------------
//! Registers one BlackThorn action per skill of @p_scheduler, named after its
//! @ref SkillSpec::name.
//!
//! The tree chooses an action; the scheduler decides when it may run. This node
//! requests the skill and returns @c RUNNING while it waits or runs. It returns
//! @c SUCCESS after success. Failure, cancellation or replacement by another
//! skill returns @c FAILURE. Resetting the node cancels any unfinished run.
//!
//! Call it after every skill is added to the scheduler: a skill added later
//! has no node, nor a skill that serves every object and that nobody asked for
//! yet. The overload below makes them.
//!
//! @code
//! scheduler.add<PickSkill>({ .name = "Pick" });
//! registerSkills(factory, scheduler);
//! // A .bt.yaml can now use the action "Pick".
//! @endcode
//!
//! @param p_factory BlackThorn factory that receives the actions.
//! @param p_scheduler Scheduler running the skills. It must outlive the
//!   factory and the trees it builds.
// ----------------------------------------------------------------------------
void registerSkills(bt::NodeFactory& p_factory, SkillScheduler& p_scheduler);

// ----------------------------------------------------------------------------
//! Replaces each @c ${key} of a text by the value of the key.
//! @param p_text @c "Detect(${object})".
//! @param p_value Gives the value of a key, or nothing.
//! @return @c "Detect(red_cube)", or nothing when a key has no value.
// ----------------------------------------------------------------------------
[[nodiscard]] std::optional<std::string>
replaceKeys(std::string const& p_text,
            std::function<std::optional<std::string>(std::string const&)> const&
                p_value);

// ----------------------------------------------------------------------------
//! Registers the actions that a tree names, as they are written in it. The
//! skill of @c Detect(red_cube) is made now when a skill serves every object
//! (@ref SkillScheduler::obtain). For @c Detect(${object}), the node reads the
//! keys on the blackboard when it starts and requests the skill of that name;
//! the run then keeps this skill, also when a key changes.
//!
//! Why keys: a tree that names @c red_cube serves one cube. With keys, the
//! same tree serves every object that has these skills, and the arguments
//! come from the scenario, from a goal (@ref Recipe) or from a node that
//! chooses the object.
//!
//! The node returns @c FAILURE when a key has no value or when no skill has
//! this name, and writes why under @c "<text>.failure" on the blackboard.
//!
//! @code
//! std::vector<std::string> const texts{ "Detect(${object})", "Home" };
//! ROBOTIK_TRY(registerSkills(factory, scheduler, texts));
//! // A .bt.yaml can now use  Action: { name: "Detect(${object})" }
//! @endcode
//!
//! @param p_factory BlackThorn factory that receives the actions.
//! @param p_scheduler Scheduler running the skills; it outlives the trees.
//! @param p_texts The names, as written in the tree. One that is no skill is
//!   left out: it may be a node of the plugin.
//! @return An error naming a text with keys that fits no skill.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> registerSkills(bt::NodeFactory& p_factory,
                                          SkillScheduler& p_scheduler,
                                          std::span<std::string const> p_texts);

// ----------------------------------------------------------------------------
//! Register one condition node for each text, using the text as its name. Each
//! update checks the condition. The result is @c SUCCESS when true. A false or
//! unavailable result gives @c FAILURE.
//!
//! Why: with a @c ReactiveSequence, the condition is read again at each tick
//! and the branch stops (its skills are cancelled) as soon as it is false;
//! with a @c ReactiveSelector, the first branch whose condition holds runs.
//! This is how a tree says "greet a person who comes, unless an alarm
//! rings" without a state machine (doc/concepts/07-skills-and-behavior-trees.md,
//! "Reactive behaviors").
//!
//! A condition can use @c ${key} to read a text value from the tree shared
//! memory, called the blackboard. Replace it at every update. The condition
//! fails if the key is missing.
//!
//! @code
//! std::vector<std::string> const texts{ "(approaching ${person})" };
//! ROBOTIK_TRY(registerConditions(factory, texts,
//!                                beliefVocabulary(context),
//!                                [&] { return beliefMetrics(context); }));
//! // A .bt.yaml can now use  Condition: { name: "(approaching ${person})" }
//! @endcode
//!
//! @param p_factory BlackThorn factory that receives the conditions.
//! @param p_texts The conditions, as written in the tree.
//! @param p_vocabulary What they may name; give the beliefs only
//!   (@ref beliefVocabulary), never the truth.
//! @param p_metrics The metrics read at each tick (at least @c time).
//! @return An error naming the condition that does not compile.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void>
registerConditions(bt::NodeFactory& p_factory,
                   std::span<std::string const> p_texts,
                   ConditionVocabulary const& p_vocabulary,
                   std::function<Metrics()> p_metrics);

// ----------------------------------------------------------------------------
//! Converts a BlackThorn status into the RobotIK one.
//! @param p_status Status of a tree or a node; @c INVALID (not ticked yet)
//!   becomes @c IDLE.
//! @return The status of the same name.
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
