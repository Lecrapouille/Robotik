// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file EpisodeLog.hpp
//! Saves the results and settings of learning runs (episodes), so they can be
//! compared or repeated.
//!
//! Why: reinforcement learning plays thousands of episodes with random
//! starts. A return that changed after a commit means nothing unless you
//! know which seed, policy, spaces and RobotIK version gave it. The log
//! keeps these, so a bad episode can be played again alone, and two logs of
//! the same seeds tell whether a change of the code altered the results.
//!
//! When: once, after a batch of episodes (a training, a benchmark, a CI
//! job). Not inside the loop of the environment: it writes a file.
//!
//! @par Contract
//! - Promises: enough to replay each episode: its seed and what produced it;
//!   the RobotIK version and commit are added by @ref writeEpisodeLog.
//! - Expects: the episodes come from the environment the log describes.
//! - Errors: a stream error is left in the state of the stream.
//! - Limits: RobotIK has no reader for this file; compare two logs with a
//!   JSON tool. The log does not keep the actions of each step: a replay
//!   plays the policy again from the seed.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"

#include "RobotIK/Simulation/Learning/Environment.hpp"

#include <cstdint>
#include <iosfwd>
#include <span>
#include <string>

namespace robotik
{

// ****************************************************************************
//! Context of a list of episodes. Any episode replays from the scenario, the
//! master seed (or its own seed), the policy and the version.
//!
//! Fill the fields once after the run, then write the episodes to a JSON
//! file. Two logs can then be compared to check that a change did not alter
//! the results.
//!
//! @code
//! robotik::EpisodeLog log;
//! log.scenario = env.simulation().scenario().mission.id;
//! log.policy = "random";
//! log.master_seed = 42;
//! log.observation = env.observationSpace();
//! log.action = env.actionSpace();
//! log.control_period = env.timing().control_period;
//! log.max_steps = env.timing().max_steps;
//! std::ofstream file("episodes.json");
//! robotik::writeEpisodeLog(log, file, episodes);
//! @endcode
// ****************************************************************************
struct EpisodeLog
{
    //! Id of the scenario the episodes ran.
    std::string scenario;
    //! Free name of the policy that chose the actions (e.g. "random").
    std::string policy;
    //! Seed from which every episode seed is derived.
    std::uint64_t master_seed = 0;
    //! Layout of the observation vector.
    Space observation;
    //! Layout of the action vector.
    Space action;
    //! Time between two actions of the policy.
    Seconds control_period{ 0.0 };
    //! Episode length limit, in steps.
    std::uint32_t max_steps = 0;
};

// ----------------------------------------------------------------------------
//! Writes the log as JSON: the context, RobotIK version and commit, then one
//! entry per episode (environment, index, seed, return, steps, end).
//! @param p_log Context of the episodes.
//! @param p_out Stream receiving the JSON.
//! @param p_episodes Episodes to write, in the order given.
// ----------------------------------------------------------------------------
void writeEpisodeLog(EpisodeLog const& p_log,
                     std::ostream& p_out,
                     std::span<Episode const> p_episodes);

} // namespace robotik
