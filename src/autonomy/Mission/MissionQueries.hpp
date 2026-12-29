// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MissionQueries.hpp
//! What an assertion or a story may ask a mission: @c (skill_succeeded Pick),
//! @c (believed (in cube box)), @c (input button). Private to the mission.
//!
//! @par Contract
//! - Promises: the queries read the mission, they change nothing.
//! - Expects: the mission outlives them.
//! - Errors: an unknown name in a query is a @c std::invalid_argument when
//!   it is asked.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Condition.hpp"

#include <vector>

namespace robotik
{

class Mission;

//! @return The queries on the skills, the beliefs and the inputs.
[[nodiscard]] std::vector<ConditionQuery>
missionQueries(Mission const& p_mission);

} // namespace robotik
