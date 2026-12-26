// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PrologRules.hpp
//! Files of rules in Prolog (@c x.pl) for the planner and the role of a
//! robot: @c planner.rules of a scenario. An option of the program, the
//! library robotik-prolog, built when SWI-Prolog is installed. The hosts
//! link it; a plugin never does.
//!
//! @code
//! int main()
//! {
//!     robotik::addPrologRules(); // before the first mission opens
//!     ...
//! }
//! @endcode
//!
//! @par Contract
//! - Promises: three values. A rule that reads an unknown fact answers
//!   unknown when the answer depends on it, also through @c \\+ and
//!   @c forall (the well-founded semantics of SWI-Prolog). A rule that calls
//!   itself ends. The rules only compute: no file, no clock, no command.
//! - Expects: rules on the predicates of the domain, @c kind/2, @c is_a/2,
//!   comparisons and @c member/2. Anything else is a load error with its
//!   line, a misspelled predicate and a variable used once included.
//! - Errors: a computation longer than @ref robotik::PROLOG_MAX_STEPS ends
//!   with an error. The limit counts steps and not time, so two computers
//!   give the same run.
//! - Limits: no @c -> and no @c findall: with unknown facts they would answer
//!   true or false for what is not known. The caller waits for the answer.
//!
//! SWI-Prolog exists once per program. Each mission has its own module and
//! its own thread there: two missions never see the facts of each other.
// ****************************************************************************

#pragma once

#include <cstdint>

namespace robotik
{

//! Steps (inferences) one predicate may take. About 0.2 s on a desktop.
inline constexpr std::int64_t PROLOG_MAX_STEPS = 2'000'000;

// ----------------------------------------------------------------------------
//! Offers the files @c .pl to every mission of the program
//! (@c robotik::addInferenceEngine). A second call does nothing.
// ----------------------------------------------------------------------------
void addPrologRules();

} // namespace robotik
