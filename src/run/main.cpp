// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file main.cpp
//! robotik-run: runs a scenario, an experiment or a factory without a
//! window (Headless.hpp of src/host/). With --external, another simulator
//! plays the scenario through a TCP port
//! (doc/reference/10-external-simulator.md).
//!
//! Exit code: 0 when every run passed its assertions, 2 when one failed, 1
//! when a file or a plugin could not be loaded.
// ****************************************************************************

#include "Headless.hpp"
#include "HttpLanguageModels.hpp"
#ifdef ROBOTIK_HAS_PROLOG
#    include "PrologRules.hpp"
#endif

// -----------------------------------------------------------------------------
int main(int argc, char** argv)
{
    // The x.llm.yaml of the providers openai and anthropic.
    robotik::addHttpLanguageModels();
#ifdef ROBOTIK_HAS_PROLOG
    robotik::addPrologRules(); // planner.rules: x.pl
#endif
    return robotik::host::runHeadless(argc, argv, "robotik-run");
}
