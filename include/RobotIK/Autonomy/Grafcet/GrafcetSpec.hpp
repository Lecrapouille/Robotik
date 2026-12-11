// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file GrafcetSpec.hpp
//! Says which GRAFCET drives the skills of a scenario, when the run ends
//! and which buttons the operator presses.
//!
//! Plain data, filled by a program or read from the @c controller.grafcet:
//! block of a scenario file. A GRAFCET (IEC 60848, see
//! doc/reference/glossary.md) is the chart of steps and transitions of the
//! automation engineers; it is drawn with TimedPetriNetEditor and saved as
//! @c x.grafcet.json.
//!
//! @code
//! controller:
//!   grafcet:
//!     file: scenarios/pick_and_place.grafcet.json
//!     success: X11                  # receptivity that ends the run well
//!     failure: Safety:X2            # receptivity that ends it badly
//!     inputs: { Dcy: 1 }            # operator inputs at the start
//!     events:                       # buttons pressed in a headless run
//!       - { at: 2.0, input: AU, value: 1 }
//!       - { at: 5.0, input: Rearm, pulse: true }
//! @endcode
//!
//! @par Contract
//! - Promises: plain data; nothing here reads a file.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"

#include <filesystem>
#include <map>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! A GRAFCET controller of a scenario (@c controller.grafcet:).
// ****************************************************************************
struct GrafcetSpec
{
    //! An operator input changed at a given simulated time (a button
    //! pressed in a headless run).
    struct Event
    {
        //! Simulated time of the change.
        Seconds at{};
        //! Operator input name, as in the receptivities.
        std::string input;
        //! New value.
        int value = 1;
        //! A push button: 1 during one cycle, then 0 (@c value is ignored).
        bool pulse = false;
    };

    //! GRAFCET file of the package (@c x.grafcet.json, type GRAFCET).
    std::filesystem::path file;
    //! Receptivity that ends the run with a success (@c X11), or empty.
    std::string success;
    //! Receptivity that ends the run with a failure (@c Safety:X2), or
    //! empty. Without both, the GRAFCET runs until the time limit of the
    //! scenario and the assertions decide.
    std::string failure;
    //! Initial values of operator inputs, over the ones of the file.
    std::map<std::string, int> inputs;
    //! Operator inputs changed during the run, sorted by time.
    std::vector<Event> events;
};

} // namespace robotik
