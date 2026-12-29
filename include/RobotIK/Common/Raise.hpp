// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Raise.hpp
//! Reports a mistake in the calling code: an exception where the program has
//! exceptions, a message and a stop where it has none.
//!
//! Why: the robot library (librobotik-runtime) is built to run without
//! exceptions on a hard real-time system (@c -fno-exceptions), while the
//! simulator, the tools and the tests keep them. A mistake in the code (a
//! joint name written wrong in C++, a device added once the robot runs) must
//! stop the program in both cases. So the code of the runtime never throws itself:
//! the checks that can fail are @c inline functions of the headers (the
//! @c require* lookups, the checks of the setup), which call @ref raise.
//! They are compiled in the code of the caller, and the caller's choice
//! decides: with exceptions, @ref raise throws @p E, which a test or the
//! plugin border catches; without, it writes the message on @c stderr and
//! calls @c std::abort, as an @c assert does.
//!
//! @par Contract
//! - Promises: never returns. Throws @p E built from @p p_message when the
//!   translation unit has exceptions (@c __cpp_exceptions), else writes
//!   "RobotIK: <message>" on @c stderr and aborts.
//! - Expects: a mistake in the code, found before the control cycle or at
//!   a check that a correct program never fails. Not for input from a file
//!   or a user: that is a @c Result. Not for a problem of the robot: that is
//!   a status (@c StepStatus, @c RobotBackend::getHealth).
//! - Call it only from a header (an @c inline function or a template), so
//!   that the caller decides. In a source file of the runtime it would stop a
//!   simulation that wanted to catch the error (@c make check-no-exceptions).
//!
//! @code
//! [[nodiscard]] Revolute requireRevolute(JointId p_id) const
//! {
//!     if (!isRevolute(p_id))
//!         robotik::raise<std::invalid_argument>("Joint is not revolute");
//!     return { p_id };
//! }
//! @endcode
// ****************************************************************************

#pragma once

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>

namespace robotik
{

// ----------------------------------------------------------------------------
//! Reports a mistake in the calling code (see the file comment).
//! @tparam E Exception type thrown when the caller has exceptions.
//! @param p_message What is wrong and how to fix it.
//! @throws E with @p p_message, when exceptions are enabled.
// ----------------------------------------------------------------------------
template <class E>
[[noreturn]] inline void raise(std::string const& p_message)
{
#if defined(__cpp_exceptions)
    throw E(p_message);
#else
    std::fprintf(stderr, "RobotIK: %s\n", p_message.c_str());
    std::abort();
#endif
}

// ----------------------------------------------------------------------------
//! Calls a function that may throw, from code that must also compile without
//! exceptions. With @ref raise, the only place that asks whether they exist.
//! @return Why it threw; empty when it did not.
// ----------------------------------------------------------------------------
template <class Function>
[[nodiscard]] std::string attempt(Function&& p_function)
{
#if defined(__cpp_exceptions)
    try
    {
        p_function();
    }
    catch (std::exception const& error)
    {
        return error.what();
    }
#else
    p_function();
#endif
    return {};
}

} // namespace robotik
