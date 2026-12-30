// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Result.hpp
//! Returns either a value or an error message that the caller must check.
//!
//! Reading a file, a robot model or a scenario can fail for reasons outside
//! the program: a missing file, a typo in a YAML field. Such a function
//! returns a @c Result: either the value, or a message telling the user what
//! to fix ("worlds/arm.world.yaml: entity 'box': size needs 3 numbers").
//! The caller checks it before use. It is the type Compages uses for the
//! same job, so both libraries report errors the same way.
//!
//! An invalid joint name written in C++ is a programming mistake, so it throws
//! an exception. Fix the code instead of handling it as file input. Calls that
//! can throw for such mistakes start with @c require, for example @c
//! joints.requireRevolute("shoulder").
//!
//! @code
//! robotik::Result<int> half(int p_value)
//! {
//!     if (p_value % 2 != 0)
//!         return robotik::failure("odd number: " + std::to_string(p_value));
//!     return p_value / 2;
//! }
//!
//! robotik::Result<void> run()
//! {
//!     ROBOTIK_TRY(half(3));       // gives up and returns the message
//!     return robotik::success();
//! }
//! @endcode
//!
//! @par Contract
//! - Promises: a @c Result holds a value or a message, never both.
//! - Expects: the caller checks it (@c if (result)) before @c value(); reading
//!   the value of a failure is a programming error.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Raise.hpp"
#include "Compages/Core/Result.hpp"

#include <stdexcept>
#include <utility>

namespace robotik
{

using compages::Failure; //!< An error message on its way to the caller.
using compages::failure; //!< Builds the error returned as any Result.
using compages::Result;  //!< Either a value or the reason it is missing.
using compages::success; //!< A Result<void> that worked.

// ----------------------------------------------------------------------------
//! Takes the value of a @c Result, or throws its message.
//!
//! For code whose errors are exceptions by design: a plugin method (the
//! plugin border turns the exception into an error code) or a test. A reader
//! of files passes the @c Result on with @c ROBOTIK_TRY instead. As every
//! function of RobotIK whose name starts with @c require, it may throw.
//!
//! @code
//! double const vx =
//!     robotik::require(p_mission.parameters().number("vx", 0.3));
//! @endcode
//! @param p_result A Result met in code that may throw.
//! @return Its value.
//! @throws std::runtime_error with the message of a failed @p_result.
// ----------------------------------------------------------------------------
template <typename T>
[[nodiscard]] T require(Result<T> p_result)
{
    if (!p_result)
    {
        raise<std::runtime_error>(p_result.error());
    }
    return p_result.take();
}

//! @c require for a @c Result<void>: throws its message when it failed.
inline void require(Result<void> const& p_result)
{
    if (!p_result)
    {
        raise<std::runtime_error>(p_result.error());
    }
}

// ----------------------------------------------------------------------------
//! Names the place of an error: "worlds/lab.world.yaml: no 'world:' section".
//! @param p_where The place.
//! @param p_result A value, or an error.
//! @return @p p_result; its error starts with @p p_where, once: a reader
//!   inside may have named the place already.
// ----------------------------------------------------------------------------
template <typename T>
[[nodiscard]] Result<T> within(std::string_view p_where, Result<T> p_result)
{
    if (!p_result && !p_result.error().starts_with(p_where))
    {
        return failure(std::string(p_where) + ": " + p_result.error());
    }
    return p_result;
}

} // namespace robotik

//! Runs an expression returning a Result and returns its error at once if it
//! failed.
#define ROBOTIK_TRY(expr) COMPAGES_TRY(expr)

//! Moves the value of a Result into @p target, or returns its error at once.
//! @p target must exist and be assignable.
#define ROBOTIK_TRY_ASSIGN(target, expr) COMPAGES_TRY_ASSIGN(target, expr)

//! Declares @p name, a reference to the value of a Result, or returns its
//! error at once. For a type that is not assigned (@c std::unique_ptr<SimulatedMission>,
//! @c std::unique_ptr<RobotScene>, @c std::unique_ptr<Simulation>): the value stays in the
//! Result, which lives until the end of the enclosing block. Not inside a
//! single-statement @c if: it declares two names in the enclosing block.
//! @code
//! ROBOTIK_TRY_LET(opened, robotik::SimulatedMission::open(std::move(description)));
//! opened->cell().step(robotik::Seconds(0.01));
//! @endcode
#define ROBOTIK_TRY_LET(name, expr)                                   \
    auto name##_result_ = (expr);                                     \
    if (!name##_result_)                                              \
    {                                                                 \
        return ::robotik::failure(name##_result_.error());            \
    }                                                                 \
    auto& name = name##_result_.value()
