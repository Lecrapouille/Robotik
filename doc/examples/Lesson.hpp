// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Lesson.hpp
//! The end of a lesson: its exit code, and the message when it fails.
//!
//! Each lesson is a function `example`. It returns `EXIT_SUCCESS` when its result
//! is right. `robotik::require` throws when a step fails, for example a file that
//! does not exist: this function prints the reason, once for all the lessons.
// ****************************************************************************

#pragma once

#include <cstdlib>
#include <exception>
#include <iostream>

namespace lesson
{

// ----------------------------------------------------------------------------
//! Calls a lesson.
//! @param p_example The lesson.
//! @param p_args Its arguments, those of `main`, or none.
//! @return Its exit code; `EXIT_FAILURE` after an exception.
// ----------------------------------------------------------------------------
template <class Example, class... Args>
int run(Example const& p_example, Args... p_args)
{
    try
    {
        return p_example(p_args...);
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}

} // namespace lesson
