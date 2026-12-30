// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Common/Result.hpp"

#include <string>

//! Moves but is not assigned, as std::unique_ptr<SimulatedMission>, std::unique_ptr<RobotScene> and
//! std::unique_ptr<Simulation>.
struct Unassignable
{
    // -----------------------------------------------------------------------------
    explicit Unassignable(int p_value) : value(p_value) {}
    Unassignable(Unassignable&&) = default;
    Unassignable& operator=(Unassignable&&) = delete;
    int value;
};

// -----------------------------------------------------------------------------
//! A value, or a failure when @p p_ok is false.
static robotik::Result<Unassignable> make(bool p_ok)
{
    if (!p_ok)
    {
        return robotik::failure("no value");
    }
    return Unassignable(7);
}

// -----------------------------------------------------------------------------
//! Opens with ROBOTIK_TRY_LET and reads the value through the reference.
static robotik::Result<int> twice(bool p_ok)
{
    ROBOTIK_TRY_LET(made, make(p_ok));
    return made.value * 2;
}

// ----------------------------------------------------------------------------
TEST(Result, TryLetDeclaresAReferenceToTheValue)
{
    robotik::Result<int> const result = twice(true);
    ASSERT_TRUE(result) << result.error();
    EXPECT_EQ(result.value(), 14);
}

// ----------------------------------------------------------------------------
TEST(Result, TryLetPassesTheErrorOn)
{
    robotik::Result<int> const result = twice(false);
    ASSERT_FALSE(result);
    EXPECT_EQ(result.error(), "no value");
}
