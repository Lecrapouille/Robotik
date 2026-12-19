// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "robotik_c.h"

#include <nlohmann/json.hpp>

#include <cmath>
#include <string>
#include <vector>

// -----------------------------------------------------------------------------
//! The 6-axis arm of the asset pack, as a C caller gives it.
static std::string armFile()
{
    return repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf").string();
}

// ----------------------------------------------------------------------------
TEST(CApi, TheVersionIsTheOneOfTheHeader)
{
    EXPECT_EQ(rk_api_version(), RK_API_VERSION);
}

// ----------------------------------------------------------------------------
TEST(CApi, MovesAJointOfARobotOpenedAlone)
{
    rk_robot* arm = rk_robot_open(armFile().c_str(), 1, 0, 0, nullptr);
    ASSERT_NE(arm, nullptr) << rk_last_error();

    int const count = rk_joint_count(arm, RK_OWNER_ROBOT);
    ASSERT_EQ(count, 6);
    EXPECT_STREQ(rk_joint_name(arm, RK_OWNER_ROBOT, 1), "joint2");
    ASSERT_EQ(rk_joint_command(arm, RK_OWNER_ROBOT, 1, RK_JOINT_POSITION, 0.3), RK_OK);
    EXPECT_EQ(rk_robot_step(arm, 0.01, 400), RK_OK) << rk_last_error();

    std::vector<double> state(4U * static_cast<std::size_t>(count));
    ASSERT_EQ(rk_joint_state(arm, RK_OWNER_ROBOT, state.data()), RK_OK);
    EXPECT_NEAR(state[1], 0.3, 0.02);
    EXPECT_NEAR(rk_robot_time(arm), 4.0, 1e-9);

    char const* why = nullptr;
    EXPECT_EQ(rk_robot_health(arm, &why), 1);
    ASSERT_NE(why, nullptr);
    EXPECT_STREQ(why, "");
    rk_robot_close(arm);
}

// ----------------------------------------------------------------------------
TEST(CApi, ABadPeriodIsAnErrorAndMovesNothing)
{
    rk_robot* arm = rk_robot_open(armFile().c_str(), 1, 0, 0, nullptr);
    ASSERT_NE(arm, nullptr) << rk_last_error();
    EXPECT_EQ(rk_robot_step(arm, 0.0, 1), RK_ERROR);
    EXPECT_NE(std::string(rk_last_error()).find("not positive"), std::string::npos)
        << rk_last_error();
    EXPECT_EQ(rk_robot_step(arm, NAN, 1), RK_ERROR);
    EXPECT_EQ(rk_robot_time(arm), 0.0);
    // The next good call clears the message.
    EXPECT_EQ(rk_robot_step(arm, 0.01, 1), RK_OK);
    EXPECT_STREQ(rk_last_error(), "");
    rk_robot_close(arm);
}

// ----------------------------------------------------------------------------
TEST(CApi, MistakesOfTheCallerAreCodesNotCrashes)
{
    // Null handles.
    EXPECT_EQ(rk_robot_step(nullptr, 0.01, 1), RK_ERROR);
    EXPECT_STREQ(rk_last_error(), "null handle");
    EXPECT_EQ(rk_robot_health(nullptr, nullptr), RK_ERROR);
    EXPECT_TRUE(std::isnan(rk_robot_time(nullptr)));
    EXPECT_EQ(rk_robot_name(nullptr), nullptr);
    EXPECT_EQ(rk_joint_count(nullptr, RK_OWNER_SIMULATION), RK_ERROR);
    EXPECT_EQ(rk_simulation_step(nullptr, 0.01, 1), RK_ERROR);
    EXPECT_EQ(rk_pool_step(nullptr), RK_ERROR);
    rk_robot_close(nullptr);
    rk_simulation_close(nullptr);
    rk_pool_close(nullptr);

    rk_robot* arm = rk_robot_open(armFile().c_str(), 0, 0, 0, nullptr);
    ASSERT_NE(arm, nullptr) << rk_last_error();
    // A joint, an owner, a mode or a frame that does not exist.
    double limits[5] = {};
    EXPECT_EQ(rk_joint_info(arm, RK_OWNER_ROBOT, 6, limits), RK_ERROR);
    EXPECT_NE(std::string(rk_last_error()).find("no joint 6"), std::string::npos);
    EXPECT_EQ(rk_joint_name(arm, RK_OWNER_ROBOT, -1), nullptr);
    EXPECT_EQ(rk_joint_count(arm, 7), RK_ERROR);
    EXPECT_EQ(rk_joint_command(arm, RK_OWNER_ROBOT, 0, 99, 0.0), RK_ERROR);
    double pose[7] = {};
    EXPECT_EQ(rk_frame_pose(arm, RK_OWNER_ROBOT, "no_such_frame", nullptr, 0, pose),
              RK_ERROR);
    EXPECT_EQ(rk_inverse_kinematics(arm, RK_OWNER_ROBOT, "no_such_frame", pose,
                                    RK_IK_POSE, nullptr, limits),
              RK_ERROR);
    // A good call still works after them.
    EXPECT_EQ(rk_joint_info(arm, RK_OWNER_ROBOT, 0, limits), RK_OK);
    EXPECT_LT(limits[1], limits[2]);
    rk_robot_close(arm);
}

// ----------------------------------------------------------------------------
TEST(CApi, AFileThatDoesNotOpenIsAMessage)
{
    EXPECT_EQ(rk_robot_open("robotik.robots.generic.arm6.no_such_robot", 1, 0, 0, nullptr),
              nullptr);
    EXPECT_NE(std::string(rk_last_error()).find("no_such_robot"), std::string::npos);
    EXPECT_EQ(rk_robot_open(nullptr, 1, 0, 0, nullptr), nullptr);
    EXPECT_EQ(rk_simulation_open("no/such.scenario.yaml", nullptr, nullptr), nullptr);
    EXPECT_STRNE(rk_last_error(), "");
    EXPECT_EQ(rk_pool_open("no/such.scenario.yaml", nullptr, nullptr, 0, 0, 1,
                           nullptr, nullptr, nullptr, 0, 0, 0.05, 0.01, 0, nullptr, 0),
              nullptr);
    EXPECT_STRNE(rk_last_error(), "");
}

// -----------------------------------------------------------------------------
//! Counts the steps of rk_run and keeps the last time.
static void countStep(double p_time, void* p_user)
{
    auto* const seen = static_cast<std::vector<double>*>(p_user);
    seen->push_back(p_time);
}

// -----------------------------------------------------------------------------
TEST(CApi, RunsAScenarioToItsEndAndGivesTheReport)
{
    std::string const file = repoFile(
        "tests/Plugin/fixtures/scenarios_only/scenarios/desk_walk.scenario.yaml").string();
    std::vector<double> seen;
    char const* const text = rk_run(file.c_str(), 5, nullptr, nullptr, nullptr, 0,
                                    nullptr, countStep, &seen);
    ASSERT_NE(text, nullptr) << rk_last_error();
    nlohmann::json const report = nlohmann::json::parse(text);
    ASSERT_EQ(report["runs"].size(), 1U);
    nlohmann::json const& run = report["runs"][0];
    EXPECT_EQ(run["seed"], 5);
    EXPECT_EQ(run["passed"], true);
    EXPECT_EQ(run["scenario"], "desk_walk");
    ASSERT_FALSE(seen.empty());
    EXPECT_GT(seen.back(), seen.front());
}

// -----------------------------------------------------------------------------
TEST(CApi, ARunThatCannotStartIsAMessage)
{
    std::string const file = repoFile(
        "tests/Plugin/fixtures/scenarios_only/scenarios/desk_walk.scenario.yaml").string();
    EXPECT_EQ(rk_run(file.c_str(), -1, "no equal sign", nullptr, nullptr, 0,
                     nullptr, nullptr, nullptr),
              nullptr);
    EXPECT_NE(std::string(rk_last_error()).find("name=value"), std::string::npos);
    EXPECT_EQ(rk_run(file.c_str(), -1, "nope=1", nullptr, nullptr, 0, nullptr,
                     nullptr, nullptr),
              nullptr);
    EXPECT_NE(std::string(rk_last_error()).find("nope"), std::string::npos);
    EXPECT_EQ(rk_run(nullptr, -1, nullptr, nullptr, nullptr, 0, nullptr, nullptr,
                     nullptr),
              nullptr);
    EXPECT_STRNE(rk_last_error(), "");
}
