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
                           nullptr, nullptr, nullptr, 0, 0, 0.05, 0.01, 0, nullptr, 0, nullptr),
              nullptr);
    EXPECT_STRNE(rk_last_error(), "");
}

// -----------------------------------------------------------------------------
//! Counts the steps of rk_run and keeps the last time.
static int countStep(double p_time, rk_scene* /*p_scene*/, void* p_user)
{
    auto* const seen = static_cast<std::vector<double>*>(p_user);
    seen->push_back(p_time);
    return 0;
}

// -----------------------------------------------------------------------------
//! Stops rk_run at its tenth step.
static int stopAtTen(double /*p_time*/, rk_scene* /*p_scene*/, void* p_user)
{
    auto* const steps = static_cast<int*>(p_user);
    return ++*steps >= 10 ? 1 : 0;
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
TEST(CApi, ARunStopsWhenItsCallbackSaysSo)
{
    std::string const file = repoFile(
        "tests/Plugin/fixtures/scenarios_only/scenarios/desk_walk.scenario.yaml").string();
    int steps = 0;
    char const* const text = rk_run(file.c_str(), 5, nullptr, nullptr, nullptr, 0,
                                    nullptr, stopAtTen, &steps);
    ASSERT_NE(text, nullptr) << rk_last_error();
    EXPECT_EQ(steps, 10);
    EXPECT_EQ(nlohmann::json::parse(text)["runs"].size(), 1U);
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

// ----------------------------------------------------------------------------
//! The index of the body named @p p_name in the JSON of rk_scene_bodies, or -1.
static int bodyIndex(nlohmann::json const& p_bodies, std::string const& p_name)
{
    for (std::size_t i = 0; i < p_bodies.size(); ++i)
    {
        if (p_bodies[i]["name"] == p_name)
        {
            return static_cast<int>(i);
        }
    }
    return -1;
}

// ----------------------------------------------------------------------------
TEST(CApi, TheSceneOfARobotListsItsLinksWhereTheKinematicsPutsThem)
{
    rk_robot* arm = rk_robot_open(armFile().c_str(), 0, 0, 0, nullptr);
    ASSERT_NE(arm, nullptr) << rk_last_error();
    ASSERT_EQ(rk_joint_command(arm, RK_OWNER_ROBOT, 1, RK_JOINT_POSITION, 0.5), RK_OK);
    ASSERT_EQ(rk_robot_step(arm, 0.01, 10), RK_OK) << rk_last_error();

    rk_scene* scene = rk_robot_scene(arm);
    ASSERT_NE(scene, nullptr) << rk_last_error();
    EXPECT_EQ(rk_robot_scene(arm), scene);
    char const* text = rk_scene_bodies(scene);
    ASSERT_NE(text, nullptr) << rk_last_error();
    nlohmann::json const bodies = nlohmann::json::parse(text);
    ASSERT_GE(bodies.size(), 8U);
    EXPECT_EQ(bodies[0]["kind"], "robot");
    EXPECT_EQ(bodies[0]["parent"], -1);
    int const base = bodyIndex(bodies, "base_link");
    int const link1 = bodyIndex(bodies, "link1");
    int const tool = bodyIndex(bodies, "tool0");
    ASSERT_GE(base, 0);
    ASSERT_GE(link1, 0);
    ASSERT_GE(tool, 0);
    EXPECT_EQ(bodies[static_cast<std::size_t>(base)]["parent"], 0);
    EXPECT_EQ(bodies[static_cast<std::size_t>(link1)]["parent"], base);
    EXPECT_EQ(bodies[static_cast<std::size_t>(tool)]["kind"], "link");

    // The pose of the tool is the one of the forward kinematics, z up.
    std::vector<double> poses(7U * bodies.size());
    EXPECT_EQ(rk_scene_poses(scene, poses.data(), static_cast<int>(bodies.size())),
              static_cast<int>(bodies.size()));
    double expected[7];
    ASSERT_EQ(rk_frame_pose(arm, RK_OWNER_ROBOT, "tool0", nullptr, 1, expected), RK_OK);
    for (std::size_t k = 0; k < 3U; ++k)
    {
        EXPECT_NEAR(poses[7U * static_cast<std::size_t>(tool) + k], expected[k], 1e-4);
    }
    // Fewer places than bodies: the count, and nothing written past them.
    std::vector<double> one(7U, -1.0);
    EXPECT_EQ(rk_scene_poses(scene, one.data(), 1), static_cast<int>(bodies.size()));
    EXPECT_EQ(rk_scene_poses(scene, nullptr, 0), static_cast<int>(bodies.size()));
    rk_robot_close(arm);
}

// ----------------------------------------------------------------------------
TEST(CApi, TheSceneOfAScenarioHasItsObjectsAndItsActors)
{
    std::string const file = repoFile(
        "tests/Plugin/fixtures/scenarios_only/scenarios/desk_walk.scenario.yaml").string();
    rk_simulation* sim = rk_simulation_open(file.c_str(), nullptr, nullptr);
    ASSERT_NE(sim, nullptr) << rk_last_error();
    rk_scene* scene = rk_simulation_scene(sim);
    ASSERT_NE(scene, nullptr) << rk_last_error();
    nlohmann::json const bodies = nlohmann::json::parse(rk_scene_bodies(scene));
    int const desk = bodyIndex(bodies, "desk");
    int const visitor = bodyIndex(bodies, "visitor");
    ASSERT_GE(desk, 0) << bodies.dump();
    ASSERT_GE(visitor, 0) << bodies.dump();
    nlohmann::json const& box = bodies[static_cast<std::size_t>(desk)];
    EXPECT_EQ(box["kind"], "box");
    EXPECT_NEAR(box["size"][2].get<double>(), 0.75, 1e-9);
    EXPECT_EQ(bodies[static_cast<std::size_t>(visitor)]["kind"], "actor");
    EXPECT_GE(bodyIndex(bodies, "tool0"), 0);

    // The desk stands where the world file puts it, in the world (z up).
    std::vector<double> poses(7U * bodies.size());
    ASSERT_EQ(rk_scene_poses(scene, poses.data(), static_cast<int>(bodies.size())),
              static_cast<int>(bodies.size()));
    double const* at = poses.data() + 7U * static_cast<std::size_t>(desk);
    EXPECT_NEAR(at[0], 2.0, 1e-4);
    EXPECT_NEAR(at[1], 0.0, 1e-4);
    EXPECT_NEAR(at[2], 0.375, 1e-4);
    EXPECT_NEAR(std::abs(at[3]), 1.0, 1e-4);
    rk_simulation_close(sim);
}

// ----------------------------------------------------------------------------
//! Reads the scene of rk_run at each step: the number of bodies, at most once.
static int readScene(double /*p_time*/, rk_scene* p_scene, void* p_user)
{
    auto* const count = static_cast<int*>(p_user);
    if (*count == 0)
    {
        *count = rk_scene_poses(p_scene, nullptr, 0);
    }
    return 0;
}

// ----------------------------------------------------------------------------
TEST(CApi, ARunGivesItsSceneAtEachStep)
{
    std::string const file = repoFile(
        "tests/Plugin/fixtures/scenarios_only/scenarios/desk_walk.scenario.yaml").string();
    int count = 0;
    ASSERT_NE(rk_run(file.c_str(), 1, nullptr, nullptr, nullptr, 0, nullptr, readScene,
                     &count),
              nullptr)
        << rk_last_error();
    EXPECT_GT(count, 3);
}

// ----------------------------------------------------------------------------
TEST(CApi, EachCopyOfAPoolHasItsScene)
{
    std::string const file = repoFile(
        "tests/Plugin/fixtures/scenarios_only/scenarios/desk_walk.scenario.yaml").string();
    rk_pool* pool = rk_pool_open(file.c_str(), nullptr, nullptr, 2, 1, 1, nullptr, nullptr,
                                 nullptr, 0, 0, 0.05, 0.01, 0, nullptr, 0, nullptr);
    ASSERT_NE(pool, nullptr) << rk_last_error();
    rk_scene* first = rk_pool_scene(pool, 0);
    rk_scene* second = rk_pool_scene(pool, 1);
    ASSERT_NE(first, nullptr) << rk_last_error();
    ASSERT_NE(second, nullptr) << rk_last_error();
    EXPECT_NE(first, second);
    EXPECT_EQ(rk_pool_scene(pool, 0), first);
    EXPECT_GE(bodyIndex(nlohmann::json::parse(rk_scene_bodies(second)), "desk"), 0);
    EXPECT_EQ(rk_pool_scene(pool, 2), nullptr);
    EXPECT_EQ(rk_pool_scene(pool, -1), nullptr);
    rk_pool_close(pool);
}

// ----------------------------------------------------------------------------
TEST(CApi, AMissingSceneIsAnError)
{
    EXPECT_EQ(rk_robot_scene(nullptr), nullptr);
    EXPECT_EQ(rk_simulation_scene(nullptr), nullptr);
    EXPECT_EQ(rk_pool_scene(nullptr, 0), nullptr);
    EXPECT_EQ(rk_scene_bodies(nullptr), nullptr);
    EXPECT_EQ(rk_scene_poses(nullptr, nullptr, 0), RK_ERROR);
    EXPECT_STRNE(rk_last_error(), "");
}

// ----------------------------------------------------------------------------
TEST(CApi, ARobotOpenedAloneHasNoSensor)
{
    rk_robot* arm = rk_robot_open(armFile().c_str(), 0, 0, 0, nullptr);
    ASSERT_NE(arm, nullptr) << rk_last_error();
    char const* text = rk_sensors(arm, RK_OWNER_ROBOT);
    ASSERT_NE(text, nullptr) << rk_last_error();
    EXPECT_STREQ(text, "[]");
    double info[4] = {};
    EXPECT_EQ(rk_camera_frame(arm, RK_OWNER_ROBOT, "wrist_camera", info, nullptr, 0), RK_ERROR);
    EXPECT_EQ(rk_camera_frame(arm, RK_OWNER_ROBOT, nullptr, info, nullptr, 0), RK_ERROR);
    EXPECT_EQ(rk_sensors(nullptr, RK_OWNER_ROBOT), nullptr);
    rk_robot_close(arm);
}
