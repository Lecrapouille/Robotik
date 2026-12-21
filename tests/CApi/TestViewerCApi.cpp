// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.


// The C interface of the 3D view (librobotik-viewer-c): a robot opened with
// a view that takes pictures without a screen. Skipped on a computer that
// cannot make an OpenGL context without a window.

#include "main.hpp"

#include "RobotIK/Viewer/RenderedScene.hpp"
#include "robotik_c.h"
#include "robotik_viewer_c.h"

#include <nlohmann/json.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

// -----------------------------------------------------------------------------
//! @return How many pixels of an RGB picture are not the background.
static std::size_t countDrawn(std::vector<unsigned char> const& p_rgb)
{
    auto const& back = robotik::RenderedScene::BACKGROUND;
    auto channel = [](float p_value) { return static_cast<int>(p_value * 255.0F + 0.5F); };
    std::size_t drawn = 0;
    for (std::size_t i = 0; i + 2 < p_rgb.size(); i += 3)
    {
        if (std::abs(p_rgb[i] - channel(back[0])) > 3 || std::abs(p_rgb[i + 1] - channel(back[1])) > 3 ||
            std::abs(p_rgb[i + 2] - channel(back[2])) > 3)
        {
            ++drawn;
        }
    }
    return drawn;
}

// -----------------------------------------------------------------------------
TEST(ViewerCApi, PicturesOfARobotWithoutAScreen)
{
    rkv_view* view = rkv_offscreen_open(1, 1);
    if (view == nullptr)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << rkv_last_error();
    }
    // No object opened yet: nothing to take a picture of.
    std::vector<unsigned char> rgb(160U * 120U * 3U);
    EXPECT_EQ(rkv_picture(view, 0.0, 160, 120, rgb.data()), RK_ERROR);
    EXPECT_STRNE(rkv_last_error(), "");
    // A view without a window does not draw.
    EXPECT_EQ(rkv_draw(view, 0.0), RK_ERROR);
    EXPECT_EQ(rkv_is_open(view), 0);

    rk_view_maker const maker = rkv_maker(view, 0);
    rk_robot* arm = rk_robot_open(repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf").c_str(), 1, 0, 0, &maker);
    ASSERT_NE(arm, nullptr) << rk_last_error();
    ASSERT_EQ(rk_robot_step(arm, 0.01, 10), RK_OK) << rk_last_error();
    ASSERT_EQ(rkv_picture(view, rk_robot_time(arm), 160, 120, rgb.data()), RK_OK) << rkv_last_error();
    EXPECT_GT(countDrawn(rgb), 160U * 120U / 20U);

    // The robot goes: the view draws nothing more.
    rkv_detach(view);
    rk_robot_close(arm);
    EXPECT_EQ(rkv_picture(view, 0.0, 160, 120, rgb.data()), RK_ERROR);
    rkv_close(view);
}

// -----------------------------------------------------------------------------
TEST(ViewerCApi, ThePathOfTheToolAndTheMarksAreDrawn)
{
    rkv_view* view = rkv_offscreen_open(1, 1);
    if (view == nullptr)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << rkv_last_error();
    }
    EXPECT_EQ(rkv_trail(view, "tool0", 1), RK_ERROR);
    EXPECT_EQ(rkv_mark(view, nullptr), RK_ERROR);
    ASSERT_EQ(rkv_trail(view, "tool0", 2000), RK_OK) << rkv_last_error();
    rk_view_maker const maker = rkv_maker(view, 0);
    rk_robot* arm = rk_robot_open(repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf").c_str(), 1, 0, 0, &maker);
    ASSERT_NE(arm, nullptr) << rk_last_error();
    // The arm stands straight up: the shoulder leans it, the tool draws an
    // arc above the floor.
    ASSERT_EQ(rk_joint_command(arm, RK_OWNER_ROBOT, 1, RK_JOINT_POSITION, 0.8), RK_OK);
    ASSERT_EQ(rk_robot_step(arm, 0.01, 150), RK_OK) << rk_last_error();
    double const now = rk_robot_time(arm);
    std::vector<unsigned char> with(320U * 240U * 3U);
    std::vector<unsigned char> without(with.size());
    ASSERT_EQ(rkv_picture(view, now, 320, 240, with.data()), RK_OK) << rkv_last_error();
    ASSERT_EQ(rkv_trail(view, nullptr, 2000), RK_OK);
    ASSERT_EQ(rkv_picture(view, now, 320, 240, without.data()), RK_OK) << rkv_last_error();
    EXPECT_NE(with, without);

    // A mark at a point in front of the arm, then removed.
    double const pose[7] = { 0.4, 0.0, 0.3, 1.0, 0.0, 0.0, 0.0 };
    ASSERT_EQ(rkv_mark(view, pose), RK_OK) << rkv_last_error();
    ASSERT_EQ(rkv_picture(view, now, 320, 240, with.data()), RK_OK) << rkv_last_error();
    EXPECT_NE(with, without);
    rkv_clear_marks(view);
    ASSERT_EQ(rkv_picture(view, now, 320, 240, with.data()), RK_OK) << rkv_last_error();
    EXPECT_EQ(with, without);

    rkv_detach(view);
    rk_robot_close(arm);
    rkv_close(view);
}

// -----------------------------------------------------------------------------
TEST(ViewerCApi, NullViewIsHeadless)
{
    rk_view_maker const maker = rkv_maker(nullptr, 0);
    EXPECT_EQ(maker.make, nullptr);
    rk_robot* arm = rk_robot_open(repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf").c_str(), 0, 0, 0, &maker);
    ASSERT_NE(arm, nullptr) << rk_last_error();
    rk_robot_close(arm);
    EXPECT_EQ(rkv_draw(nullptr, 0.0), RK_ERROR);
    rkv_close(nullptr);
}

// -----------------------------------------------------------------------------
//! @return The share of the pixels of a quarter of an RGB picture of
//!   @p_width x @p_height that differ between @p_a and @p_b.
static double changedShare(std::vector<unsigned char> const& p_a,
                           std::vector<unsigned char> const& p_b,
                           int p_width, int p_column, int p_row, int p_size)
{
    std::size_t changed = 0;
    for (int y = p_row * p_size; y < (p_row + 1) * p_size; ++y)
    {
        for (int x = p_column * p_size; x < (p_column + 1) * p_size; ++x)
        {
            std::size_t const i = 3U * (std::size_t(y) * std::size_t(p_width) + std::size_t(x));
            if (std::abs(p_a[i] - p_b[i]) + std::abs(p_a[i + 1] - p_b[i + 1]) + std::abs(p_a[i + 2] - p_b[i + 2]) > 6)
            {
                ++changed;
            }
        }
    }
    return double(changed) / double(p_size * p_size);
}

// -----------------------------------------------------------------------------
TEST(ViewerCApi, AGridShowsTheCopiesOfAPool)
{
    std::error_code error;
    std::filesystem::path const plugins =
        std::filesystem::read_symlink("/proc/self/exe", error).parent_path().parent_path() / "lib" / "robotik" / "plugins";
    std::filesystem::path const scenario = plugins / "HelloWorld/scenarios/hello.scenario.yaml";
    if (!std::filesystem::is_regular_file(plugins / "HelloWorld/librobotik_hello_world.so"))
    {
        GTEST_SKIP() << "hello world plugin is not built";
    }
    rkv_view* view = rkv_offscreen_open(2, 2);
    if (view == nullptr)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << rkv_last_error();
    }
    EXPECT_EQ(rkv_offscreen_open(0, 2), nullptr);
    rk_view_maker const maker = rkv_maker(view, 0);
    // Four copies stepped by four threads, all shown.
    EXPECT_EQ(rk_pool_open(scenario.c_str(), plugins.c_str(), nullptr, 4, 4, 1, nullptr, nullptr,
                           nullptr, 0, 0, 0.05, 0.01, 0, &maker, 5, nullptr),
              nullptr);
    rk_pool* pool = rk_pool_open(scenario.c_str(), plugins.c_str(), nullptr, 4, 4, 1, nullptr, nullptr,
                                 nullptr, 0, 0, 0.05, 0.01, 0, &maker, 4, nullptr);
    ASSERT_NE(pool, nullptr) << rk_last_error();
    long long sizes[3] = {};
    ASSERT_EQ(rk_pool_sizes(pool, sizes), RK_OK);
    float* actions = nullptr;
    float const* observations = nullptr;
    float const* rewards = nullptr;
    std::uint8_t const* dones = nullptr;
    std::uint8_t const* ends = nullptr;
    ASSERT_EQ(rk_pool_buffers(pool, &actions, &observations, &rewards, &dones, &ends), RK_OK);
    ASSERT_EQ(rk_pool_reset(pool), RK_OK);

    constexpr int SIZE = 96;
    std::vector<unsigned char> before(std::size_t(2 * SIZE) * std::size_t(2 * SIZE) * 3U);
    std::vector<unsigned char> after(before.size());
    ASSERT_EQ(rkv_picture(view, 0.0, 2 * SIZE, 2 * SIZE, before.data()), RK_OK) << rkv_last_error();
    // Copy 0 holds its arm where it is (an observation starts with the
    // positions of the joints); the others turn their first joint, more and
    // more.
    for (long long i = 0; i < sizes[0]; ++i)
    {
        for (long long j = 0; j < sizes[2]; ++j)
        {
            actions[i * sizes[2] + j] = observations[i * sizes[1] + j];
        }
        actions[i * sizes[2]] += 0.6F * float(i);
    }
    for (int step = 0; step < 30; ++step)
    {
        ASSERT_EQ(rk_pool_step(pool), RK_OK) << rk_last_error();
    }
    ASSERT_EQ(rkv_picture(view, 1.5, 2 * SIZE, 2 * SIZE, after.data()), RK_OK) << rkv_last_error();
    // Reading order: copy 0 at the top left, copy 3 at the bottom right
    // (the rows of the picture start at the top).
    EXPECT_LT(changedShare(before, after, 2 * SIZE, 0, 0, SIZE), 0.01);
    EXPECT_GT(changedShare(before, after, 2 * SIZE, 1, 0, SIZE), 0.01);
    EXPECT_GT(changedShare(before, after, 2 * SIZE, 0, 1, SIZE), 0.01);
    EXPECT_GT(changedShare(before, after, 2 * SIZE, 1, 1, SIZE), 0.01);

    rkv_detach(view);
    rk_pool_close(pool);
    rkv_close(view);
}

// -----------------------------------------------------------------------------
TEST(ViewerCApi, TheScenarioChoosesWhetherItsCamerasSee)
{
    std::error_code error;
    std::filesystem::path const plugins =
        std::filesystem::read_symlink("/proc/self/exe", error).parent_path().parent_path() / "lib" / "robotik" / "plugins";
    std::filesystem::path const truth =
        plugins / "PickAndPlace/scenarios/pick_and_place_pddl.scenario.yaml";
    std::filesystem::path const sensed =
        plugins / "PickAndPlace/scenarios/pick_and_place_vision.scenario.yaml";
    if (!std::filesystem::is_regular_file(plugins / "PickAndPlace/librobotik_pick_and_place.so"))
    {
        GTEST_SKIP() << "pick and place plugin is not built";
    }
    // Without a view, a sensed scenario does not load: it would be blind.
    EXPECT_EQ(rk_simulation_open(sensed.c_str(), plugins.c_str(), nullptr), nullptr);
    EXPECT_NE(std::string(rk_last_error()).find("needs rendered pictures"), std::string::npos)
        << rk_last_error();

    rkv_view* view = rkv_offscreen_open(1, 1);
    if (view == nullptr)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << rkv_last_error();
    }
    double info[4] = {};
    // The same view and the same maker: the truth scenario draws no camera,
    // the sensed one does. The argument of rkv_maker no longer decides.
    for (int cameras : { 0, 1 })
    {
        rk_view_maker const maker = rkv_maker(view, 1);
        std::filesystem::path const& scenario = cameras != 0 ? sensed : truth;
        rk_simulation* sim = rk_simulation_open(scenario.c_str(), plugins.c_str(), &maker);
        ASSERT_NE(sim, nullptr) << rk_last_error();
        nlohmann::json const sensors = nlohmann::json::parse(rk_sensors(sim, RK_OWNER_SIMULATION));
        ASSERT_FALSE(sensors.empty());
        EXPECT_EQ(sensors[0]["name"], "wrist_camera");
        EXPECT_EQ(sensors[0]["type"], "camera");
        ASSERT_EQ(rk_simulation_step(sim, 0.01, 20), 0) << rk_last_error();
        int const has = rk_camera_frame(sim, RK_OWNER_SIMULATION, "wrist_camera", info, nullptr, 0);
        EXPECT_EQ(has, cameras) << rk_last_error();
        if (cameras != 0)
        {
            auto const bytes = static_cast<std::size_t>(info[0] * info[1] * info[2]);
            ASSERT_GT(bytes, 0U);
            std::vector<unsigned char> rgb(bytes, 0U);
            EXPECT_EQ(rk_camera_frame(sim, RK_OWNER_SIMULATION, "wrist_camera", info, rgb.data(),
                                      static_cast<long long>(rgb.size())),
                      1);
            EXPECT_GT(std::count_if(rgb.begin(), rgb.end(), [](unsigned char v) { return v != 0U; }), 0);
        }
        EXPECT_EQ(rk_camera_frame(sim, RK_OWNER_SIMULATION, "nope", info, nullptr, 0), RK_ERROR);
        rkv_detach(view);
        rk_simulation_close(sim);
    }
    rkv_close(view);
}

// -----------------------------------------------------------------------------
TEST(ViewerCApi, EveryCopyOfAPoolSeesWhenThePoolHasEyes)
{
    std::error_code error;
    std::filesystem::path const plugins =
        std::filesystem::read_symlink("/proc/self/exe", error).parent_path().parent_path() / "lib" / "robotik" / "plugins";
    std::filesystem::path const scenario =
        plugins / "PickAndPlace/scenarios/pick_and_place_vision.rl.yaml";
    if (!std::filesystem::is_regular_file(plugins / "PickAndPlace/librobotik_pick_and_place.so"))
    {
        GTEST_SKIP() << "pick and place plugin is not built";
    }
    rkv_view* view = rkv_offscreen_open(1, 1);
    if (view == nullptr)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << rkv_last_error();
    }
    // Copy 0 is the tile, the two others only see; three threads step them.
    rk_view_maker const seeing = rkv_maker(view, 1);
    rk_view_maker const eyes = rkv_eyes(view);
    rk_pool* pool = rk_pool_open(scenario.c_str(), plugins.c_str(), nullptr, 3, 3, 1, nullptr, nullptr,
                                 nullptr, 0, 0, 0.05, 0.01, 0, &seeing, 1, &eyes);
    ASSERT_NE(pool, nullptr) << rk_last_error();
    ASSERT_EQ(rk_pool_reset(pool), RK_OK) << rk_last_error();
    double info[4] = {};
    for (int copy = 0; copy < 3; ++copy)
    {
        EXPECT_EQ(rk_pool_camera_frame(pool, copy, "wrist_camera", info, nullptr, 0), 0);
    }
    for (int step = 0; step < 3; ++step)
    {
        ASSERT_EQ(rk_pool_step(pool), RK_OK) << rk_last_error();
    }
    for (int copy = 0; copy < 3; ++copy)
    {
        EXPECT_EQ(rk_pool_camera_frame(pool, copy, "wrist_camera", info, nullptr, 0), 1) << copy;
        EXPECT_GT(info[0] * info[1] * info[2], 0.0);
    }
    EXPECT_EQ(rk_pool_camera_frame(pool, 3, "wrist_camera", info, nullptr, 0), RK_ERROR);
    rkv_detach(view);
    rk_pool_close(pool);
    rkv_close(view);
}

// -----------------------------------------------------------------------------
TEST(ViewerCApi, APoolRefusesAScenarioWhoseSkillsHoldTheRobot)
{
    std::error_code error;
    std::filesystem::path const plugins =
        std::filesystem::read_symlink("/proc/self/exe", error).parent_path().parent_path() / "lib" / "robotik" / "plugins";
    if (!std::filesystem::is_regular_file(plugins / "PickAndPlace/librobotik_pick_and_place.so"))
    {
        GTEST_SKIP() << "pick and place plugin is not built";
    }
    // The skills of this scenario reserve the arm: the actions of the pool
    // could not command it. Refused at the open, not at a step on a worker.
    std::filesystem::path const held =
        plugins / "PickAndPlace/scenarios/pick_and_place_pddl.scenario.yaml";
    EXPECT_EQ(rk_pool_open(held.c_str(), plugins.c_str(), nullptr, 2, 2, 1, nullptr, nullptr,
                           nullptr, 0, 0, 0.05, 0.01, 0, nullptr, 0, nullptr),
              nullptr);
    std::string const message = rk_last_error();
    EXPECT_NE(message.find("reserves 'robot.arm'"), std::string::npos) << message;
    EXPECT_NE(message.find("joint1"), std::string::npos) << message;
    // The scenario for learning of the same package has no skill on the arm.
    std::filesystem::path const free = plugins / "PickAndPlace/scenarios/pick_and_place.rl.yaml";
    rk_pool* pool = rk_pool_open(free.c_str(), plugins.c_str(), nullptr, 2, 2, 1, nullptr, nullptr,
                                 nullptr, 0, 0, 0.05, 0.01, 0, nullptr, 0, nullptr);
    ASSERT_NE(pool, nullptr) << rk_last_error();
    ASSERT_EQ(rk_pool_reset(pool), RK_OK) << rk_last_error();
    for (int step = 0; step < 40; ++step)
    {
        ASSERT_EQ(rk_pool_step(pool), RK_OK) << rk_last_error();
    }
    rk_pool_close(pool);
}
