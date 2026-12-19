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

#include <gtest/gtest.h>

#include <cstdlib>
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
    rkv_view* view = rkv_offscreen_open(0);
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

    rk_view_maker const maker = rkv_maker(view);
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
TEST(ViewerCApi, NullViewIsHeadless)
{
    rk_view_maker const maker = rkv_maker(nullptr);
    EXPECT_EQ(maker.make, nullptr);
    rk_robot* arm = rk_robot_open(repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf").c_str(), 0, 0, 0, &maker);
    ASSERT_NE(arm, nullptr) << rk_last_error();
    rk_robot_close(arm);
    EXPECT_EQ(rkv_draw(nullptr, 0.0), RK_ERROR);
    rkv_close(nullptr);
}
