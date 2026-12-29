// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. See LICENSING.md for details.

// ****************************************************************************
//! @file JointHistoryTests.cpp
//! Checks the samples of the Joint plots panel and their CSV export.
// ****************************************************************************

#include "App.hpp"

#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
TEST(JointHistory, RecordsReferenceJerkAndSavesCsv)
{
    robotik::StandaloneRobot arm = robotik::require(robotik::StandaloneRobot::open(
        "robotik.robots.generic.arm6.robot_6axis"));
    robotik::JointSet& joints = arm.robot().getJoints();
    JointHistory history;
    joints.follow(0, 0.2, 0.5, 1.0);
    for (int i = 1; i <= 50; ++i)
    {
        arm.step(0.01_s);
        history.record(arm.robot(), robotik::Seconds(0.01 * i));
    }
    ASSERT_EQ(history.count, 50U);
    std::size_t const last = history.latest();
    EXPECT_FLOAT_EQ(history.reference_position[0][last], 0.2F);
    EXPECT_FLOAT_EQ(history.reference_velocity[0][last], 0.5F);
    EXPECT_FLOAT_EQ(history.reference_acceleration[0][last], 1.0F);
    EXPECT_EQ(history.jerk.size(), joints.countJoints());

    std::filesystem::path const path =
        std::filesystem::temp_directory_path() / "robotik_joint_history.csv";
    EXPECT_EQ(history.saveCsv(joints, path), "");
    std::ifstream file(path);
    std::string header;
    std::getline(file, header);
    EXPECT_EQ(header.rfind("time," + joints.getName(0) + ".position,", 0), 0U);
    EXPECT_NE(header.find(".jerk"), std::string::npos);
    EXPECT_NE(header.find(".reference_acceleration"), std::string::npos);
    int lines = 0;
    for (std::string line; std::getline(file, line);)
    {
        ++lines;
    }
    EXPECT_EQ(lines, 50);
    file.close(); // Windows removes no open file.
    std::filesystem::remove(path);
    EXPECT_NE(history.saveCsv(joints, "/no/such/folder/x.csv"), "");
}
