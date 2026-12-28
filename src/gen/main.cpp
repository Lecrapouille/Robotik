// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file main.cpp
//! robotik-gen: writes the C++ header that sets up a robot, from its world
//! file (RobotSource.hpp). It runs on the computer that builds the program,
//! never on the robot. See doc/guides/compile-a-robot.md.
//!
//! Exit code: 0 when the header is written, 1 otherwise.
// ****************************************************************************

#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Cell/RobotSource.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <string_view>

static constexpr char const* USAGE =
    "Usage: robotik-gen <x.world.yaml> --output <file.hpp> [--robot <id>] "
    "[--assets <folder>]...\n"
    "  --output  the C++ header to write\n"
    "  --robot   id of the robot; not needed when the world has one\n"
    "  --assets  one more folder of asset packs\n";

// ****************************************************************************
//! What the command line asks for.
// ****************************************************************************
struct Options
{
    std::filesystem::path world;
    std::filesystem::path output;
    std::string robot;
    robotik::AssetResolver assets = robotik::AssetResolver::standard();
};

// -----------------------------------------------------------------------------
//! @return False when the command line is not complete.
static bool read(int p_count, char** p_args, Options& p_options)
{
    for (int i = 1; i < p_count; ++i)
    {
        std::string_view const word = p_args[i];
        if (!word.starts_with("--"))
        {
            if (!p_options.world.empty())
            {
                return false;
            }
            p_options.world = word;
            continue;
        }
        if (++i >= p_count)
        {
            return false;
        }
        if (word == "--output")
        {
            p_options.output = p_args[i];
        }
        else if (word == "--robot")
        {
            p_options.robot = p_args[i];
        }
        else if (word == "--assets")
        {
            p_options.assets.addRoot(p_args[i]);
        }
        else
        {
            return false;
        }
    }
    return !p_options.world.empty() && !p_options.output.empty();
}

// -----------------------------------------------------------------------------
static robotik::Result<void> generate(Options const& p_options)
{
    ROBOTIK_TRY_LET(world,
                    robotik::loadWorld(p_options.world, p_options.assets));
    std::string const origin = p_options.world.filename().string();
    ROBOTIK_TRY_LET(source,
                    robotik::writeRobotSource(world, p_options.robot, origin));
    for (std::string const& left_out : source.left_out)
    {
        std::cerr << origin << ": " << left_out
                  << " is not generated, add it in the program\n";
    }
    std::error_code ignored; // The write below says it better.
    std::filesystem::create_directories(p_options.output.parent_path(),
                                        ignored);
    std::ofstream file(p_options.output, std::ios::binary);
    file << source.text;
    file.close();
    return file ? robotik::success()
                : robotik::failure("cannot write " + p_options.output.string());
}

// -----------------------------------------------------------------------------
int main(int argc, char** argv)
{
    try
    {
        Options options;
        if (!read(argc, argv, options))
        {
            std::cerr << USAGE;
            return 1;
        }
        robotik::Result<void> const done = generate(options);
        if (!done)
        {
            std::cerr << "robotik-gen: " << done.error() << '\n';
        }
        return done ? 0 : 1;
    }
    catch (std::exception const& error)
    {
        std::cerr << "robotik-gen: " << error.what() << '\n';
        return 1;
    }
}
