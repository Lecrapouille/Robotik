// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file main.cpp
//! robotik-gen: writes the C++ header that sets up a robot or a cell, from its world
//! file (RobotSource.hpp). It runs on the computer that builds the program,
//! never on the robot. See doc/guides/compile-a-robot.md.
//!
//! Exit code: 0 when the header is written, 1 otherwise.
// ****************************************************************************

#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Cell/RobotSource.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <algorithm>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

static constexpr char const* USAGE =
    "Usage: robotik-gen <x.world.yaml> --output <file.hpp> [options]\n"
    "  --output <file.hpp>  the C++ header to write\n"
    "  --robot <id>         the robot; not needed when the world has one\n"
    "  --cell               all the robots of the world, in cells::<id of the\n"
    "                       world>, in place of one robot\n"
    "  --namespace <name>   its namespace in robots:: or cells::, in place of "
    "its id\n"
    "  --depfile <file.d>   the files it comes from, as a rule for make\n"
    "  --assets <folder>    one more folder of asset packs\n"
    "  --strict             refuse a robot with a part that the header does "
    "not\n"
    "                       have\n";

// ****************************************************************************
//! What the command line asks for.
// ****************************************************************************
struct Options
{
    std::filesystem::path world;
    std::filesystem::path output;
    std::filesystem::path depfile;
    std::string robot;
    std::string name_space;
    bool strict = false;
    bool cell = false;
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
        if (word == "--strict")
        {
            p_options.strict = true;
            continue;
        }
        if (word == "--cell")
        {
            p_options.cell = true;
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
        else if (word == "--namespace")
        {
            p_options.name_space = p_args[i];
        }
        else if (word == "--depfile")
        {
            p_options.depfile = p_args[i];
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
    return !p_options.world.empty() && !p_options.output.empty() &&
           !(p_options.cell && !p_options.robot.empty());
}

// -----------------------------------------------------------------------------
static robotik::Result<void> write(std::filesystem::path const& p_file,
                                   std::string const& p_text)
{
    std::error_code ignored; // The write below says it better.
    std::filesystem::create_directories(p_file.parent_path(), ignored);
    std::ofstream file(p_file, std::ios::binary);
    file << p_text;
    file.close();
    return file ? robotik::success()
                : robotik::failure("cannot write " + p_file.string());
}

// -----------------------------------------------------------------------------
//! @return The world, the files of the robot, and the pack.yaml that gave each
//!   of them its name.
static std::vector<std::filesystem::path>
filesOf(Options const& p_options, robotik::RobotSource const& p_source)
{
    std::vector<std::filesystem::path> files{ p_options.world };
    auto const add = [&files](std::filesystem::path const& p_file)
    {
        if (std::ranges::find(files, p_file) == files.end())
        {
            files.push_back(p_file);
        }
    };
    for (std::filesystem::path const& file : p_source.files)
    {
        add(file);
        for (robotik::AssetPack const& pack : p_options.assets.packs())
        {
            auto const [end, rest] = std::ranges::mismatch(pack.root, file);
            if (end == pack.root.end())
            {
                add(pack.root / "pack.yaml");
            }
        }
    }
    return files;
}

// -----------------------------------------------------------------------------
static robotik::Result<void> generate(Options const& p_options)
{
    ROBOTIK_TRY_LET(world,
                    robotik::loadWorld(p_options.world, p_options.assets));
    std::string const origin = p_options.world.filename().string();
    ROBOTIK_TRY_LET(
        source,
        p_options.cell
            ? robotik::writeCellSource(
                  world, p_options.world.generic_string(), p_options.name_space)
            : robotik::writeRobotSource(
                  world, p_options.robot, origin, p_options.name_space));
    if (p_options.strict && !source.left_out.empty())
    {
        return robotik::failure(origin + ": " + source.left_out.front() +
                                " is not generated (--strict)");
    }
    for (std::string const& left_out : source.left_out)
    {
        std::cerr << origin << ": " << left_out
                  << " is not generated, add it in the program\n";
    }
    if (!p_options.depfile.empty())
    {
        ROBOTIK_TRY(write(p_options.depfile,
                          robotik::writeMakeRule(p_options.output,
                                                 filesOf(p_options, source))));
    }
    return write(p_options.output, source.text);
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
