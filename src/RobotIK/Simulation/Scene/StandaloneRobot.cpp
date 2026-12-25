// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"

#include "RobotIK/Simulation/Assets/AssetResolver.hpp"

#include <exception>

namespace robotik
{

// ----------------------------------------------------------------------------
StandaloneRobot::StandaloneRobot()
    : m_world(std::make_unique<compages::world::World>())
{
}

// ----------------------------------------------------------------------------
StandaloneRobot::~StandaloneRobot()
{
    // The views let go of the world first; the scene refers to the runtime
    // and the world: it goes next, then the runtime, then the world.
    m_feed.reset();
    m_scene.reset();
    m_runtime.reset();
}

// ----------------------------------------------------------------------------
Result<StandaloneRobot> StandaloneRobot::open(std::string const& p_model)
{
    return open(p_model, Setup{});
}

// ----------------------------------------------------------------------------
Result<StandaloneRobot> StandaloneRobot::open(std::string const& p_model,
                                              Setup const& p_setup)
{
    // Robot model readers report invalid files through exceptions. Convert
    // those exceptions to error messages at this boundary.
    try
    {
        AssetResolver const assets = AssetResolver::standard();
        std::filesystem::path urdf = p_model;
        if (!std::filesystem::exists(urdf))
        {
            Result<std::filesystem::path> resolved = assets.resolve(p_model, ".");
            if (!resolved)
            {
                return failure(p_model + ": " + resolved.error());
            }
            urdf = resolved.take();
        }
        // Absolute mesh paths (asset://, package://...), as a world does.
        Result<std::filesystem::path> prepared = assets.prepareModel(urdf);
        if (!prepared)
        {
            return failure(prepared.error());
        }
        urdf = prepared.take();
        StandaloneRobot robot;
        robot.m_runtime = std::make_unique<RobotRuntime>(urdf, p_setup.tool);
        if (p_setup.backend)
        {
            robot.m_runtime->connect(p_setup.backend(urdf, p_setup.tool));
        }
        else if (p_setup.physics)
        {
            auto backend = std::make_unique<MujocoBackend>(*p_setup.physics);
            (void)backend->loadRobot(urdf, p_setup.tool);
            robot.m_runtime->connect(std::move(backend));
        }
        robot.m_runtime->hold(p_setup.home);
        robot.m_scene = std::make_unique<RobotScene>(*robot.m_world, *robot.m_runtime);
        // No cell, so no world frame: an entity at the origin holds the
        // floor of a view, which stays there when a free base walks away. It
        // turns as the robot does from its URDF (z up) to the world of the
        // view, as the frame of a cell does (RoboticCell::worldFrame).
        compages::world::Entity frame = robot.m_world->entity("world_frame");
        frame.rotation(robot.m_scene->getUrdfFrame());
        robot.m_feed = std::make_unique<SceneFeed>(*robot.m_world);
        robot.m_feed->setFrame(frame);
        return robot;
    }
    catch (std::exception const& error)
    {
        return failure(p_model + ": " + error.what());
    }
}

} // namespace robotik
