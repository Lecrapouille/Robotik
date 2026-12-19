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
    // The scene refers to the runtime and the world: it goes first, then
    // the runtime, then the world.
    m_scene.reset();
    m_runtime.reset();
    m_view.reset();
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
        std::filesystem::path urdf = p_model;
        if (!std::filesystem::exists(urdf))
        {
            Result<std::filesystem::path> resolved =
                AssetResolver::standard().resolve(p_model, ".");
            if (!resolved)
            {
                return failure(p_model + ": " + resolved.error());
            }
            urdf = resolved.take();
        }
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
        if (p_setup.view)
        {
            robot.m_view = p_setup.view(*robot.m_world);
        }
        robot.m_scene = std::make_unique<RobotScene>(
            *robot.m_world, *robot.m_runtime, robot.m_view.get());
        if (robot.m_view)
        {
            // No cell, so no world frame: an entity at the origin holds the
            // floor, which stays there when a free base walks away. It turns
            // as the robot does from its URDF (z up) to the world of the
            // view, as the frame of a cell does (RoboticCell::worldFrame).
            compages::world::Entity frame = robot.m_world->entity("world_frame");
            frame.rotation(robot.m_scene->getUrdfFrame());
            robot.m_view->start(frame, ViewFraming{});
            robot.m_view->record(robot.m_runtime->getTime());
        }
        return robot;
    }
    catch (std::exception const& error)
    {
        return failure(p_model + ": " + error.what());
    }
}

} // namespace robotik
