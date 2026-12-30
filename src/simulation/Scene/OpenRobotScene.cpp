// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "RobotIK/Simulation/Assets/AssetResolver.hpp"

#include <exception>

#include "Compages/World/World.hpp"

namespace robotik
{

// ----------------------------------------------------------------------------
Result<std::unique_ptr<RobotScene>> RobotScene::open(std::string const& p_model)
{
    return open(p_model, Setup{});
}

// ----------------------------------------------------------------------------
Result<std::unique_ptr<RobotScene>> RobotScene::open(std::string const& p_model,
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
            ROBOTIK_TRY_LET(resolved,
                            within(p_model, assets.resolve(p_model, ".")));
            urdf = std::move(resolved);
        }
        // Absolute mesh paths (asset://, package://...), as a world does.
        ROBOTIK_TRY_LET(prepared, assets.prepareModel(urdf));
        urdf = std::move(prepared);
        auto world = std::make_unique<compages::world::World>();
        auto runtime = std::make_unique<RobotRuntime>(urdf, p_setup.tool);
        // The devices first: a backend reads them when it is connected.
        if (p_setup.devices)
        {
            p_setup.devices(*runtime);
        }
        if (p_setup.backend)
        {
            runtime->connect(p_setup.backend(urdf, p_setup.tool));
        }
        else if (p_setup.physics)
        {
            auto backend = std::make_unique<MujocoBackend>(*p_setup.physics);
            (void)backend->loadRobot(urdf, p_setup.tool);
            runtime->connect(std::move(backend));
        }
        runtime->hold(p_setup.home);
        auto robot = std::make_unique<RobotScene>(*world, *runtime);
        robot->m_owned_world = std::move(world);
        robot->m_owned_runtime = std::move(runtime);

        // No cell, so no world frame: an entity at the origin holds the
        // floor of a view, which stays there when a free base walks away. It
        // turns as the robot does from its URDF (z up) to the world of the
        // view, as the frame of a cell does (SimulatedCell::worldFrame).
        compages::world::Entity frame = robot->m_world.entity("world_frame");
        frame.rotation(robot->urdfFrame());
        robot->m_feed = std::make_unique<SceneFeed>(robot->m_world);
        robot->m_feed->setFrame(frame);
        // What open returns is ready: the caller only steps it.
        ROBOTIK_TRY(within(p_model, robot->m_runtime.activate()));
        return robot;
    }
    catch (std::exception const& error)
    {
        return failure(p_model + ": " + error.what());
    }
}

// ----------------------------------------------------------------------------
SceneFeed& RobotScene::feed()
{
    if (!m_feed)
    {
        throw std::logic_error("A robot in a cell uses the cell feed");
    }
    return *m_feed;
}

} // namespace robotik
