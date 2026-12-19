// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RenderedScene.hpp
//! Draws a simulation in 3D with Compages: the meshes of the robots, the
//! objects, the people, the floor, the light and the pictures of the robot
//! cameras.
//!
//! The simulation library never draws, so that it runs on a server without
//! a screen. A program that wants to see the simulation makes a
//! @ref robotik::RenderedScene and gives it to the simulation as its
//! @ref robotik::SceneView. The simulator (robotik-sim) does it; any other
//! program can do the same and see the same scene.
//!
//! @par Contract
//! - Promises: the scene draws what the simulation tells it, and changes
//!   nothing in the simulation. librobotik-rt, core, simulation and the C
//!   interface never link librobotik-viewer: a program without a screen
//!   does not carry OpenGL.
//! - Expects: the view is given when the simulation is built (meshes are
//!   loaded with the world, not later), and the OpenGL context is current
//!   on the thread that steps the simulation (the hooks @c ink, @c animate
//!   and the camera captures use the GPU during the step).
//! - Errors: a 3D file that cannot be read throws @c std::runtime_error
//!   (the contract of @ref robotik::SceneView); @ref
//!   robotik::RenderedScene::prepare returns the GPU errors as a
//!   @ref robotik::Result.
//! - Not real time: it loads files and allocates; it runs on the host, not
//!   on the robot (doc/architecture/14-the-real-time-core.md).
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Scene/SceneView.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Viewer/RenderedCamera.hpp"

#include "Compages/Core/Vector.hpp"
#include "Compages/Renderer/Procedural/CanvasTexture.hpp"
#include "Compages/Renderer/Scene/Scene.hpp"

#include <array>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace robotik
{

struct PluginPackage;

// ****************************************************************************
//! The 3D view of a simulation, drawn by Compages: the implementation of
//! @ref robotik::SceneView that the simulator uses.
//!
//! Why one class: the simulator, a small program with a window and a test
//! that draws offscreen must show the same scene (the same light, floor and
//! camera), so the scene is set up here and not in each host.
//!
//! How: the constructor makes a Compages scene on the world of the
//! simulation, with a sun, a background and the camera of the view. The
//! simulation then calls the hooks of @ref robotik::SceneView while it
//! loads (meshes, cameras, ground picture) and while it runs (paint, clips
//! of the people, speech bubbles). After the simulation is built, the host
//! calls @ref frame (floor and camera of the view) and @ref prepare.
//!
//! Limits: one view per world. The drawing itself (the window, the size of
//! the picture, the mouse) belongs to the host: it calls
//! @c getScene().render(getViewCamera(), target).
//!
//! @code
//! // A world, its 3D view, then the simulation that draws into it.
//! compages::world::World world;
//! robotik::RenderedScene view(world);
//! robotik::Simulation simulation(world, std::move(scenario), &view, logic);
//! view.frame(simulation.cell().worldFrame(), robotik::framingOf(package));
//! robotik::require(view.prepare());
//! // At each frame of the window:
//! view.getScene().render(view.getViewCamera(), target);
//! @endcode
// ****************************************************************************
class RenderedScene final: public SceneView
{
public:

    // *************************************************************************
    //! Where the camera of the view looks from, and what the scene shows
    //! around the robots. The values are in the frame of the scene, Y up.
    //! A plugin gives its own in the @c host.view section of plugin.yaml
    //! (@ref robotik::framingOf).
    // *************************************************************************
    struct Framing
    {
        //! The position of the camera at the start.
        Vector3m eye{ Length(1.6), Length(1.2), Length(1.6) };
        //! The point the camera turns around and looks at.
        Vector3m target{ Length(0.35), Length(0.15), Length(0.0) };
        //! The closest and the farthest the mouse wheel brings the camera to
        //! its target: a few centimetres to a few metres for a robot cell.
        Length closest{ 0.15 };
        Length farthest{ 20.0 };
        //! What the camera draws, from its near plane to its far plane;
        //! unset: the defaults of Compages.
        std::optional<Length> near_plane;
        std::optional<Length> far_plane;
        //! The colour of the background (red, green, blue in 0..1); unset:
        //! @ref BACKGROUND.
        std::optional<compages::Vector3f> background;
        //! Draw a grid on the floor when the world paints no ground: the
        //! distances and the heights are read at a glance.
        bool floor = true;
    };

    //! The dark grey behind the scene (red, green, blue in 0..1): the
    //! robots and the floor grid stand out, and it matches the panels of
    //! the simulator.
    static constexpr std::array<float, 3> BACKGROUND{ 0.12F, 0.14F, 0.18F };

    // -------------------------------------------------------------------------
    //! Makes the Compages scene of @p_world, with its light, its background
    //! and the camera of the view. @p_world must outlive the scene.
    // -------------------------------------------------------------------------
    explicit RenderedScene(compages::world::World& p_world);

    // -------------------------------------------------------------------------
    //! Puts the floor and the camera of the view in place. Call it once,
    //! after the simulation is built: a world that paints its ground
    //! (@ref paintGround) gets no grid.
    //! @param p_world_frame The entity of the world frame
    //!   (@c RoboticCell::worldFrame): the floor stays there when a robot
    //!   with a floating base moves.
    // -------------------------------------------------------------------------
    void frame(compages::world::Entity p_world_frame, Framing const& p_framing);

    // -------------------------------------------------------------------------
    //! Sends the meshes and the textures to the GPU. Call it after
    //! @ref frame, with the OpenGL context current.
    //! @return The first error of the GPU, if any.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> prepare();

    // -------------------------------------------------------------------------
    //! The font of the speech bubbles of the people (a TrueType file).
    //! Without one, the people say nothing visible. Call it before the
    //! simulation is built.
    // -------------------------------------------------------------------------
    void setFont(std::filesystem::path const& p_font);

    // -------------------------------------------------------------------------
    //! Marks @p_entity as a help for the operator (teach axes, waypoint
    //! markers): the view shows it, the robot cameras never see it, since it
    //! would fool the perception. Its other flags (no shadow) stay.
    // -------------------------------------------------------------------------
    static void overlay(compages::world::Entity p_entity);

    // --- The hooks of SceneView, called by the simulation --------------------

    compages::world::Entity loadRobot(compages::world::World& p_world,
                                      std::filesystem::path const& p_urdf) override;
    compages::world::Entity loadModel(compages::world::World& p_world,
                                      std::filesystem::path const& p_urdf) override;
    void drawObject(compages::world::Entity p_entity, ecs::Shape const& p_object) override;
    FrameSource* makeFrameSource(Camera& p_camera, compages::world::Entity p_link) override;
    void paintGround(Image const& p_image, Length p_width, Length p_height) override;
    bool openCanvas(compages::world::Entity p_parent, Length p_width, Length p_height) override;
    void ink(Length p_y, Length p_z, float p_red, float p_green, float p_blue) override;
    void drawActor(compages::world::Entity p_entity,
                   std::filesystem::path const& p_model,
                   Radians p_yaw,
                   double p_scale) override;
    void animate(compages::world::Entity p_entity,
                 std::string const& p_clip,
                 Seconds p_fade,
                 bool p_loop,
                 LinearVelocity p_ground_speed) override;
    void say(compages::world::Entity p_entity,
             std::string const& p_text,
             Length p_height) override;
    void setShown(compages::world::Entity p_entity, bool p_shown) override;

    [[nodiscard]] bool hasGround() const override
    {
        return m_grounded;
    }

    // --- Getters ------------------------------------------------------------

    //! The Compages scene: the host draws it, picks in it and adds its own
    //! helps (@ref overlay).
    [[nodiscard]] compages::renderer::Scene& getScene()
    {
        return *m_scene;
    }

    //! The camera of the view, turned by the mouse (a Compages @c Rig).
    [[nodiscard]] compages::world::Entity getViewCamera() const
    {
        return m_view_camera;
    }

    //! The robot cameras drawn by this scene, in the order the world made
    //! them.
    [[nodiscard]] std::vector<std::unique_ptr<RenderedCamera>> const& getCameras() const
    {
        return m_cameras;
    }

private:

    //! The model of a person and what was measured on its clips.
    struct ActorModel
    {
        compages::world::Entity model;
        //! The entity of the speech bubble, above the head.
        compages::world::Entity bubble;
        //! The ground speed of each walk or run clip (m/s), measured once.
        std::map<std::string, double, std::less<>> strides;
        //! The clips the model does not have: asked once, not again.
        std::set<std::string, std::less<>> missing;
        compages::Vector3f scale{ 1.0F, 1.0F, 1.0F };
    };

    //! @return The model of a person entity, or null.
    ActorModel* findActor(compages::world::Entity p_entity);

    std::unique_ptr<compages::renderer::Scene> m_scene;
    compages::world::Entity m_view_camera;
    std::vector<std::unique_ptr<RenderedCamera>> m_cameras;
    bool m_grounded = false;
    std::filesystem::path m_ground_file;
    compages::renderer::CanvasTexture m_paint;
    compages::world::Entity m_sheet;
    double m_sheet_width = 1.0;
    double m_sheet_height = 1.0;
    bool m_sheet_ready = false;
    std::map<compages::world::EntityId, ActorModel> m_actors;
    std::filesystem::path m_font;
    bool m_font_loaded = false;
};

// -----------------------------------------------------------------------------
//! The framing that a plugin asks in the @c host.view section of its
//! plugin.yaml; the default framing when @p_package is null or has none.
// -----------------------------------------------------------------------------
[[nodiscard]] RenderedScene::Framing framingOf(PluginPackage const* p_package);

} // namespace robotik
