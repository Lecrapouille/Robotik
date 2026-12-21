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
//! a screen. A program that wants to see the simulation opens it with
//! @ref robotik::RenderedScene::maker as its @ref robotik::ViewMaker. The
//! simulator (robotik-sim), the window @ref robotik::Viewer and a test that
//! takes pictures without a screen show the same scene.
//!
//! @par Contract
//! - Promises: the scene draws what the world of the simulation holds (the
//!   URDF visuals of the links, @ref robotik::ecs::Shape,
//!   @ref robotik::ecs::ActorLook) and changes nothing in the simulation but
//!   the child entities that carry its meshes. The world is the same with
//!   and without it. librobotik-rt, core, simulation and the C
//!   interface never link librobotik-viewer: a program without a screen
//!   does not carry OpenGL. During a step, the hooks only change memory of
//!   the CPU (the paint of a sheet, the clip of a person, a bubble): the
//!   GPU work waits for @ref robotik::RenderedScene::render, so a step
//!   draws nothing.
//! - Expects: the view is given when the simulation is opened, with an
//!   OpenGL context current (@ref robotik::Viewer or
//!   @ref robotik::OffscreenGpu): Compages sends the meshes to the GPU when
//!   it loads them, at @ref robotik::RenderedScene::start, at
//!   @ref robotik::RenderedScene::update, and at each
//!   @ref robotik::RenderedScene::record that is not deferred, for the
//!   entities added since. The robot cameras are the exception to the rule above:
//!   when the scenario asks for their pictures (@c perception.fidelity
//!   @c sensed, doc/concepts/12-simulated-and-real-sensors.md), the robot
//!   needs them during the step, so the simulation steps on the thread of
//!   the OpenGL context, or the owner of a pool defers them
//!   (@ref robotik::SceneView::deferCameras). The view never decides
//!   whether a camera sees: a run is the same with and without it.
//! - Errors: a 3D file that cannot be read is written on the error output
//!   and not drawn (the contract of @ref robotik::SceneView); @ref
//!   robotik::RenderedScene::upload returns the GPU errors as a
//!   @ref robotik::Result.
//! - Not real time: it loads files and allocates; it runs on the host, not
//!   on the robot (doc/architecture/14-the-real-time-core.md).
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Scene/SceneView.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Sensors/Image.hpp"
#include "RobotIK/Viewer/RenderedCamera.hpp"

#include "Compages/Core/Vector.hpp"
#include "Compages/Renderer/Procedural/CanvasTexture.hpp"
#include "Compages/Renderer/Render/RenderTarget.hpp"
#include "Compages/Renderer/Scene/Scene.hpp"
#include "Compages/World/Controllers/ViewFrame.hpp"

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace robotik
{

namespace ecs
{
struct ActorLook;
struct Shape;
} // namespace ecs

// ****************************************************************************
//! The 3D view of a simulation, drawn by Compages: the implementation of
//! @ref robotik::SceneView that the simulator, the window
//! @ref robotik::Viewer and the tests use.
//!
//! Why one class: every program that shows a simulation must show the same
//! scene (the same light, floor and camera), so the scene is set up here
//! and not in each host.
//!
//! How: the constructor makes a Compages scene on the world of the
//! simulation, with a sun, a background and the camera of the view. The
//! simulation calls the hooks of @ref robotik::SceneView while it loads
//! (meshes, cameras, ground picture), then @ref start (floor and camera of
//! the view), then while it runs (paint, clips of the people, speech
//! bubbles). The host calls @ref update and @ref render when it wants a
//! picture, and only then is the GPU used.
//!
//! Limits: one view per world. The window, the size of the picture and the
//! mouse belong to the host (@ref robotik::Viewer is one).
//!
//! @code
//! // Opens a scenario with its 3D view, then takes a picture without a
//! // screen (an OpenGL context is current, robotik::OffscreenGpu).
//! robotik::RenderedScene* view = nullptr;
//! ROBOTIK_TRY_LET(run, robotik::StandaloneSimulation::open(
//!     file, nullptr, robotik::RenderedScene::maker({}, &view)));
//! run.step(robotik::Seconds(0.1));
//! ROBOTIK_TRY_LET(picture, view->takePicture(run.simulation().time(), 320, 240));
//! @endcode
// ****************************************************************************
class RenderedScene final: public SceneView
{
public:

    // *************************************************************************
    //! What the program asks of the view when it opens the simulation.
    // *************************************************************************
    struct Options
    {
        //! The font of the speech bubbles of the people (a TrueType file).
        //! Empty: the people say nothing visible.
        std::filesystem::path font{};
        //! The frame of each robot whose path the view draws (@ref setTrail):
        //! a link of the URDF, such as @c tool0. Empty: no path.
        std::string trail{};
        //! The most points a path keeps: the oldest go first. A point is kept
        //! when the frame moved by 1 mm or more since the last one.
        std::size_t trail_points = 2000;
    };

    //! The dark grey behind the scene (red, green, blue in 0..1): the
    //! robots and the floor grid stand out, and it matches the panels of
    //! the simulator.
    static constexpr std::array<float, 3> BACKGROUND{ 0.12F, 0.14F, 0.18F };

    // -------------------------------------------------------------------------
    //! Makes the Compages scene of @p_world, with its light, its background
    //! and the camera of the view. @p_world must outlive the scene.
    // -------------------------------------------------------------------------
    RenderedScene(compages::world::World& p_world, Options p_options);

    // -------------------------------------------------------------------------
    //! The maker to give to @c StandaloneSimulation::open,
    //! @c StandaloneMission::open or a @c SimulationEnvironment: the
    //! simulation makes the view on its world and owns it.
    //! @param p_options What the view does.
    //! @param p_made Receives the view when the simulation makes it, to draw
    //!   it later; null when not needed. It stays valid while the simulation
    //!   lives.
    // -------------------------------------------------------------------------
    [[nodiscard]] static ViewMaker maker(Options p_options,
                                         RenderedScene** p_made = nullptr);

    // -------------------------------------------------------------------------
    //! Moves the scene to the time of the simulation, before a picture: the
    //! routines of the world (the camera of the view turned by the mouse),
    //! the clips and the skins of the people, the transforms.
    //! @param p_now The time of the simulation: the clips play for the time
    //!   it moved since the last update (nothing while it is paused).
    //! @param p_frame The size of the picture and the input of the mouse and
    //!   the keys; its @c elapsed and @c total are set from @p_now.
    // -------------------------------------------------------------------------
    void update(Seconds p_now, compages::world::ViewFrame p_frame = {});

    // -------------------------------------------------------------------------
    //! Draws what the camera of the view sees into @p_target, after
    //! @ref upload. Call @ref update first.
    //! @return The first error of the GPU, if any.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> render(compages::renderer::RenderTarget& p_target);

    // -------------------------------------------------------------------------
    //! Same, into the render pass the host opened (a window): the picture
    //! takes the size of the pass.
    //! @return The first error of the GPU, if any.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> render();

    // -------------------------------------------------------------------------
    //! A picture of the camera of the view, without a window: the scene is
    //! moved to @p_now (@ref update), drawn and read back. Needs a current
    //! OpenGL context (@ref robotik::OffscreenGpu or a window). It waits for
    //! the GPU: for a report or an RL @c rgb_array, not for every step.
    //! @return The colours (RGB8, top row first), or the error of the GPU.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<Image> takePicture(Seconds p_now,
                                            std::uint32_t p_width,
                                            std::uint32_t p_height);

    // -------------------------------------------------------------------------
    //! Sends to the GPU what changed since the last call: everything the
    //! first time (meshes, textures), then the paint of the sheet. Cheap
    //! when nothing changed. @ref render, @ref takePicture and the robot
    //! cameras call it; a host that draws the Compages scene itself calls it
    //! before.
    //! @return The first error of the GPU, if any.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> upload();

    // -------------------------------------------------------------------------
    //! Draws the path that a frame of each robot follows, as a line of one
    //! colour per robot, to see where a tool went. The robot cameras never
    //! see it. The path starts again at a reset of the simulation, and the
    //! frame is found again on each robot of the world.
    //! @param p_frame A link of the URDF of the robots (@c tool0); empty:
    //!   no path. A robot without it draws none.
    //! @param p_points The most points of a path (@ref Options::trail_points).
    // -------------------------------------------------------------------------
    void setTrail(std::string p_frame, std::size_t p_points);

    // -------------------------------------------------------------------------
    //! Draws the three axes of @p_pose (X red, Y green, Z blue) until
    //! @ref clearMarks: a point a program asks the robot to reach. The robot
    //! cameras never see it.
    //! @param p_pose In the frame of the world of the simulation (z up).
    // -------------------------------------------------------------------------
    void addMark(Pose const& p_pose);

    // -------------------------------------------------------------------------
    //! Removes the axes of @ref addMark.
    // -------------------------------------------------------------------------
    void clearMarks();

    // -------------------------------------------------------------------------
    //! Marks @p_entity as a help for the operator (teach axes, waypoint
    //! markers): the view shows it, the robot cameras never see it, since it
    //! would fool the perception. Its other flags (no shadow) stay.
    // -------------------------------------------------------------------------
    static void overlay(compages::world::Entity p_entity);

    // --- The hooks of SceneView, called by the simulation --------------------

    void start(compages::world::Entity p_world_frame, ViewFraming const& p_framing) override;

    FrameSource* makeFrameSource(Camera& p_camera, compages::world::Entity p_link) override;
    void paintGround(Image const& p_image, Length p_width, Length p_height) override;
    bool openCanvas(compages::world::Entity p_parent, Length p_width, Length p_height) override;
    void ink(Length p_y, Length p_z, float p_red, float p_green, float p_blue) override;
    void animate(compages::world::Entity p_entity,
                 std::string const& p_clip,
                 Seconds p_fade,
                 bool p_loop,
                 LinearVelocity p_ground_speed) override;
    void say(compages::world::Entity p_entity,
             std::string const& p_text,
             Length p_height) override;
    void setShown(compages::world::Entity p_entity, bool p_shown) override;
    void record(Seconds p_now) noexcept override;
    void renderCameras() noexcept override;
    void deferCameras(bool p_deferred) noexcept override;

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

    //! The path of the trail frame of one robot.
    struct Trail
    {
        compages::world::Entity frame;
        //! In the frame of Compages, oldest first; capacity reserved.
        std::vector<compages::Vector3f> points;
    };

    //! @return The model of a person entity, or null.
    ActorModel* findActor(compages::world::Entity p_entity);
    //! Draws the entities of the world that no call drew yet: the URDF
    //! visuals, the shapes, the actors. Does nothing when the number of
    //! entities did not change since the last call (no allocation).
    void drawNew() noexcept;
    //! Adds the meshes of a box or an open bin to its entity.
    void drawShape(compages::world::Entity p_entity, ecs::Shape const& p_object);
    //! Hangs the glTF model of a person from its entity.
    void drawActor(compages::world::Entity p_entity, ecs::ActorLook const& p_look);
    //! Finds the trail frame on each robot of the world, and empties the
    //! paths.
    void findTrails();
    //! Queues the paths and the marks to the lines the next render draws.
    void drawHelps();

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
    //! The number of entities of the world after the last @ref drawNew.
    std::size_t m_living = 0;
    Options m_options;
    //! @ref record does not draw the cameras (@ref deferCameras).
    bool m_deferred = false;
    bool m_font_loaded = false;
    //! The scene was sent to the GPU once (@ref upload).
    bool m_uploaded = false;
    //! The paint changed since the last @ref upload.
    bool m_paint_dirty = false;
    //! The time of the last @ref update; unset before the first.
    std::optional<Seconds> m_last_update;
    //! The picture of @ref takePicture, kept between calls.
    compages::renderer::RenderTarget m_picture;
    //! The frame of the world given by @ref start: the marks are in it.
    compages::world::Entity m_world_frame;
    std::vector<Trail> m_trails;
    //! The time of the last @ref record: an earlier one is a reset.
    std::optional<Seconds> m_last_record;
    //! The poses of @ref addMark, in the world of the simulation.
    std::vector<Pose> m_marks;
};

} // namespace robotik
