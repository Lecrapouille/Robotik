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
//! a screen. A program that wants to see the simulation makes a view on its
//! world and attaches it to the feed of the simulation
//! (@ref robotik::SceneFeed), before the first step or later. The
//! simulator (robotik-sim), the window @ref robotik::Viewer and a test that
//! takes pictures without a screen show the same scene.
//!
//! @par Contract
//! - Promises: the scene draws what the world of the simulation holds (the
//!   URDF visuals of the links, @ref robotik::ecs::Shape,
//!   @ref robotik::ecs::ActorLook) and changes nothing in the simulation but
//!   the child entities that carry its meshes, and the sources of the
//!   robot cameras that wait for pictures. The world is the same with and
//!   without it. librobotik-rt, core, simulation and the C
//!   interface never link librobotik-viewer: a program without a screen
//!   does not carry OpenGL. After a step, the view reads what changed in the
//!   world (the paint of a sheet, the clip of a person, a bubble) into
//!   memory of the CPU: the GPU work waits for
//!   @ref robotik::RenderedScene::render, so a step draws nothing.
//! - Expects: an OpenGL context current (@ref robotik::Viewer or
//!   @ref robotik::OffscreenGpu) when the view attaches, updates and
//!   follows a step that is not deferred: Compages sends the meshes to the
//!   GPU when it loads them, for the entities added since. The robot
//!   cameras are the exception to the rule above:
//!   when the scenario asks for their pictures (@c perception.fidelity
//!   @c sensed, doc/concepts/12-simulated-and-real-sensors.md), the robot
//!   needs them during the step, so the simulation steps on the thread of
//!   the OpenGL context, or the owner of a pool defers them
//!   (@ref robotik::SceneFeed::setDeferred). The view never decides
//!   whether a camera sees: a run is the same with and without it.
//! - Errors: a 3D file that cannot be read is written on the error output
//!   and not drawn; @ref
//!   robotik::RenderedScene::upload returns the GPU errors as a
//!   @ref robotik::Result.
//! - Not real time: it loads files and allocates; it runs on the host, not
//!   on the robot (doc/architecture/14-the-real-time-core.md).
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Scene/SceneFeed.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Sensors/Image.hpp"
#include "RobotIK/Viewer/RenderedCamera.hpp"

#include "Compages/Core/NotCopiable.hpp"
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
#include <string>
#include <vector>

namespace robotik
{

class Camera;
class FrameSource;

namespace ecs
{
struct ActorLook;
struct GroundPicture;
struct Shape;
} // namespace ecs

// ****************************************************************************
//! The 3D view of a simulation, drawn by Compages: what the simulator, the
//! window @ref robotik::Viewer, the C interface and the tests use.
//!
//! Why one class: every program that shows a simulation must show the same
//! scene (the same light, floor and camera), so the scene is set up here
//! and not in each host.
//!
//! How: the constructor makes a Compages scene on a world, with a sun, a
//! background and the camera of the view. @ref attach joins the feed of a
//! simulation (@ref robotik::SceneFeed): the view draws what the world holds
//! (robots, objects, people, a painted ground, a sheet), puts its floor and
//! its camera, gives their pictures to the robot cameras that wait for
//! some, and follows each step. It may attach before the first step or
//! while the simulation runs, and @ref detach at any time. The host calls
//! @ref update and @ref render when it wants a picture, and only then is the
//! GPU used.
//!
//! Limits: one view per world at a time, since the meshes a view adds to the
//! world belong to its GPU resources: a second view on the same world throws.
//! A view destroyed takes back from the world what it put there (meshes,
//! floor, light, cameras, its marks on the entities drawn), so the next view
//! draws the whole world again. The window, the size of the picture and the
//! mouse belong to the host (@ref robotik::Viewer is one). A view that
//! detaches from a scenario that reads pictures leaves its cameras without
//! pictures: the run is no longer the same. When the simulation closes
//! first, the view detaches and draws nothing more.
//!
//! @code
//! // Opens a scenario headless, then watches it and takes a picture without
//! // a screen (an OpenGL context is current, robotik::OffscreenGpu).
//! ROBOTIK_TRY_LET(run, robotik::StandaloneSimulation::open(file));
//! robotik::RenderedScene view(run.getWorld());
//! view.attach(run.getFeed());
//! run.step(robotik::Seconds(0.1));
//! ROBOTIK_TRY_LET(picture, view.takePicture(run.simulation().time(), 320, 240));
//! @endcode
// ****************************************************************************
class RenderedScene final: private compages::NotCopiable
{
public:

    //! Maximum number of points kept by default for each path.
    static constexpr std::size_t DEFAULT_TRAIL_POINTS = 2000;

    // *************************************************************************
    //! The same path settings apply to a single scene or to all tiles.
    // *************************************************************************
    struct TrailSettings
    {
        std::string frame; //!< URDF link to follow. Empty disables the path.
        std::size_t max_points = DEFAULT_TRAIL_POINTS; //!< History per robot.
    };

    //! The dark grey behind the scene (red, green, blue in 0..1): the
    //! robots and the floor grid stand out, and it matches the panels of
    //! the simulator.
    static constexpr std::array<float, 3> BACKGROUND{ 0.12F, 0.14F, 0.18F };

    // -------------------------------------------------------------------------
    //! Makes the Compages scene of @p_world, with its light, its background
    //! and the camera of the view. @p_world must outlive the scene, unless
    //! the view is attached to the feed of its simulation, which closes it.
    //! @throws std::logic_error when another view lives on @p_world.
    // -------------------------------------------------------------------------
    explicit RenderedScene(compages::world::World& p_world);
    //! Detaches (@ref detach), then removes from the world what the view put
    //! there, unless the world is gone (the simulation closed first).
    ~RenderedScene();

    // -------------------------------------------------------------------------
    //! Watches a simulation: draws what its world holds, puts the floor and
    //! the camera of the view where the feed says (@ref
    //! SceneFeed::getFraming), gives their pictures to
    //! the robot cameras of the feed that have none, then follows each step
    //! (paths of the tools, camera pictures, entities added). Call it on the
    //! thread of the OpenGL context, between two steps. A view already
    //! attached detaches first.
    //! @param p_feed The feed of the simulation (@c RoboticCell::getFeed,
    //!   @c StandaloneSimulation::getFeed, @c StandaloneRobot::getFeed).
    //! @throws std::logic_error when the feed is not on the world of the
    //!   view, or when the simulation of the view closed.
    // -------------------------------------------------------------------------
    void attach(SceneFeed& p_feed);

    // -------------------------------------------------------------------------
    //! Stops watching: the steps are no longer followed and the robot cameras
    //! this view fed lose their pictures. What it drew stays in the world, so
    //! a view attached again draws at once. Does nothing when not attached.
    // -------------------------------------------------------------------------
    void detach();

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
    //! Selects a TrueType font for speech bubbles before @ref attach.
    //! An empty path hides the bubbles. The first actor loads the font.
    //! @throws std::logic_error if attached or the font is already loaded.
    // -------------------------------------------------------------------------
    void setFont(std::filesystem::path p_font);

    // -------------------------------------------------------------------------
    //! Draws the path that a frame of each robot follows, as a line of one
    //! colour per robot, to see where a tool went. The robot cameras never
    //! see it. The path starts again at a reset of the simulation, and the
    //! frame is found again on each robot of the world.
    //! @param p_frame A link of the URDF of the robots (@c tool0); empty:
    //!   no path. A robot without it draws none.
    //! @param p_points Maximum points per path (at least two).
    // -------------------------------------------------------------------------
    void setTrail(std::string p_frame, std::size_t p_points = DEFAULT_TRAIL_POINTS);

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

    // --- Getters ------------------------------------------------------------

    //! True while the view follows a simulation (@ref attach).
    [[nodiscard]] bool isAttached() const
    {
        return m_feed != nullptr;
    }

    //! True when the world painted its ground (no floor grid then).
    [[nodiscard]] bool hasGround() const
    {
        return m_grounded;
    }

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
        //! What the view applied of the state of the actor: the clip, the
        //! words of the bubble, shown or hidden.
        std::string clip;
        std::string says;
        bool shown = true;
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
    //! Puts the floor and the camera of the view (@ref attach).
    void start(compages::world::Entity p_world_frame, ViewFraming const& p_framing);
    //! @return The source of the pictures of a robot camera, owned here.
    FrameSource* makeFrameSource(Camera& p_camera, compages::world::Entity p_link);
    //! After each step (@ref SceneFeed::stepped): the paths, the entities
    //! added, the camera pictures unless the feed defers them.
    void record(Seconds p_now) noexcept;
    //! Draws the pictures the robot cameras asked for, at the poses of now.
    void renderCameras() noexcept;
    //! The simulation closes: let go of the feed and of the world.
    void close() noexcept;
    //! Removes from the world what the view put there: the entities it made
    //! and its marks on the entities it drew.
    void release() noexcept;
    //! Keeps @p_entity, made by the view, to remove it at @ref release.
    compages::world::Entity own(compages::world::Entity p_entity);
    //! Draws the URDF visuals not drawn yet, and keeps what it made.
    void drawLinks();
    //! Lays the picture of the ground on the floor.
    void drawGround(ecs::GroundPicture const& p_ground);
    //! Applies the state of the people (clip, bubble, shown) and the new dots
    //! of ink of the sheet.
    void applyChanges() noexcept;
    //! Opens the sheet on the +X face of @p_parent.
    bool openSheet(compages::world::Entity p_parent, Length p_width, Length p_height);
    //! Plays a clip on a person.
    void animate(compages::world::Entity p_entity,
                 std::string const& p_clip,
                 Seconds p_fade,
                 bool p_loop,
                 LinearVelocity p_ground_speed);
    //! Shows the words of a person in a bubble; empty: no bubble.
    void say(compages::world::Entity p_entity, std::string const& p_text, Length p_height);
    //! Finds the trail frame on each robot of the world, and empties the
    //! paths.
    void findTrails();
    //! Queues the paths and the marks to the lines the next render draws.
    void drawHelps();

    std::unique_ptr<compages::renderer::Scene> m_scene;
    //! The world of the scene, while it lives (null after @ref close).
    compages::world::World* m_world = nullptr;
    //! The entities the view made in the world (roots of what it added):
    //! removed with their children at @ref release.
    std::vector<compages::world::EntityId> m_owned;
    //! The entities of the simulation the view marked as drawn.
    std::vector<compages::world::EntityId> m_marked;
    compages::world::Entity m_view_camera;
    //! The floor grid, made at the first @ref attach only.
    compages::world::Entity m_floor;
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
    //! The first actor loads this font for speech bubbles.
    std::filesystem::path m_font;
    //! Kept across attachments so each robot can find its link again.
    TrailSettings m_trail;
    //! The feed followed, or null (@ref attach).
    SceneFeed* m_feed = nullptr;
    ScopedConnection<Seconds> m_on_step;
    ScopedConnection<> m_on_render;
    ScopedConnection<> m_on_close;
    //! The robot cameras this view gave a source: they lose it at
    //! @ref detach.
    std::vector<Camera*> m_fed;
    //! The entity of the sheet, and the dots of ink already drawn on it.
    compages::world::EntityId m_canvas{};
    std::size_t m_inked = 0;
    //! The simulation closed: the world is gone, nothing is drawn.
    bool m_closed = false;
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
