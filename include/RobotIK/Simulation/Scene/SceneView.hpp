// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file SceneView.hpp
//! Adds pictures to a simulation: 3D models, camera images and the floor image.
//!
//! The simulation works without it (headless): a graphical host implements
//! these hooks, the library only calls them when a view is given.
//!
//! Why an interface: a CI server, a reinforcement-learning run and a test
//! have no screen and no graphics card. The core calls these hooks; only the
//! simulator links the code that draws (doc/architecture/12-hosts-and-plugins.md).
//!
//! @par Contract
//! - Promises: every call may be skipped: a null @ref robotik::SceneView is a
//!   headless run and the simulation does not change.
//! - Expects: the simulation calls the view after it changed the world, never
//!   the reverse.
//! - Errors: a 3D file that cannot be loaded throws @c std::runtime_error.
//! - The view is chosen when the simulation is opened (@ref robotik::ViewMaker),
//!   never attached later: the meshes are loaded with the world.
// ****************************************************************************

#pragma once

#include "Compages/World/Import/UrdfLoader.hpp"
#include "Compages/World/Entity.hpp"
#include "RobotIK/Common/Math.hpp"

#include <array>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace compages::world
{
class World;
}

namespace robotik
{

class Camera;
class FrameSource;
class Image;

namespace ecs
{
struct Shape;
}

// ****************************************************************************
//! Where the camera of a 3D view looks from, and what the view shows around
//! the robots. A plugin gives its own in the @c host.view section of its
//! plugin.yaml (@ref robotik::framingOf); the values are in the frame of the
//! view, Y up.
//!
//! Why data in the simulation library: the package that asks the framing and
//! the view that applies it are in two libraries that do not see each other;
//! @ref robotik::SceneView::start carries it from one to the other.
// ****************************************************************************
struct ViewFraming
{
    //! The position of the camera at the start.
    Vector3m eye{ Length(1.6), Length(1.2), Length(1.6) };
    //! The point the camera turns around and looks at.
    Vector3m target{ Length(0.35), Length(0.15), Length(0.0) };
    //! The closest and the farthest the mouse wheel brings the camera to its
    //! target: a few centimetres to a few metres for a robot cell.
    Length closest{ 0.15 };
    Length farthest{ 20.0 };
    //! What the camera draws, from its near plane to its far plane; unset:
    //! the defaults of the view.
    std::optional<Length> near_plane{};
    std::optional<Length> far_plane{};
    //! The colour of the background (red, green, blue in 0..1); unset: the
    //! colour of the view.
    std::optional<std::array<float, 3>> background{};
    //! Draw a grid on the floor when the world paints no ground: the
    //! distances and the heights are read at a glance.
    bool floor = true;
};

class SceneView;

//! Makes the view of a simulation on its ECS world, when the simulation is
//! opened (@c StandaloneSimulation::open, @c StandaloneMission::open, a
//! @c SimulationEnvironment). The simulation owns the view it gets; an empty
//! maker opens it headless. A drawing library gives one
//! (@c RenderedScene::maker in librobotik-viewer), so that the simulation
//! library never links it.
using ViewMaker =
    std::function<std::unique_ptr<SceneView>(compages::world::World&)>;

// ****************************************************************************
//! What a renderer adds to the ECS world built by RobotIK.
//!
//! Why: the library must run headless (tests, CI, RL training), so it never
//! draws. Without a view, robots and objects are plain entities and the
//! cameras have no image source. The simulator implements these hooks with
//! Compages meshes and offscreen rendering; each hook does nothing by
//! default, so a view implements only what it draws.
//!
//! Code that gets a @c SceneView* must accept null (headless run).
//!
//! @code
//! class MyView final : public robotik::SceneView
//! {
//! public:
//!     compages::world::Entity
//!     loadRobot(compages::world::World& p_world,
//!               std::filesystem::path const& p_urdf) override
//!     {
//!         return loadWithMeshes(p_world, p_urdf);
//!     }
//! };
//!
//! void MyLogic::setup(robotik::RoboticCell& p_cell,
//!                     robotik::SceneView* p_view)
//! {
//!     using namespace robotik::literals;
//!     if (p_view != nullptr)
//!         p_view->openCanvas(board, 0.6_m, 0.4_m);
//! }
//! @endcode
// ****************************************************************************
class SceneView
{
public:

    virtual ~SceneView() = default;

    // -------------------------------------------------------------------------
    //! The world is built: puts the floor and the camera of the view in
    //! place. Called once, by the program that opened the simulation, after
    //! the robots and the objects are loaded (a world that painted its
    //! ground gets no floor grid).
    //! @param p_world_frame The entity of the world frame
    //!   (@c RoboticCell::worldFrame): the floor stays there when a robot
    //!   with a floating base moves.
    //! @param p_framing What the plugin asks (@ref robotik::framingOf).
    // -------------------------------------------------------------------------
    virtual void start(compages::world::Entity /*p_world_frame*/,
                       ViewFraming const& /*p_framing*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! Loads a robot URDF with its meshes.
    //! @param p_world World receiving the entities.
    //! @param p_urdf URDF file.
    //! @return The root entity of the robot.
    //! @throws std::runtime_error when the file cannot be loaded.
    // -------------------------------------------------------------------------
    virtual compages::world::Entity
    loadRobot(compages::world::World& p_world,
              std::filesystem::path const& p_urdf) = 0;

    // -------------------------------------------------------------------------
    //! Loads a URDF on its own (a tool, a prop). The caller parents it, for
    //! example to @c tool_mount. By default, loads the links without meshes.
    //! @param p_world World receiving the entities.
    //! @param p_urdf URDF file.
    //! @return The root entity of the model.
    //! @throws std::runtime_error when the file cannot be loaded.
    // -------------------------------------------------------------------------
    virtual compages::world::Entity
    loadModel(compages::world::World& p_world,
              std::filesystem::path const& p_urdf)
    {
        auto loaded = compages::world::loadUrdf(p_world, p_urdf);
        if (!loaded)
        {
            throw std::runtime_error(loaded.error());
        }
        return loaded.value();
    }

    // -------------------------------------------------------------------------
    //! Adds the meshes of an object of the world file to its entity.
    //! @param p_entity Entity of the object.
    //! @param p_object Shape, size and color to draw.
    // -------------------------------------------------------------------------
    virtual void drawObject(compages::world::Entity /*p_entity*/,
                            ecs::Shape const& /*p_object*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! Gives a camera its images: the view renders what the camera sees.
    //! @param p_camera Camera sensor.
    //! @param p_link Link entity carrying the camera.
    //! @return The image source, owned by the view, or null when the view
    //!   renders nothing.
    // -------------------------------------------------------------------------
    virtual FrameSource* makeFrameSource(Camera& /*p_camera*/,
                                         compages::world::Entity /*p_link*/)
    {
        return nullptr;
    }

    // -------------------------------------------------------------------------
    //! Paints an image on the ground, centered on the world origin (a track
    //! to follow, a map).
    //! @param p_image Image to paint.
    //! @param p_width Extent along the world X axis.
    //! @param p_height Extent along the world Y axis; row 0 of the image
    //!   is the +Y edge.
    // -------------------------------------------------------------------------
    virtual void paintGround(Image const& /*p_image*/,
                             Length /*p_width*/,
                             Length /*p_height*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! Opens a sheet to paint on, on the +X face of an entity. Headless
    //! views ignore it.
    //! @param p_parent Entity carrying the sheet.
    //! @param p_width Y extent of the parent.
    //! @param p_height Z extent of the parent.
    //! @return True when the sheet was opened.
    // -------------------------------------------------------------------------
    virtual bool openCanvas(compages::world::Entity /*p_parent*/,
                            Length /*p_width*/,
                            Length /*p_height*/)
    {
        return false;
    }

    // -------------------------------------------------------------------------
    //! Puts a dot of ink on the sheet opened by @ref openCanvas.
    //! @param p_y Distance from the parent origin along its Y axis.
    //! @param p_z Distance from the parent origin along its Z axis.
    //! @param p_red Red in [0, 1].
    //! @param p_green Green in [0, 1].
    //! @param p_blue Blue in [0, 1].
    // -------------------------------------------------------------------------
    virtual void ink(Length /*p_y*/,
                     Length /*p_z*/,
                     float /*p_red*/,
                     float /*p_green*/,
                     float /*p_blue*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! Draws an actor (a person moved by the story) with a glTF model that
    //! has clips (Idle, Walk...). The model hangs from @p_entity, which
    //! faces +X with Z up; glTF files are Y up and face +Z, so the view
    //! turns the model to match, then by @p_yaw about Z.
    //! @param p_entity Entity of the actor, moved by the story.
    //! @param p_model glTF or GLB file.
    //! @param p_yaw Extra turn of the model about Z.
    //! @param p_scale Scale of the model (1: the size of the file).
    //! @throws std::runtime_error when the file cannot be loaded.
    // -------------------------------------------------------------------------
    virtual void drawActor(compages::world::Entity /*p_entity*/,
                           std::filesystem::path const& /*p_model*/,
                           Radians /*p_yaw*/,
                           double /*p_scale*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! Plays a clip on an actor. Called at each step, so it must be cheap
    //! when nothing changed.
    //! @param p_entity Entity of the actor.
    //! @param p_clip Name of the clip in the model file; empty: none.
    //! @param p_fade Time for the clip before to fade out.
    //! @param p_loop The clip starts again at its end.
    //! @param p_ground_speed Speed of the body for a walk or a run: the view
    //!   plays the clip so the feet do not slide; 0 plays it at its own
    //!   speed.
    // -------------------------------------------------------------------------
    virtual void animate(compages::world::Entity /*p_entity*/,
                         std::string const& /*p_clip*/,
                         Seconds /*p_fade*/,
                         bool /*p_loop*/,
                         LinearVelocity /*p_ground_speed*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! Shows what an actor or a robot says, above its head, until the next
    //! call.
    //! @param p_entity Entity that speaks.
    //! @param p_text The sentence; empty hides it.
    //! @param p_height Where to write it above the entity.
    // -------------------------------------------------------------------------
    virtual void say(compages::world::Entity /*p_entity*/,
                     std::string const& /*p_text*/,
                     Length /*p_height*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! Sets a face expression of an actor (morph targets of the model).
    //! @param p_entity Entity of the actor.
    //! @param p_name Expression (smile, angry...).
    //! @param p_weight Weight in [0, 1]; 0 removes it.
    // -------------------------------------------------------------------------
    virtual void setExpression(compages::world::Entity /*p_entity*/,
                               std::string const& /*p_name*/,
                               double /*p_weight*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! Shows or hides an actor: it entered or left the world.
    //! @param p_entity Entity of the actor.
    //! @param p_shown True to draw it.
    // -------------------------------------------------------------------------
    virtual void setShown(compages::world::Entity /*p_entity*/,
                          bool /*p_shown*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! The step moved the entities (also after a reset and at the start): a
    //! view that draws the path of a frame (a tool) reads its place here.
    //! Called at every step, after the entities took the poses of the
    //! physics: CPU only, no allocation, no search by name.
    //! @param p_now The time of the simulation; a time before the last one
    //!   means a reset (the path starts again).
    // -------------------------------------------------------------------------
    virtual void record(Seconds /*p_now*/) noexcept
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! Draws the pictures the robot cameras asked for during the steps, at
    //! the poses of the world now: the next samples of the cameras take
    //! them. @ref record calls it, unless @ref deferCameras was called; call
    //! it on the thread where the OpenGL context is current, between two
    //! steps. Does nothing in a view that renders no camera.
    // -------------------------------------------------------------------------
    virtual void renderCameras() noexcept
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! @param p_deferred True: @ref record no longer draws the cameras, the
    //!   owner of the loop calls @ref renderCameras after the steps. For
    //!   copies stepped on threads where no OpenGL context is current (a
    //!   pool of learning environments).
    // -------------------------------------------------------------------------
    virtual void deferCameras(bool /*p_deferred*/) noexcept
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! @return True when a ground image was painted: the host then does not
    //!   draw its own floor.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual bool hasGround() const
    {
        return false;
    }
};

} // namespace robotik
