// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file SceneFeed.hpp
//! What a 3D view follows of a simulation that runs: its world, the moment
//! of each step, the robot cameras that wait for pictures, and its end.
//!
//! The simulation never draws and never calls a view. It builds its world
//! with what each thing looks like as data (the URDF visuals of the links,
//! @ref robotik::ecs::Shape, @ref robotik::ecs::ActorLook, the paint of
//! @ref robotik::ecs::Canvas...) and tells, through a @ref robotik::SceneFeed,
//! when a step ended. A view (@c RenderedScene in librobotik-viewer) attaches
//! to the feed when it wants, draws what it finds and detaches when it
//! wants: before the first step, in the middle of a run, or never (headless).
//!
//! Why: a program opens a simulation without a screen (a training run, a
//! test) and may want to watch it later. And a world built the same way with
//! or without a view gives the same run.
//!
//! @par Contract
//! - Promises: @ref robotik::SceneFeed::stepped is emitted after each step,
//!   when the entities have the poses of the physics, on the thread of the
//!   step; @ref robotik::SceneFeed::closing before the world is destroyed.
//! - Expects: a view attached to a feed draws on the thread of its OpenGL
//!   context; a loop that steps on other threads (a pool) defers the camera
//!   pictures (@ref robotik::SceneFeed::setDeferred) and asks them on the
//!   thread of the context (@ref robotik::SceneFeed::renderCameras).
//! - Errors: none; a camera that waits for pictures and has no view gives no
//!   picture (@c SimulatedMission::checkPictures says so before the run,
//!   and each step of the mission stops on it).
// ****************************************************************************

#pragma once

#include "Compages/Core/NotCopiable.hpp"
#include "Compages/World/Entity.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Signal.hpp"

#include <array>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace compages::world
{
class World;
}

namespace robotik
{

class Camera;

// ****************************************************************************
//! Where the camera of a 3D view looks from, and what the view shows around
//! the robots. A plugin gives its own in the @c host.view section of its
//! plugin.yaml (@ref robotik::framingOf); the values are in the frame of the
//! view, Y up.
//!
//! Why data in the simulation library: the package that asks the framing and
//! the view that applies it are in two libraries that do not see each other;
//! @c RenderedScene::attach carries it from one to the other.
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

// ****************************************************************************
//! The thread between a simulation and the views that watch it.
//!
//! Why: the simulation library cannot see the drawing library (it runs on
//! servers without OpenGL), and a view comes and goes while the simulation
//! runs. The feed is what both see: plain data and three signals. Each
//! simulated cell (@c RoboticCell::getFeed) and each robot alone
//! (@c StandaloneRobot::getFeed) owns one.
//!
//! How: the owner emits @ref stepped after each step and @ref closing in its
//! destructor. A view connects to the signals when it attaches (@ref
//! Signal::connect, or a @ref ScopedConnection) and gives a picture source
//! to each camera of @ref getCameras that has none; it removes them when it
//! detaches.
//!
//! @code
//! // librobotik-viewer, RenderedScene::attach (simplified)
//! m_stepped = robotik::ScopedConnection<robotik::Seconds>(p_feed.stepped,
//!     [this](robotik::Seconds p_now) { record(p_now); });
//! for (robotik::SceneFeed::FedCamera const& fed : p_feed.getCameras())
//!     fed.camera->setSource(makeFrameSource(*fed.camera, fed.link));
//! @endcode
//!
//! Limits: one view gives the camera pictures at a time; a second view only
//! watches. The feed keeps no history: a view attached during a run draws
//! the world as it is (a painted canvas keeps its paint, a path of the tool
//! starts at the attach).
// ****************************************************************************
class SceneFeed: private compages::NotCopiable
{
public:

    //! A robot camera that waits for simulated pictures.
    struct FedCamera
    {
        //! The camera; it lives as long as the feed.
        Camera* camera = nullptr;
        //! The entity of its link (or of the robot root).
        compages::world::Entity link;
        //! "robot.camera", for the messages.
        std::string name;
    };

    explicit SceneFeed(compages::world::World& p_world) : m_world(&p_world) {}

    //! Emits @ref closing: the views attached let go of the world.
    ~SceneFeed()
    {
        closing.emit();
    }

    // -------------------------------------------------------------------------
    //! Called by the owner after each step: keeps the time and emits
    //! @ref stepped. No allocation, no search by name.
    // -------------------------------------------------------------------------
    void step(Seconds p_now)
    {
        m_now = p_now;
        stepped.emit(p_now);
    }

    // -------------------------------------------------------------------------
    //! Asks the views to draw the camera pictures now, on the thread of their
    //! OpenGL context, after steps made with @ref setDeferred (true).
    // -------------------------------------------------------------------------
    void renderCameras()
    {
        rendering.emit();
    }

    // -------------------------------------------------------------------------
    //! @return The names of the cameras that wait for pictures and have no
    //!   source: no view attached, or a view that cannot draw them.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<std::string> findUnseen() const;

    //! After each step, the entities have the poses of the physics.
    Signal<Seconds> stepped;
    //! @ref renderCameras was called.
    Signal<> rendering;
    //! The world is about to be destroyed: let go of it.
    Signal<> closing;

    // --- Getters and setters ------------------------------------------------

    [[nodiscard]] compages::world::World& getWorld() const
    {
        return *m_world;
    }

    //! The world frame (@c RoboticCell::worldFrame): the floor stays there
    //! when a robot with a floating base moves.
    [[nodiscard]] compages::world::Entity getFrame() const
    {
        return m_frame;
    }

    void setFrame(compages::world::Entity p_frame)
    {
        m_frame = p_frame;
    }

    //! Where a view of this simulation looks from: the @c host.view section
    //! of the plugin package (@c framingOf), or the default framing.
    [[nodiscard]] ViewFraming const& getFraming() const
    {
        return m_framing;
    }

    void setFraming(ViewFraming const& p_framing)
    {
        m_framing = p_framing;
    }

    //! The time of the last step; 0 before the first.
    [[nodiscard]] Seconds getTime() const
    {
        return m_now;
    }

    //! The cameras that wait for simulated pictures: empty when the scenario
    //! reads none (@c perception: truth).
    [[nodiscard]] std::span<FedCamera const> getCameras() const
    {
        return m_cameras;
    }

    void setCameras(std::vector<FedCamera> p_cameras)
    {
        m_cameras = std::move(p_cameras);
    }

    //! True: the steps run on threads without an OpenGL context; a view
    //! draws the camera pictures only at @ref renderCameras.
    [[nodiscard]] bool isDeferred() const
    {
        return m_deferred;
    }

    void setDeferred(bool p_deferred)
    {
        m_deferred = p_deferred;
    }

private:

    compages::world::World* m_world;
    compages::world::Entity m_frame;
    ViewFraming m_framing{};
    Seconds m_now{ 0.0 };
    std::vector<FedCamera> m_cameras;
    bool m_deferred = false;
};

} // namespace robotik
