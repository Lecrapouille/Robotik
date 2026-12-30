// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Objects.hpp
//! Stores the actual state of simulated objects. Skills read their own
//! estimates instead.
//!
//! These components are the truth of the simulator: metrics, assertions and
//! RL rewards may read them, skills never do (they read the
//! @ref robotik::Beliefs).
//!
//! Why: a skill must work on a real robot, where nobody knows the true pose
//! of a cube. If a skill could read these components, it would pass in the
//! simulator and fail on hardware. So the code that decides reads beliefs,
//! and the truth is kept for the code that judges (doc/architecture/10-truth-and-belief.md).
//!
//! How: the world file creates one entity per object; the physics engine
//! writes its pose at each step; the scene draws it. From C++, ask the cell
//! (@c SimulatedCell::requirePose, @c requireQuery) rather than reading the
//! components: the cell finds the entity by its id each time.
//!
//! @par Contract
//! - Promises: plain data, no logic.
//! - Expects: only metrics, assertions, RL rewards and the grasp models read
//!   them; skills read beliefs (@ref robotik::Beliefs).
//! - Limits: @c make check-layers keeps @c Autonomy/ away from these
//!   headers. One path copies them into the beliefs on purpose: a scenario
//!   with @c perception.fidelity: truth asks @c SimulatedMission to do it (a
//!   mock of the detectors), and the run report says so.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/Sensors/Image.hpp"

#include <array>
#include <filesystem>
#include <string>
#include <vector>

namespace robotik::ecs
{

//! Thickness of the walls of a @ref Shape::Type::CONTAINER: the drawing and
//! the inside of the box (RobotIK/Simulation/Cell/Grasp/ContainerBounds.hpp) use it.
inline constexpr Length CONTAINER_WALL{ 0.005 };

// ****************************************************************************
//! A simple object of the world file: a box or an open bin.
//!
//! Its pose is the Compages transform of its entity, whose parent is the
//! world frame (Z up): the coordinates are in the world frame.
//!
//! @code
//! robotik::ecs::Shape cube;
//! cube.name = "red_cube";
//! cube.size = { Length(0.05), Length(0.05), Length(0.05) };
//! cube.color = { 1.0f, 0.0f, 0.0f };
//! entity.add<robotik::ecs::Shape>(cube);
//! @endcode
// ****************************************************************************
struct Shape
{
    // ------------------------------------------------------------------------
    //! Primitive shape used for rendering.
    // ------------------------------------------------------------------------
    enum class Type
    {
        BOX,      //!< Solid box scaled by @ref size.
        CONTAINER //!< Open-top bin; cavity from @ref scene::innerBounds.
    };

    //! World entity id, referenced by skills and assertions.
    std::string name;
    //! Shape kind for rendering and the grasp rules.
    Type type = Type::BOX;
    //! Full extents (SI: m) along X, Y, Z.
    std::array<Length, 3> size{ Length(0.04), Length(0.04), Length(0.04) };
    //! RGB color in @c [0, 1] for rendering and color detection.
    std::array<float, 3> color{ 0.8F, 0.8F, 0.8F };
};

// ****************************************************************************
//! Marks a @ref Shape moved by the physics engine: the grasp models and the
//! rules of the containers leave it alone.
//!
//! @code
//! entity.add<robotik::ecs::PhysicsBody>(robotik::ecs::PhysicsBody{ "box" });
//! @endcode
// ****************************************************************************
struct PhysicsBody
{
    //! Body name in the backend.
    std::string body;
};

// ****************************************************************************
//! Marks a @ref Shape drawn for the eye only (a sensor beam, a trail): not a
//! world entity. Grasp, range sensing and the ground truth ignore it.
//!
//! Not empty: EnTT stores no instance of an empty type, and the Compages
//! entity API returns references to its components.
//!
//! @code
//! beam.add<robotik::ecs::Decoration>();
//! @endcode
// ****************************************************************************
struct Decoration
{
    //! Always true; only here so the type is not empty.
    bool decorative = true;
};

// ****************************************************************************
//! What an actor (a person moved by the story) looks like: a glTF model with
//! clips (Idle, Walk...). Plain data: the view that draws the world turns it
//! into a model hanging from the entity, which faces +X with Z up; glTF files
//! are Y up and face +Z, so the view turns the model to match, then by
//! @ref yaw about Z. Headless, nothing reads it.
//!
//! @code
//! person.set(robotik::ecs::ActorLook{ "data/people/alice.glb", Radians(0.0), 1.0 });
//! @endcode
// ****************************************************************************
struct ActorLook
{
    //! glTF or GLB file.
    std::filesystem::path model;
    //! Extra turn of the model about Z.
    Radians yaw{ 0.0 };
    //! Scale of the model (1: the size of the file).
    double scale = 1.0;
};

// ****************************************************************************
//! What an actor does now, as the story asks it: the clip it plays, the face
//! it makes, whether it is shown. The story writes it at each step; a view
//! applies it when it changed. Headless, nothing reads it.
//!
//! @code
//! person.set(robotik::ecs::ActorState{ .clip = "Walk", .loop = true });
//! @endcode
// ****************************************************************************
struct ActorState
{
    //! Name of the clip in the model file; empty: none.
    std::string clip;
    //! Time for the clip before to fade out.
    Seconds fade{ 0.3 };
    //! The clip starts again at its end.
    bool loop = true;
    //! Speed of the body for a walk or a run: the view plays the clip so the
    //! feet do not slide; 0 plays it at its own speed.
    LinearVelocity ground_speed{ 0.0 };
    //! Name of the face expression; empty: neutral.
    std::string expression;
    //! How much of the expression, in [0, 1].
    double expression_weight = 0.0;
    //! False hides the actor (it left the scene).
    bool shown = true;
};

// ****************************************************************************
//! What an entity (a person, a robot) says now: a view shows it in a bubble
//! above it. Empty text: no bubble.
//!
//! @code
//! person.set(robotik::ecs::Speech{ "Hello", Length(1.9) });
//! @endcode
// ****************************************************************************
struct Speech
{
    std::string text;
    //! Height of the bubble above the origin of the entity.
    Length height{ 1.9 };
};

// ****************************************************************************
//! A picture painted on the ground, centered on the world origin (a track to
//! follow, a map). On the world frame entity; written by
//! @c SimulatedCell::paintGround. A view draws it instead of its floor grid.
//!
//! @code
//! cell.paintGround(track, 4.0_m, 3.0_m);
//! @endcode
// ****************************************************************************
struct GroundPicture
{
    //! RGB image; row 0 is the +Y edge.
    Image image;
    //! Extent along the world X axis.
    Length width{ 1.0 };
    //! Extent along the world Y axis.
    Length height{ 1.0 };
};

// ****************************************************************************
//! A sheet to paint on, on the +X face of an entity, and the dots of ink put
//! on it (@c SimulatedCell::openCanvas, @c SimulatedCell::ink). A view that
//! attaches during a run draws all the dots, so the sheet keeps its paint.
//!
//! @code
//! cell.openCanvas(board, 0.6_m, 0.4_m);
//! cell.ink(board, 0.1_m, 0.0_m, { 0.1F, 0.2F, 0.9F });
//! @endcode
// ****************************************************************************
struct Canvas
{
    //! One dot of ink.
    struct Dot
    {
        //! Distance from the origin of the entity along its Y axis.
        float y = 0.0F;
        //! Distance from the origin of the entity along its Z axis.
        float z = 0.0F;
        //! Red, green, blue in [0, 1].
        std::array<float, 3> color{ 0.0F, 0.0F, 0.0F };
    };

    //! Y extent of the sheet.
    Length width{ 1.0 };
    //! Z extent of the sheet.
    Length height{ 1.0 };
    //! In the order they were put; a view draws the ones it did not draw yet.
    std::vector<Dot> dots;
};

} // namespace robotik::ecs
