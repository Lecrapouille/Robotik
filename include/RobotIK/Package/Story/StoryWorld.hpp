// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file StoryWorld.hpp
//! Connects a story to the world where it runs. It gives the story the time,
//! positions and commands needed to move or show its actors.
//!
//! The @ref SimulatedMission gives its own world to its story. Another program (a
//! bridge to another simulator, a test bench) implements this interface to
//! play the same story file without a @ref SimulatedMission nor a @ref RoboticCell.
//!
//! @par Contract
//! - Promises: the story calls this interface only from @ref Story::reset
//!   and @ref Story::step, on the thread that calls them.
//! - Expects: @ref requirePose knows the actors of the story and every
//!   entity a target of the story names; an actor placed by
//!   @ref placeActor is where @ref requirePose finds it at once.
//! - Errors: @ref requirePose throws @c std::invalid_argument for an
//!   unknown entity (a mistake in the story, refused at load by a
//!   @ref SimulatedMission).
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Metrics.hpp"

#include <string>
#include <string_view>

namespace robotik
{

// ****************************************************************************
//! The world a @ref Story reads and moves.
//!
//! Why: the events, actions and queries of a story do not depend on the
//! engine that holds the people. A story file written for a RobotIK
//! scenario can then move the people of another simulator. When: implement
//! it to play a story outside a @ref SimulatedMission. How: the pure methods are the
//! truth (time, values, poses) and the move of an actor; the presentation
//! methods (clip, speech bubble, face, visibility) do nothing by default, so
//! a headless world writes only the pure ones.
//!
//! @code
//! // A world where the actors are points, for a test.
//! class Points final: public robotik::StoryWorld
//! {
//! public:
//!     robotik::Seconds getTime() const override { return time; }
//!     robotik::Metrics getMetrics() const override { return {}; }
//!     robotik::Pose requirePose(std::string_view p_id) const override
//!     { return robotik::Pose{ positions.at(std::string(p_id)), {} }; }
//!     void placeActor(std::string_view p_id, robotik::Vector3 const& p_at,
//!                     robotik::Radians) override
//!     { positions[std::string(p_id)] = p_at; }
//!
//!     robotik::Seconds time{ 0.0 };
//!     std::map<std::string, robotik::Vector3> positions;
//! };
//! @endcode
//!
//! Guarantees: the story never asks the world for a skill, a belief nor a
//! robot command; it reads what is true and moves its actors only. Limits:
//! the conditions of the story are compiled by the caller of the
//! @ref Story constructor; @ref getMetrics gives the values they read.
// ****************************************************************************
class StoryWorld
{
public:

    virtual ~StoryWorld() = default;

    // ------------------------------------------------------------------------
    //! @return Time of the world now (simulated, or the clock of the robot).
    // ------------------------------------------------------------------------
    [[nodiscard]] virtual Seconds getTime() const = 0;

    // ------------------------------------------------------------------------
    //! @return The values the conditions of the story read at this step.
    // ------------------------------------------------------------------------
    [[nodiscard]] virtual Metrics getMetrics() const = 0;

    // ------------------------------------------------------------------------
    //! Where an entity is now, in the world frame.
    //! @param p_id Id of an actor, a robot or an object; a robot frame may
    //!   follow a dot (@c robot.tcp) when the world knows frames.
    //! @throws std::invalid_argument when the world has no such entity.
    // ------------------------------------------------------------------------
    [[nodiscard]] virtual Pose requirePose(std::string_view p_id) const = 0;

    // ------------------------------------------------------------------------
    //! Moves an actor on the floor.
    //! @param p_id Id of the actor.
    //! @param p_at Its new position (world frame).
    //! @param p_heading Its new heading about Z.
    // ------------------------------------------------------------------------
    virtual void placeActor(std::string_view p_id, Vector3 const& p_at, Radians p_heading) = 0;

    // ------------------------------------------------------------------------
    //! Plays a clip on an actor; called at each step, so it must be cheap
    //! when nothing changed.
    //! @param p_id Id of the actor.
    //! @param p_clip Name of the clip in the model of the actor.
    //! @param p_fade Time to blend from the clip before.
    //! @param p_loop The clip starts again at its end.
    //! @param p_ground_speed Speed of the body for a walk or a run; 0 plays
    //!   the clip at its own speed.
    // ------------------------------------------------------------------------
    virtual void animateActor(std::string_view /*p_id*/,
                              std::string const& /*p_clip*/,
                              Seconds /*p_fade*/,
                              bool /*p_loop*/,
                              LinearVelocity /*p_ground_speed*/)
    {
        /* no-op */
    }

    // ------------------------------------------------------------------------
    //! Shows what an actor says (a speech bubble, a voice).
    //! @param p_id Id of the actor.
    //! @param p_text The sentence; empty: it stopped speaking.
    //! @param p_above Height of the bubble above the floor.
    // ------------------------------------------------------------------------
    virtual void showSpeech(std::string_view /*p_id*/,
                            std::string const& /*p_text*/,
                            Length /*p_above*/)
    {
        /* no-op */
    }

    // ------------------------------------------------------------------------
    //! Sets a face expression of an actor.
    //! @param p_id Id of the actor.
    //! @param p_name Expression (smile, angry...).
    //! @param p_weight Weight in [0, 1]; 0 removes it.
    // ------------------------------------------------------------------------
    virtual void setExpression(std::string_view /*p_id*/,
                               std::string const& /*p_name*/,
                               double /*p_weight*/)
    {
        /* no-op */
    }

    // ------------------------------------------------------------------------
    //! Shows or hides an actor: it entered or left the world.
    //! @param p_id Id of the actor.
    //! @param p_shown True when it is in the world.
    // ------------------------------------------------------------------------
    virtual void setShown(std::string_view /*p_id*/, bool /*p_shown*/)
    {
        /* no-op */
    }
};

} // namespace robotik
