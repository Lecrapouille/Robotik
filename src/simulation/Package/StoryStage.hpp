// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file StoryStage.hpp
//! The world as the story sees it: its actors move, speak and change objects.
//!
//! @par Contract
//! - Promises: only the truth changes; a robot learns it with its sensors.
//! - Expects: the simulation outlives the objects made here.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"
#include "RobotIK/Simulation/Story/StoryWorld.hpp"

#include <string>
#include <string_view>

namespace robotik
{

// ****************************************************************************
//! Expose the simulated actors and clock to the story.
//! What they do is written on them as data (@ref ecs::ActorState,
//! @ref ecs::Speech); a view that watches draws it.
// ****************************************************************************
class SimulatedStoryWorld final: public StoryWorld
{
public:

    // ------------------------------------------------------------------------
    //! A borrowed world for one story callback.
    //! @param p_simulation The simulation supplying the clock, metrics and cell.
    // ------------------------------------------------------------------------
    explicit SimulatedStoryWorld(Simulation& p_simulation)
        : m_simulation(p_simulation)
    {
    }

    // ------------------------------------------------------------------------
    //! @return The simulation clock.
    // ------------------------------------------------------------------------
    [[nodiscard]] Seconds time() const override
    {
        return m_simulation.cell().time();
    }

    // ------------------------------------------------------------------------
    //! @return The simulation metrics, including plugin values.
    // ------------------------------------------------------------------------
    [[nodiscard]] Metrics metrics() const override
    {
        return m_simulation.metrics();
    }

    // ------------------------------------------------------------------------
    //! @return The true pose of an entity or a frame of the cell.
    // ------------------------------------------------------------------------
    [[nodiscard]] Pose requirePose(std::string_view p_id) const override
    {
        return m_simulation.cell().requirePose(p_id);
    }

    // ------------------------------------------------------------------------
    //! Moves the entity of the actor in the cell.
    // ------------------------------------------------------------------------
    void placeActor(std::string_view p_id,
                    Vector3 const& p_at,
                    Radians p_heading) override
    {
        // The actors hang from the Z-up frame of the world: their local pose
        // is the world one.
        m_simulation.cell()
            .entity(p_id)
            .position(static_cast<float>(p_at.x),
                      static_cast<float>(p_at.y),
                      static_cast<float>(p_at.z))
            .rotation(compages::Quatf::fromAngleAxis(
                p_heading, compages::Vector3f(0.0F, 0.0F, 1.0F)));
    }

    // ------------------------------------------------------------------------
    //! Writes the clip in the state of the actor: a view plays it.
    // ------------------------------------------------------------------------
    void animateActor(std::string_view p_id,
                      std::string const& p_clip,
                      Seconds p_fade,
                      bool p_loop,
                      LinearVelocity p_ground_speed) override
    {
        ecs::ActorState& state = stateOf(p_id);
        state.clip = p_clip;
        state.fade = p_fade;
        state.loop = p_loop;
        state.ground_speed = p_ground_speed;
    }

    // ------------------------------------------------------------------------
    //! Writes the sentence on the actor: a view shows it in a bubble.
    // ------------------------------------------------------------------------
    void showSpeech(std::string_view p_id,
                    std::string const& p_text,
                    Length p_above) override
    {
        m_simulation.cell().entity(p_id).set(ecs::Speech{ p_text, p_above });
    }

    // ------------------------------------------------------------------------
    //! Writes the face expression in the state of the actor.
    // ------------------------------------------------------------------------
    void setExpression(std::string_view p_id,
                       std::string const& p_name,
                       double p_weight) override
    {
        ecs::ActorState& state = stateOf(p_id);
        state.expression = p_name;
        state.expression_weight = p_weight;
    }

    // ------------------------------------------------------------------------
    //! Shows or hides the actor: written in its state.
    // ------------------------------------------------------------------------
    void setShown(std::string_view p_id, bool p_shown) override
    {
        stateOf(p_id).shown = p_shown;
    }

private:

    // -----------------------------------------------------------------------------
    //! @return The state of an actor, made at the first call.
    ecs::ActorState& stateOf(std::string_view p_id)
    {
        compages::world::Entity entity = m_simulation.cell().entity(p_id);
        if (auto* state = entity.find<ecs::ActorState>())
        {
            return *state;
        }
        entity.set(ecs::ActorState{});
        return entity.get<ecs::ActorState>();
    }

    //! The simulation that owns this story.
    Simulation& m_simulation;
};

//! The story action @c move_object: somebody moves an object.
[[nodiscard]] CustomStoryAction moveObject(SimulatedCell& p_cell);

} // namespace robotik
