// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PickPlaceSkills.hpp
//! The approach of an object by a vacuum gripper that also reaches into an open
//! box. The other skills of the demo come from the core (ObjectSkills.hpp).
//!
//! Object positions come from the @ref Beliefs (what the robot believes),
//! never from the simulator.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"

#include <optional>
#include <string>

namespace robotik
{

// ****************************************************************************
//! Brings the suction cup @p_clearance above the top of an object,
//! pointing down. Over an open box, the cup goes down to the inner floor
//! plus the height of what it carries.
//!
//! The kind of move: a joint move (MoveJ) to come from far, a straight
//! line (MoveL) to go down onto the object or up from it, where a curve
//! could hit it. The skill chooses: a straight line when the cup is already
//! above or below the goal (less than @ref VERTICAL_TOLERANCE apart
//! horizontally), a joint move otherwise.
//!
//! A lift (a straight line up) may end within @p_zone of its goal without
//! a stop: the joint move that follows (@c Transit) cuts the corner
//! (blending). A descent always stops: the cup must be on the object.
// ****************************************************************************
class ApproachSkill final: public Skill
{
public:

    //! Largest horizontal distance of a vertical move.
    static constexpr robotik::Length VERTICAL_TOLERANCE{ 0.01 };

    //! @param p_container Shape of the object when it is an open box, from
    //!   the world file (known before the run, not measured).
    ApproachSkill(std::string p_object,
                  robotik::Length p_clearance,
                  std::optional<ecs::Shape> p_container = {},
                  robotik::Length p_zone = robotik::Length{});

    //! Finds the cup, and prepares the two moves.
    void prepare(Robot const& p_robot) override;
    void reset() override;
    Status tick(RobotContext& p_context, robotik::Seconds p_dt) override;
    void cancel(RobotContext& p_context) override;

private:

    std::string m_object;
    robotik::Length m_clearance;
    std::optional<ecs::Shape> m_container;
    robotik::Length m_zone;
    //! The two moves of the cup. A run gives them a goal: the object is known
    //! only once it is seen.
    MoveTCPSkill m_move;
    MoveLinearSkill m_line;
    //! @ref prepare found the cup.
    bool m_prepared = false;
    //! The move of this run is a straight line.
    bool m_linear = false;
    bool m_planned = false;
};

} // namespace robotik
