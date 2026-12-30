// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file CellSkill.hpp
//! A skill that drives no robot: a conveyor, a light, a device fixed to the
//! cell. It reads the @ref robotik::CellContext, not a robot context.
//!
//! Why: a belt or a light is not a robot. A @ref robotik::RobotContext would
//! invent a robot with no joints for it. A cell skill reads what belongs to
//! the whole cell (the beliefs, the time, the devices fixed to the cell) and
//! reserves its device as a resource, like any skill.
//!
//! When: a device of the @c cell: section of a world, or a belt between two
//! stations of a factory. A skill that moves a robot derives from
//! @ref robotik::Skill.
//!
//! @par Contract
//! - Promises: the scheduler ticks it like any skill, with the context of
//!   the cell.
//! - Expects: an empty @c SkillSpec::robot and no precondition.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Skills/Skill.hpp"

namespace robotik
{

// ****************************************************************************
//! Skill of the cell: it drives no robot, but devices of the cell or of a
//! plugin (a conveyor belt, a door, a light).
//!
//! A belt that carries a part between two arms belongs to neither of
//! them. A cell skill gets the @ref CellContext: the beliefs, the time, the
//! robots (read only) and the devices of the cell. It stands beside
//! @ref Skill, not below it: a method with a robot context does not exist here.
//! It reserves its devices like any skill, by its resources.
//!
//! It leaves @ref SkillSpec::robot empty and takes no precondition: the
//! scheduler refuses both, since there is no robot to give them.
//!
//! @code
//! // demos/DualArm/src/Conveyor.hpp
//! class ConveySkill final: public robotik::CellSkill
//! {
//! public:
//!     robotik::Status tick(robotik::CellContext& p_context,
//!                          robotik::Seconds p_dt) override;
//!     void cancel(robotik::CellContext& p_context) override;
//! };
//! @endcode
// ****************************************************************************
class CellSkill: public SkillBase
{
public:

    // -------------------------------------------------------------------------
    //! Advances the skill by one step.
    //! @param p_context Beliefs, robots and devices of the cell.
    //! @param p_dt Duration of the tick.
    //! @return @ref Status::RUNNING until the goal is met or failed.
    // -------------------------------------------------------------------------
    virtual Status tick(CellContext& p_context, Seconds p_dt) = 0;

    // -------------------------------------------------------------------------
    //! Cooperative stop: bring the devices of the skill to a safe state
    //! (see @ref Skill::cancel).
    //! @param p_context Beliefs, robots and devices of the cell.
    // -------------------------------------------------------------------------
    virtual void cancel(CellContext& /*p_context*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! Stopping phase after @ref cancel (see @ref Skill::stopping).
    //! @param p_context Beliefs, robots and devices of the cell.
    //! @param p_dt Duration of the tick.
    //! @return @ref Status::RUNNING while stopping. The default stops at once.
    // -------------------------------------------------------------------------
    virtual Status stopping(CellContext& /*p_context*/, Seconds /*p_dt*/)
    {
        return Status::SUCCESS;
    }

private:

    [[nodiscard]] bool drivesRobot() const noexcept final
    {
        return false;
    }

    Status runTick(Contexts const& p_contexts) final
    {
        return tick(p_contexts.cell, p_contexts.cell.dt);
    }

    void runCancel(Contexts const& p_contexts) final
    {
        cancel(p_contexts.cell);
    }

    Status runStopping(Contexts const& p_contexts) final
    {
        return stopping(p_contexts.cell, p_contexts.cell.dt);
    }
};

} // namespace robotik
