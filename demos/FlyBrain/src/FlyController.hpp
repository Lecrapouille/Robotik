// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// @file FlyController.hpp
// Maps a fly action onto the thorax and a posture.
//
// It does not know why the action was chosen.

#pragma once

#include "FlyTypes.hpp"

// ****************************************************************************
//! Kinematic body of the fly.
//!
//! Turn a @ref FlyAction into forward force, turning and lift, then joint
//! targets for the robot model. This model does not calculate airflow or feet
//! sticking to surfaces.
// ****************************************************************************
class FlyController
{
public:

    // ------------------------------------------------------------------------
    //! Wings back to the start of a stroke, speeds left to the plant.
    // ------------------------------------------------------------------------
    void reset();

    // ------------------------------------------------------------------------
    //! Integrates @p_action into @p_plant over @p_dt seconds and
    //! refreshes @ref posture.
    // ------------------------------------------------------------------------
    void apply(FlyAction const& p_action, FlyPlant& p_plant, double p_dt);

    // ------------------------------------------------------------------------
    //! Joint targets written by the last @ref apply or @ref reset.
    // ------------------------------------------------------------------------
    [[nodiscard]] FlyPosture const& posture() const
    {
        return m_posture;
    }

private:

    //! Last joint targets.
    FlyPosture m_posture;
    //! Wing-stroke phase (SI: rad).
    double m_phase = 0.0;
};
