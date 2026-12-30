// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file CameraFeed.hpp
//! From the cameras of a team to what the robots believe. Private to the
//! mission.
//!
//! A camera takes its picture during the step of the robots. A detector may
//! take tens of milliseconds: it never runs there. The feed notes who took a
//! picture, and gives it to the detectors once the robots moved.
//!
//! @par Contract
//! - Promises: one place per camera, reserved by @ref
//!   robotik::CameraFeed::connect: a picture noted allocates nothing.
//! - Expects: the robots and their cameras are added; they outlive the feed.
//! - Errors: none.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include "RobotIK/Common/Signal.hpp"

#include <vector>

namespace robotik
{

// ****************************************************************************
//! Gives the pictures of a step to the detectors (see the file comment).
//!
//! @code
//! feed.connect(team);
//! team.step(dt);                             // the cameras take pictures
//! feed.process(detectors, context, beliefs); // the beliefs change
//! @endcode
// ****************************************************************************
class CameraFeed: private compages::NotCopiable
{
public:

    //! Listens to every camera of the robots and of the cell.
    void connect(RoboticCell& p_team);

    // -------------------------------------------------------------------------
    //! Detects on the pictures taken since the last call, and updates the
    //! beliefs in their frame.
    //! @param p_pipeline The detectors.
    //! @param p_context The team, and the frame of the beliefs.
    //! @param p_beliefs Beliefs to update.
    // -------------------------------------------------------------------------
    void process(PerceptionPipeline& p_pipeline,
                 CellContext const& p_context,
                 Beliefs& p_beliefs);

    //! Forgets the pictures not looked at (a new run).
    void reset()
    {
        m_last = nullptr;
        m_taken.clear();
    }

    //! @return The camera of the last picture looked at, or null.
    [[nodiscard]] Camera const* last() const
    {
        return m_last;
    }

private:

    //! A camera that took a picture, and the robot or the cell carrying it.
    struct TakenPicture
    {
        Camera* camera;
        RobotRuntime* carrier;
    };

    std::vector<TakenPicture> m_taken;
    // Disconnect first, while both the cameras and this feed still exist.
    std::vector<ScopedConnection<CameraFrame const&>> m_links;
    Camera const* m_last = nullptr; //!< See @ref last.
};

} // namespace robotik
