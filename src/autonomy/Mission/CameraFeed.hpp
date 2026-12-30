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
//! @file CameraFeed.hpp
//! From the cameras of a cell to what the robots believe. Private to the
//! mission.
//!
//! A camera takes its picture during the step of the robots. A detector may
//! take tens of milliseconds: it never runs there. The feed notes who took a
//! picture, and gives it to the detectors once the robots moved.
//!
//! @par Contract
//! - Promises: one place per camera, reserved by @ref
//!   robotik::CameraFeed::connect: a picture noted allocates nothing. The
//!   pictures of a step are read from the oldest to the newest. What a camera
//!   saw is placed where that camera was when it saw it.
//! - Expects: the robots and their cameras are added; they outlive the feed.
//! - Errors: detectors given to a camera that does not exist stop the start.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"
#include "RobotIK/Common/Signal.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <deque>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Gives the pictures of a step to the detectors (see the file comment).
//!
//! @code
//! feed.detectors().add<ColorDetector>();     // for every camera
//! feed.connect(cell);
//! cell.step(dt);                             // the cameras take pictures
//! feed.process(context, beliefs);            // the beliefs change
//! @endcode
// ****************************************************************************
class CameraFeed: private compages::NotCopiable
{
public:

    //! @return The detectors of every camera without its own ones.
    [[nodiscard]] PerceptionPipeline& detectors()
    {
        return m_shared;
    }

    //! @copydoc detectors()
    [[nodiscard]] PerceptionPipeline const& detectors() const
    {
        return m_shared;
    }

    // -------------------------------------------------------------------------
    //! @param p_camera Name of a camera, full (@c left.wrist) or short when
    //!   only one camera has it. Checked by @ref connect.
    //! @return The detectors of that camera alone, made at the first call.
    // -------------------------------------------------------------------------
    [[nodiscard]] PerceptionPipeline& detectors(std::string_view p_camera);

    // -------------------------------------------------------------------------
    //! Listens to every camera of the robots and of the cell.
    //! @throws std::invalid_argument when @ref detectors named a camera that
    //!   is not there.
    // -------------------------------------------------------------------------
    void connect(RoboticCell& p_cell);

    // -------------------------------------------------------------------------
    //! Detects on the pictures taken since the last call, and updates the
    //! beliefs in their frame.
    //! @param p_context The robots, and the frame of the beliefs.
    //! @param p_beliefs Beliefs to update.
    // -------------------------------------------------------------------------
    void process(CellContext const& p_context, Beliefs& p_beliefs);

    //! Forgets the pictures not looked at and what was seen (a new run).
    void reset();

    // -------------------------------------------------------------------------
    //! @return What @p p_camera saw on its last picture; null before its first
    //!   one, or for a camera of another cell.
    // -------------------------------------------------------------------------
    [[nodiscard]] Detections const* find(Camera const& p_camera) const;

    //! @return The camera of the last picture looked at, or null.
    [[nodiscard]] Camera const* last() const
    {
        return m_last;
    }

private:

    //! One camera, for the whole life of the feed.
    struct Eye
    {
        Camera* camera = nullptr;
        //! Its own detectors, or the shared ones.
        PerceptionPipeline* detectors = nullptr;
        //! It took a picture that nobody looked at yet.
        bool waiting = false;
        //! It has a result since the last reset.
        bool looked = false;
        //! What its last picture showed.
        Detections detections{};
    };

    //! Detectors of the cameras without their own ones.
    PerceptionPipeline m_shared;
    //! Detectors of one camera, by the name the program gave.
    std::map<std::string, PerceptionPipeline, std::less<>> m_own;
    //! A deque: the slots of the cameras keep the address of their eye.
    std::deque<Eye> m_eyes;
    //! The eyes to read at this step, oldest picture first.
    std::vector<Eye*> m_queue;
    // Disconnect first, while both the cameras and this feed still exist.
    std::vector<ScopedConnection<CameraFrame const&>> m_links;
    Camera const* m_last = nullptr; //!< See @ref last.
};

} // namespace robotik
