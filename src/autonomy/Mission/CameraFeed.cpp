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
#include "CameraFeed.hpp"

#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
PerceptionPipeline& CameraFeed::detectors(std::string_view p_camera)
{
    auto const found = m_own.find(p_camera);
    return found != m_own.end()
               ? found->second
               : m_own.try_emplace(std::string(p_camera)).first->second;
}

// -----------------------------------------------------------------------------
void CameraFeed::connect(RoboticCell& p_cell)
{
    // The names the program gave, each with the one resource it means.
    std::map<ResourceId, PerceptionPipeline*> own;
    for (auto& [name, detectors] : m_own)
    {
        own[p_cell.resources().find(name)] = &detectors;
    }
    std::size_t matched = 0U;
    auto const watch = [&](RobotRuntime& p_carrier)
    {
        for (Camera& camera : p_carrier.sensors().each<Camera>())
        {
            Eye& eye = m_eyes.emplace_back();
            eye.camera = &camera;
            auto const chosen = own.find(p_cell.resources().find(
                resourceName(p_carrier.robot().id(), camera.name())));
            eye.detectors = chosen != own.end() ? chosen->second : &m_shared;
            matched += chosen != own.end() ? 1U : 0U;
            // In the step of the robots: only note the picture, the detectors
            // run after the move (process).
            m_links.emplace_back(camera.frames,
                                 [&eye](CameraFrame const& /*p_frame*/)
                                 { eye.waiting = true; });
        }
    };
    for (std::unique_ptr<RobotRuntime> const& robot : p_cell.runtimes())
    {
        watch(*robot);
    }
    watch(p_cell.devices());
    m_queue.reserve(m_eyes.size());
    if (matched != m_own.size())
    {
        std::string names;
        for (auto const& [name, detectors] : m_own)
        {
            names += (names.empty() ? "'" : ", '") + name + "'";
        }
        throw std::invalid_argument(
            "Mission::perception: detectors were given to " + names +
            ", and one of these names is not a camera of the cell, or is "
            "ambiguous: write <robot>.<camera>");
    }
}

// -----------------------------------------------------------------------------
void CameraFeed::process(CellContext const& p_context, Beliefs& p_beliefs)
{
    // The oldest picture first: the newest sighting has the last word.
    m_queue.clear();
    for (Eye& eye : m_eyes)
    {
        if (std::exchange(eye.waiting, false))
        {
            m_queue.push_back(&eye);
        }
    }
    std::ranges::stable_sort(m_queue,
                             {},
                             [](Eye const* p_eye)
                             { return p_eye->camera->frame().stamp; });

    // The beliefs are in the base frame of a robot alone, or in the world
    // frame (several robots, or perception.frame: world).
    bool const alone =
        isInBaseFrame(p_context) && p_context.robots.size() == 1U;
    Pose const to_beliefs =
        alone ? p_context.robots.front()->base().pose.inverse()
              : Pose{ Vector3::ZERO, Quaternion{} };
    for (Eye* const eye : m_queue)
    {
        CameraFrame const& frame = eye->camera->frame();
        eye->detections = eye->detectors->process(frame);
        eye->looked = true;
        m_last = eye->camera;
        // Where the camera was when it saw, not where it is now.
        Detections lifted = eye->detections;
        lifted.camera = to_beliefs * frame.base * lifted.camera;
        p_beliefs.update(lifted);
    }
}

// -----------------------------------------------------------------------------
void CameraFeed::reset()
{
    m_last = nullptr;
    for (Eye& eye : m_eyes)
    {
        eye.waiting = false;
        eye.looked = false;
        eye.detections = {};
    }
}

// -----------------------------------------------------------------------------
Detections const* CameraFeed::find(Camera const& p_camera) const
{
    auto const found = std::ranges::find(m_eyes, &p_camera, &Eye::camera);
    return found != m_eyes.end() && found->looked ? &found->detections
                                                  : nullptr;
}

} // namespace robotik
