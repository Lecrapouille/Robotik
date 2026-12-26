// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "CameraFeed.hpp"

#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"

#include <algorithm>
#include <cstddef>
#include <memory>

namespace robotik
{

// -----------------------------------------------------------------------------
void CameraFeed::connect(RobotTeam& p_team)
{
    // The cameras of the robots and of the cell, with what carries them.
    std::vector<RobotRuntime*> carriers;
    for (std::unique_ptr<RobotRuntime> const& robot : p_team.runtimes())
    {
        carriers.push_back(robot.get());
    }
    carriers.push_back(&p_team.getDevices());
    std::size_t cameras = 0U;
    for (RobotRuntime* carrier : carriers)
    {
        RobotRuntime& runtime = *carrier;
        SensorSet& sensors = runtime.getSensors();
        for (std::size_t i = 0; i < sensors.countDevices(); ++i)
        {
            auto* camera = dynamic_cast<Camera*>(&sensors[i]);
            if (camera == nullptr)
            {
                continue;
            }
            m_taken.reserve(++cameras);
            // In the step of the robots: only note the picture, the
            // detectors run after the move (process).
            camera->onFrame(
                [this, &runtime, camera](CameraFrame const& /*p_frame*/)
                {
                    bool const noted = std::ranges::any_of(
                        m_taken,
                        [camera](TakenPicture const& p_taken)
                        { return p_taken.camera == camera; });
                    if (!noted)
                    {
                        m_taken.push_back({ camera, &runtime });
                    }
                });
        }
    }
}

// -----------------------------------------------------------------------------
void CameraFeed::process(PerceptionPipeline& p_pipeline,
                         CellContext const& p_context,
                         Beliefs& p_beliefs)
{
    bool const alone = isInBaseFrame(p_context) && p_context.team.size() == 1U;
    for (TakenPicture const& taken : m_taken)
    {
        m_last = taken.camera;
        RobotRuntime& runtime = *taken.carrier;
        Detections const& detections =
            p_pipeline.process(taken.camera->getFrame());
        // The frame is in the base frame of its carrier; the beliefs in the
        // base frame of a robot alone, or in the world frame (several
        // robots, or perception.frame: world).
        if (alone && &runtime.robot() == p_context.team.front())
        {
            p_beliefs.update(detections);
            continue;
        }
        // A detector of the cell, seen from the base of the only robot.
        Pose const frame = alone ? p_context.team.front()->getBase().pose
                                 : Pose{ Vector3::ZERO, Quaternion{} };
        Detections lifted = detections;
        lifted.camera =
            frame.inverse() * runtime.robot().getBase().pose * lifted.camera;
        p_beliefs.update(lifted);
    }
    m_taken.clear();
}

} // namespace robotik
