// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "WatchLogic.hpp"
#include "FaceDetector.hpp"
#include "UsbCamera.hpp"

#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

#include <iostream>
#include <stdexcept>

//! Default of the parameter face_gate: the largest move of the face accepted
//! between two images. The mission sets 10 cm, made for objects on a table;
//! a head moves faster.
static constexpr robotik::Length FACE_GATE{ 3.0 };

// -----------------------------------------------------------------------------
WatchLogic::WatchLogic() = default;

// -----------------------------------------------------------------------------
WatchLogic::~WatchLogic() = default;

// -----------------------------------------------------------------------------
void WatchLogic::setup(robotik::SimulatedMission& p_mission,
                       robotik::SceneView* /*p_view*/)
{
    robotik::ConfigNode const& parameters = p_mission.getParameters();
    std::string const device = parameters.text("device", "/dev/video0");
    m_duration = robotik::require(
        parameters.quantity("duration", robotik::Seconds(120.0)));
    m_face_gate =
        robotik::require(parameters.quantity("face_gate", FACE_GATE));

    // The camera of the world file: on the robot (worlds/look.world.yaml)
    // or fixed to the cell (worlds/watch.world.yaml). The runtime gives it
    // writable: the scenario logic chooses its picture source.
    robotik::RoboticCell& cell = p_mission.cell();
    auto* found =
        cell.getDevices().getSensors().find<robotik::Camera>("webcam");
    for (auto const& runtime : cell.runtimes())
    {
        if (found == nullptr)
        {
            found = runtime->getSensors().find<robotik::Camera>("webcam");
        }
    }
    if (found == nullptr)
    {
        throw std::runtime_error(
            "the Webcam tutorial needs the camera 'webcam' of its world");
    }
    robotik::Camera& camera = *found;
    robotik::CameraIntrinsics const& k = camera.getIntrinsics();
    // The camera is the webcam, even when it does not open: a camera with a
    // source of its own is real, and the simulator never draws it.
    m_webcam = std::make_unique<UsbCamera>();
    camera.setSource(m_webcam.get());
    if (robotik::Result<void> opened = m_webcam->open(device, k.width, k.height);
        opened)
    {
        std::cout << "Webcam: images from " << device << '\n';
    }
    else
    {
        // Not an error: the run goes on without images (CI has no camera).
        std::cerr << "Webcam: " << opened.error()
                  << "; the robot sees nothing\n";
    }

    // The eyes: YuNet on each image. The mission gives the images of every
    // camera to its perception pipeline and folds the detections into the
    // beliefs.
    robotik::AssetResolver const& assets = p_mission.cell().getDesc().assets;
    m_faces = &p_mission.perception().add<FaceDetector>(
        robotik::require(assets.resolveModel("robotik.webcam.face_detector")),
        FaceDetector::Settings{});
}

// -----------------------------------------------------------------------------
void WatchLogic::reset(robotik::SimulatedMission& p_mission,
                       robotik::Seed /*p_seed*/)
{
    // The belief the detector updates: a prior 1 m in front, never seen.
    // Its size is unknown (zero): the height is free, a face is no box on a
    // table.
    robotik::Beliefs& beliefs = p_mission.getBeliefs();
    (void)beliefs.add("face", robotik::Vector3(1.0, 0.0, 0.5));
    beliefs.setGate(m_face_gate);
    m_faces->reset();
}

// -----------------------------------------------------------------------------
void WatchLogic::measure(robotik::SimulatedMission const& p_mission,
                         robotik::Metrics& p_metrics) const
{
    p_metrics.set("webcam.frames",
                  m_webcam ? double(m_webcam->countImages()) : 0.0);
    robotik::WorldObject const* face = p_mission.getBeliefs().find("face");
    p_metrics.set("webcam.faces",
                  face != nullptr ? double(face->observations) : 0.0);
}

// -----------------------------------------------------------------------------
robotik::Status WatchLogic::status(robotik::RobotContext const& p_context) const
{
    return p_context.time >= m_duration ? robotik::Status::SUCCESS
                                        : robotik::Status::RUNNING;
}
