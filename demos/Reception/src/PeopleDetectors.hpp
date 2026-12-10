// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PeopleDetectors.hpp
//! Find people and identify their faces in camera images. YOLOX finds people.
//! YuNet finds faces, and SFace describes each face with 128 numbers. These
//! steps run alongside the mission depth estimator and person tracker:
//!
//!     YoloxPersons -> DepthEstimator -> PersonTracker -> FaceIdentity
//!
//! The algorithms are explained in doc/concepts/09-perceiving-people.md.
//!
//! @par Contract
//! - Promises: @ref YoloxPersons adds detections labelled
//!   robotik::PERSON_LABEL with a box; @ref FaceIdentity gives a tracked
//!   person the id of the first track where its face was seen, so a person
//!   who comes back keeps the name of its belief.
//! - Expects: the ONNX files of the pack (Reception.mk downloads them); an
//!   RGB or RGBA image. Headless there is no image: the stages do nothing.
//! - Limits: the models are trained on photos; the people of the simulator
//!   are rendered, so a miss is possible (see the doc).
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"

#include <array>
#include <filesystem>
#include <map>
#include <memory>
#include <vector>

namespace reception
{

struct OnnxModel;
struct Region;

// ****************************************************************************
//! The tables of a resize, kept from frame to frame (no allocation).
// ****************************************************************************
struct ResizeTables;

// ****************************************************************************
//! Finds the people in the colour image with YOLOX (Apache-2.0).
//!
//! Resize the image to a 416-pixel square and add grey borders where needed.
//! The network proposes boxes and scores on three grids, with strides 8, 16 and
//! 32. Convert the boxes back to the original image coordinates. Keep @c person
//! boxes above @ref Settings::threshold. Remove boxes that overlap a
//! higher-scoring box too much. This removal is called non-maximum suppression.
// ****************************************************************************
class YoloxPersons final: public robotik::CameraDetector
{
public:

    struct Settings
    {
        float threshold = 0.3F; //!< Smallest score kept.
        float overlap = 0.45F;  //!< Intersection over union of a duplicate.
        //! Time between two runs (s): the camera gives 30 images a second,
        //! the tracker predicts between two runs. 0.1 s: about 0.1 s of
        //! computing per simulated second.
        robotik::Seconds period{ 0.1 };
    };

    //! @param p_model The file yolox_nano.onnx (or yolox_s.onnx).
    YoloxPersons(std::filesystem::path const& p_model, Settings p_settings);
    ~YoloxPersons() override;

    void detect(robotik::CameraFrame const& p_frame,
                robotik::Detections& p_detections) override;

private:

    std::unique_ptr<OnnxModel> m_model;
    Settings m_settings;
    std::vector<float> m_input;
    std::unique_ptr<ResizeTables> m_tables;
    //! Time of the last run.
    robotik::Seconds m_last{ -1e9 };
};

// ****************************************************************************
//! Tells who a tracked person is from the face (YuNet MIT + SFace
//! Apache-2.0, from the OpenCV Zoo).
//!
//! YuNet finds a face and five points: the eyes, nose and mouth corners.
//! Rotate, resize and move the face into a 112-pixel square using these points.
//! SFace then produces 128 numbers. Compare faces with their cosine score. A
//! score of at least @ref Settings::match means the same person. Otherwise
//! create a new identity, named after the track where the face first appeared.
// ****************************************************************************
class FaceIdentity final: public robotik::CameraDetector
{
public:

    struct Settings
    {
        float face_threshold = 0.6F; //!< Smallest face score kept.
        float match = 0.363F;        //!< Cosine of the same person (SFace).
        int min_face = 24;           //!< Smallest face width (pixels).
        //! Time between two searches of faces (s), while a track has none.
        robotik::Seconds period{ 0.5 };
    };

    //! @param p_faces The file of YuNet; @param p_embedder the file of SFace.
    FaceIdentity(std::filesystem::path const& p_faces,
                 std::filesystem::path const& p_embedder,
                 Settings p_settings);
    ~FaceIdentity() override;

    void detect(robotik::CameraFrame const& p_frame,
                robotik::Detections& p_detections) override;

    //! Forgets the faces (a new run).
    void reset();

    //! @return Number of people told apart.
    [[nodiscard]] std::size_t countIdentities() const
    {
        return m_identities.size();
    }

private:

    struct Face
    {
        std::array<float, 4> box;     //!< x0, y0, x1, y1 (pixels).
        std::array<float, 10> points; //!< Five points x, y.
        float score;
    };

    struct Identity
    {
        int id;                         //!< Name of the belief: person_<id>.
        std::array<float, 128> feature; //!< Mean of the unit features.
        int count;
    };

    std::vector<Face> findFaces(robotik::Image const& p_image,
                                Region const& p_region);
    std::array<float, 128> embed(robotik::Image const& p_image,
                                 Face const& p_face);
    int identify(std::array<float, 128> const& p_feature,
                 int p_track,
                 robotik::Seconds p_now);

    std::unique_ptr<OnnxModel> m_faces;
    std::unique_ptr<OnnxModel> m_embedder;
    Settings m_settings;
    std::vector<Identity> m_identities;
    //! Identity of each track already told.
    std::map<int, int> m_track_identity;
    //! Store when each identity was last seen and which track showed it. Do not
    //! give the same identity to two people visible at once, even if their
    //! faces look similar.
    std::map<int, std::pair<robotik::Seconds, int>> m_identity_seen;
    std::vector<float> m_input;
    std::unique_ptr<ResizeTables> m_tables;
    //! Time of the last search of faces.
    robotik::Seconds m_last{ -1e9 };
};

} // namespace reception
