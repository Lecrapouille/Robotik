// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PersonTracker.hpp
//! Matches people seen in successive images, so the robot can keep an estimate
//! of where each person is going.
//!
//! A person detector finds boxes in each image. The tracker links these boxes
//! across images. It predicts each person position, matches new boxes to those
//! predictions, and keeps missing people briefly when they are hidden. The
//! method follows ByteTrack (Zhang et al., 2022), using floor coordinates
//! instead of image coordinates. See doc/concepts/08-perceiving-people.md.
//!
//! @par Contract
//! - Identity: a confirmed person keeps the same id while seen at least once
//! within @ref PersonTracker::Settings::lost_after. Ids are never reused.
//! Matched detections receive that id and a smoothed @c position. Others
//! receive @c id = -1.
//! - Input: detections use @ref PERSON_LABEL and have image boxes. @ref
//! DepthEstimator adds depth when available. The camera position in @ref
//! Detections uses the coordinates of the robot estimates, with Z up.
//! - Limits: match the nearest pairs first instead of solving a full assignment
//! problem with the Hungarian method. The results agree when people are farther
//! apart than the matching limit. Appearance is not used. People crossing close
//! together may exchange ids.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! A stage of the @ref PerceptionPipeline that tracks the people.
//!
//! The robot needs to recognise the person it greeted earlier and estimate how
//! fast that person is approaching. Add this stage after the person detector
//! and @ref DepthEstimator. For each person, estimate a floor position from the
//! depth image. Use the box height when depth is missing or too far away. Match
//! reliable detections first, then less reliable ones to remaining tracks. A
//! Kalman filter smooths the estimated positions and speeds. @ref
//! Beliefs::update saves each result as @c person_<id>.
//!
//! @code
//! robotik::PerceptionPipeline pipeline;
//! pipeline.add<MyPersonDetector>();               // boxes labelled "person"
//! pipeline.add<robotik::DepthEstimator>(3);
//! pipeline.add<robotik::PersonTracker>();
//! beliefs.update(pipeline.process(frame));   // person_1, person_2 ...
//! @endcode
// ****************************************************************************
class PersonTracker final: public CameraDetector
{
public:

    // ************************************************************************
    //! What the tracker assumes. The defaults suit people who walk in a hall
    //! seen by a RealSense D435 at 30 Hz.
    // ************************************************************************
    struct Settings
    {
        //! A detection at least this sure starts a track and is matched
        //! first; a less sure one only keeps a track alive.
        float high_confidence = 0.5F;
        //! A detection less sure than this is ignored.
        float low_confidence = 0.1F;
        //! Largest distance between a prediction and its detection (m).
        Length gate{ 1.0 };
        //! Number of matches before a track gets an id.
        std::uint32_t confirm_after = 3U;
        //! Time without a match before a track is dropped.
        Seconds lost_after{ 1.0 };
        //! Height of a person, for the distance from the box height (m).
        Length person_height{ 1.7 };
        //! Beyond this depth (m), the depth of the camera is noisy: the
        //! height of the box gives the distance too, and the two are mixed.
        Length depth_range{ 5.0 };
        //! Random walk of the speed of a person (m/s per s^1/2): how fast a
        //! person may change speed.
        double acceleration_noise = 1.0;
        //! Noise of a measured position (m).
        Length measure_noise{ 0.1 };
    };

    // ************************************************************************
    //! One person followed in time, in the frame of the beliefs: what a
    //! reader of the tracker needs. The state of the filter is private.
    // ************************************************************************
    struct Track
    {
        //! Id of the track; 0 while not confirmed.
        int id = 0;
        //! Filtered position on the floor (m); z is the last measured one.
        Vector3 position = Vector3::ZERO;
        //! Filtered velocity on the floor.
        Vector3mps velocity = Vector3mps::ZERO;
        //! Time of the state.
        Seconds stamp{ 0.0 };
    };

    PersonTracker() = default;
    //! @param p_settings What the tracker assumes.
    explicit PersonTracker(Settings const& p_settings) : m_settings(p_settings)
    {
    }

    // -------------------------------------------------------------------------
    //! Tracks the people of one frame (see the class).
    // -------------------------------------------------------------------------
    void detect(CameraFrame const& p_frame, Detections& p_detections) override;

    // -------------------------------------------------------------------------
    //! Same as @ref detect, without an image: for detections made elsewhere.
    //! @param p_detections Detections with their camera pose and stamp.
    // -------------------------------------------------------------------------
    void track(Detections& p_detections);

    // -------------------------------------------------------------------------
    //! Forgets every track (a new run). Ids start again at 1.
    // -------------------------------------------------------------------------
    void reset();

    // -------------------------------------------------------------------------
    //! @return The tracks, confirmed or not.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<Track const> getTracks() const
    {
        return m_tracks;
    }

private:

    //! What the tracker keeps of a track besides its @ref Track: the
    //! constant velocity Kalman filter and the counts that confirm it or
    //! drop it. Same index as in @ref m_tracks.
    struct Filter
    {
        //! Position (m) and velocity (m/s) along x and y, in SI.
        Vector3 position = Vector3::ZERO;
        Vector3 velocity = Vector3::ZERO;
        //! Covariances of (position, velocity) along x and along y.
        std::array<double, 3> cov_x{ 1.0, 0.0, 1.0 };
        std::array<double, 3> cov_y{ 1.0, 0.0, 1.0 };
        //! Time of the last match.
        Seconds seen{ 0.0 };
        //! Number of matches.
        std::uint32_t hits = 0;
    };

    //! A detection of a person with its point in the frame of the beliefs.
    struct Seen
    {
        std::size_t index; //!< In Detections::items.
        Vector3 point;     //!< On the floor, frame of the beliefs.
        float confidence;  //!< Of the detector.
    };

    //! Point of a detection in the frame of the beliefs, if it has one.
    [[nodiscard]] std::optional<Vector3>
    locate(Detection const& p_detection, Detections const& p_frame) const;
    //! Moves every track to @p p_stamp.
    void predict(Seconds p_stamp);
    //! Matches @p p_seen to the tracks not in @p p_taken, nearest first.
    void match(std::vector<Seen> const& p_seen,
               std::vector<bool>& p_taken,
               std::vector<bool>& p_used,
               bool p_confirmed_only,
               Detections& p_detections);
    //! Corrects track @p p_index with a measured point.
    void correct(std::size_t p_index, Vector3 const& p_point, Seconds p_stamp);
    //! Writes the state of the filter of track @p p_index in its @ref Track.
    void publish(std::size_t p_index);

    //! What the tracker assumes.
    Settings m_settings;
    //! The tracks.
    std::vector<Track> m_tracks;
    //! The filter of each track, same index.
    std::vector<Filter> m_filters;
    //! Next id given to a confirmed track.
    int m_next_id = 1;
};

} // namespace robotik
