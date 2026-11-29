// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file PersonTracker.hpp
/// Gives each person seen by a camera a number that stays the same from one
/// image to the next, and a position on the floor that does not jump.
///
/// A person detector finds boxes in one image; it does not know that the box
/// of this image is the same person as the box of the image before. The
/// tracker makes this link: it predicts where each known person is now,
/// matches the new boxes to these predictions, and keeps a person for a time
/// when nobody sees it (a person behind another one). The method is the one
/// of ByteTrack (Zhang et al., 2022), on the floor plane instead of the
/// image: see doc/concepts/08-perceiving-people.md.
///
/// @par Contract
/// - Promises: a confirmed track keeps its id while it is matched at least
///   once in @ref PersonTracker::Settings::lost_after; ids are never used
///   twice; a detection matched to a confirmed track gets its @c id and a
///   filtered @c position, the others get @c id = -1.
/// - Expects: detections labelled @ref PERSON_LABEL, after the stages that
///   give them a box and, when the camera has one, a depth
///   (@ref DepthEstimator). The camera pose of @ref Detections is in the
///   frame of the beliefs, z up.
/// - Limits: the matching is greedy (nearest pairs first), not the
///   Hungarian method: it is the same when people are more than a gate
///   apart. No appearance: two people who cross close may swap their ids.
#pragma once

#include "RobotIK/Autonomy/Perception/Detector.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace robotik
{

// ****************************************************************************
/// A stage of the @ref PerceptionPipeline that tracks the people.
///
/// Why: the robot must know that the person who comes to the desk is the
/// person it greeted at the door, and how fast this person comes. When: put
/// it after the person detector and the @ref DepthEstimator. How: each frame,
/// for each detection of a person, it finds a point on the floor (the depth,
/// or the height of the box when the depth is missing or too far), then
/// matches these points to the tracks in two passes, as ByteTrack: first the
/// sure detections, then the unsure ones with the tracks left. A constant
/// velocity Kalman filter smooths each track. @ref WorldModel::update then
/// makes the belief @c person_<id> of each tracked detection.
///
/// @code
/// robotik::PerceptionPipeline pipeline;
/// pipeline.add<MyPersonDetector>();               // boxes labelled "person"
/// pipeline.add<robotik::DepthEstimator>(3);
/// pipeline.add<robotik::PersonTracker>();
/// world_model.update(pipeline.process(frame));   // person_1, person_2 ...
/// @endcode
// ****************************************************************************
class PersonTracker final: public Detector
{
public:

    // ************************************************************************
    /// What the tracker assumes. The defaults suit people who walk in a hall
    /// seen by a RealSense D435 at 30 Hz.
    // ************************************************************************
    struct Settings
    {
        /// A detection at least this sure starts a track and is matched
        /// first; a less sure one only keeps a track alive.
        float high_confidence = 0.5F;
        /// A detection less sure than this is ignored.
        float low_confidence = 0.1F;
        /// Largest distance between a prediction and its detection (m).
        double gate = 1.0;
        /// Number of matches before a track gets an id.
        std::uint32_t confirm_after = 3U;
        /// Time without a match before a track is dropped.
        Seconds lost_after{ 1.0 };
        /// Height of a person, for the distance from the box height (m).
        double person_height = 1.7;
        /// Beyond this depth (m), the depth of the camera is noisy: the
        /// height of the box gives the distance too, and the two are mixed.
        double depth_range = 5.0;
        /// Random walk of the speed of a person (m/s per s^1/2): how fast a
        /// person may change speed.
        double acceleration_noise = 1.0;
        /// Noise of a measured position (m).
        double measure_noise = 0.1;
    };

    // ************************************************************************
    /// One person followed in time, in the frame of the beliefs.
    // ************************************************************************
    struct Track
    {
        /// Id of the track; 0 while not confirmed.
        int id = 0;
        /// Filtered position on the floor (m); z is the last measured one.
        Vector3 position = Vector3::ZERO;
        /// Filtered velocity on the floor (m/s).
        Vector3 velocity = Vector3::ZERO;
        /// Covariances of (position, velocity) along x and along y.
        std::array<double, 3> cov_x{ 1.0, 0.0, 1.0 };
        std::array<double, 3> cov_y{ 1.0, 0.0, 1.0 };
        /// Time of the state.
        Seconds stamp{ 0.0 };
        /// Time of the last match.
        Seconds seen{ 0.0 };
        /// Number of matches.
        std::uint32_t hits = 0;
    };

    PersonTracker() = default;
    /// @param p_settings What the tracker assumes.
    explicit PersonTracker(Settings const& p_settings) : m_settings(p_settings) {}

    // -------------------------------------------------------------------------
    /// Tracks the people of one frame (see the class).
    // -------------------------------------------------------------------------
    void detect(CameraFrame const& p_frame, Detections& p_detections) override;

    // -------------------------------------------------------------------------
    /// Same as @ref detect, without an image: for detections made elsewhere.
    /// @param p_detections Detections with their camera pose and stamp.
    // -------------------------------------------------------------------------
    void track(Detections& p_detections);

    // -------------------------------------------------------------------------
    /// Forgets every track (a new run). Ids start again at 1.
    // -------------------------------------------------------------------------
    void reset();

    // -------------------------------------------------------------------------
    /// @return The tracks, confirmed or not.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<Track const> getTracks() const
    {
        return m_tracks;
    }

private:

    /// A detection of a person with its point in the frame of the beliefs.
    struct Seen
    {
        std::size_t index; ///< In Detections::items.
        Vector3 point;     ///< On the floor, frame of the beliefs.
        float confidence;  ///< Of the detector.
    };

    /// Point of a detection in the frame of the beliefs, if it has one.
    [[nodiscard]] std::optional<Vector3> locate(Detection const& p_detection,
                                                Detections const& p_frame) const;
    /// Moves every track to @p p_stamp.
    void predict(Seconds p_stamp);
    /// Matches @p p_seen to the tracks not in @p p_taken, nearest first.
    void match(std::vector<Seen> const& p_seen,
               std::vector<bool>& p_taken,
               std::vector<bool>& p_used,
               bool p_confirmed_only,
               Detections& p_detections);
    /// Corrects a track with a measured point.
    void correct(Track& p_track, Vector3 const& p_point, Seconds p_stamp);

    /// What the tracker assumes.
    Settings m_settings;
    /// The tracks.
    std::vector<Track> m_tracks;
    /// Next id given to a confirmed track.
    int m_next_id = 1;
};

} // namespace robotik
