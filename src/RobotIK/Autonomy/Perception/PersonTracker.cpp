// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Perception/PersonTracker.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>

namespace robotik
{

/// Speed variance of a new track: a person may walk in any direction
/// ((2 m/s)^2).
static constexpr double NEW_SPEED_VARIANCE = 4.0;

// -----------------------------------------------------------------------------
/// Moves one axis of a constant velocity Kalman filter by @p p_dt.
/// @param p_position, p_velocity The state along the axis.
/// @param p_cov (position variance, covariance, velocity variance).
/// @param p_q Variance of the acceleration noise per second.
static void predictAxis(double& p_position,
                        double p_velocity,
                        std::array<double, 3>& p_cov,
                        double p_dt,
                        double p_q)
{
    p_position += p_velocity * p_dt;
    auto& [pp, pv, vv] = p_cov;
    pp += 2.0 * p_dt * pv + p_dt * p_dt * vv + p_q * p_dt * p_dt * p_dt / 3.0;
    pv += p_dt * vv + p_q * p_dt * p_dt / 2.0;
    vv += p_q * p_dt;
}

// -----------------------------------------------------------------------------
/// Corrects one axis of a constant velocity Kalman filter with a measured
/// position @p p_measure of variance @p p_r.
static void correctAxis(double& p_position,
                        double& p_velocity,
                        std::array<double, 3>& p_cov,
                        double p_measure,
                        double p_r)
{
    auto& [pp, pv, vv] = p_cov;
    double const s = pp + p_r;
    double const kp = pp / s;
    double const kv = pv / s;
    double const innovation = p_measure - p_position;
    p_position += kp * innovation;
    p_velocity += kv * innovation;
    vv -= kv * pv;
    pv *= (1.0 - kp);
    pp *= (1.0 - kp);
}

// -----------------------------------------------------------------------------
void PersonTracker::detect(CameraFrame const& /*p_frame*/,
                           Detections& p_detections)
{
    track(p_detections);
}

// -----------------------------------------------------------------------------
void PersonTracker::reset()
{
    m_tracks.clear();
    m_next_id = 1;
}

// -----------------------------------------------------------------------------
std::optional<Vector3> PersonTracker::locate(Detection const& p_detection,
                                             Detections const& p_frame) const
{
    CameraIntrinsics const& lens = p_frame.intrinsics;
    double const box_height =
        static_cast<double>(p_detection.box[3] - p_detection.box[1] + 1);
    // Pinhole: a person of known height H seen h pixels tall is at
    // depth fy * H / h along the optical axis.
    std::optional<double> from_box;
    if (p_detection.box[3] > p_detection.box[1])
    {
        from_box = lens.fy * m_settings.person_height.value() / box_height;
    }
    std::optional<double> depth;
    if (p_detection.position)
    {
        depth = p_detection.position->z;
    }
    double z = 0.0;
    if (depth && (*depth <= m_settings.depth_range.value() || !from_box))
    {
        return p_frame.camera * *p_detection.position;
    }
    if (depth && from_box)
    {
        // Mix by variance: the depth error grows with the square of the
        // distance (about 1 % x z m), the box error with the distance (10 %).
        double const var_depth = std::pow(0.01 * *depth * *depth, 2.0);
        double const var_box = std::pow(0.1 * *from_box, 2.0);
        z = (*depth / var_depth + *from_box / var_box) /
            (1.0 / var_depth + 1.0 / var_box);
    }
    else if (from_box)
    {
        z = *from_box;
    }
    else
    {
        return std::nullopt;
    }
    Vector3 const ray =
        lens.getRay(p_detection.center[0], p_detection.center[1]);
    if (ray.z <= 1e-9)
    {
        return std::nullopt;
    }
    return p_frame.camera * (ray * (z / ray.z));
}

// -----------------------------------------------------------------------------
void PersonTracker::predict(Seconds p_stamp)
{
    double const q =
        m_settings.acceleration_noise * m_settings.acceleration_noise;
    for (Track& track : m_tracks)
    {
        double const dt = (p_stamp - track.stamp).value();
        if (dt <= 0.0)
        {
            continue;
        }
        predictAxis(track.position.x, track.velocity.x, track.cov_x, dt, q);
        predictAxis(track.position.y, track.velocity.y, track.cov_y, dt, q);
        track.stamp = p_stamp;
    }
}

// -----------------------------------------------------------------------------
void PersonTracker::correct(Track& p_track,
                            Vector3 const& p_point,
                            Seconds p_stamp)
{
    double const r =
        m_settings.measure_noise.value() * m_settings.measure_noise.value();
    correctAxis(
        p_track.position.x, p_track.velocity.x, p_track.cov_x, p_point.x, r);
    correctAxis(
        p_track.position.y, p_track.velocity.y, p_track.cov_y, p_point.y, r);
    p_track.position.z = p_point.z;
    p_track.seen = p_stamp;
    ++p_track.hits;
    if (p_track.id == 0 && p_track.hits >= m_settings.confirm_after)
    {
        p_track.id = m_next_id++;
    }
}

// -----------------------------------------------------------------------------
void PersonTracker::match(std::vector<Seen> const& p_seen,
                          std::vector<bool>& p_taken,
                          std::vector<bool>& p_used,
                          bool p_confirmed_only,
                          Detections& p_detections)
{
    // Every pair inside the gate, nearest first.
    std::vector<std::tuple<double, std::size_t, std::size_t>> pairs;
    for (std::size_t s = 0; s < p_seen.size(); ++s)
    {
        if (p_used[s])
        {
            continue;
        }
        for (std::size_t t = 0; t < m_tracks.size(); ++t)
        {
            if (p_taken[t] || (p_confirmed_only && m_tracks[t].id == 0))
            {
                continue;
            }
            double const distance =
                std::hypot(p_seen[s].point.x - m_tracks[t].position.x,
                           p_seen[s].point.y - m_tracks[t].position.y);
            if (distance <= m_settings.gate.value())
            {
                pairs.emplace_back(distance, s, t);
            }
        }
    }
    std::ranges::sort(pairs);
    Pose const to_optical = p_detections.camera.inverse();
    for (auto const& [distance, s, t] : pairs)
    {
        if (p_used[s] || p_taken[t])
        {
            continue;
        }
        p_used[s] = true;
        p_taken[t] = true;
        Track& track = m_tracks[t];
        correct(track, p_seen[s].point, p_detections.stamp);
        if (track.id != 0)
        {
            Detection& detection = p_detections.items[p_seen[s].index];
            detection.id = track.id;
            detection.position = to_optical * track.position;
        }
    }
}

// -----------------------------------------------------------------------------
void PersonTracker::track(Detections& p_detections)
{
    // The people of this frame, split by how sure the detector is.
    std::vector<Seen> sure;
    std::vector<Seen> unsure;
    for (std::size_t i = 0; i < p_detections.items.size(); ++i)
    {
        Detection& detection = p_detections.items[i];
        if (detection.label != PERSON_LABEL ||
            detection.confidence < m_settings.low_confidence)
        {
            continue;
        }
        detection.id = -1;
        std::optional<Vector3> const point = locate(detection, p_detections);
        if (!point)
        {
            continue;
        }
        Seen const seen{ i, *point, detection.confidence };
        (detection.confidence >= m_settings.high_confidence ? sure : unsure)
            .push_back(seen);
    }

    predict(p_detections.stamp);

    // ByteTrack: the sure detections take any track, then the unsure ones
    // keep the confirmed tracks left alive (a person half hidden).
    std::vector<bool> taken(m_tracks.size(), false);
    std::vector<bool> used_sure(sure.size(), false);
    std::vector<bool> used_unsure(unsure.size(), false);
    match(sure, taken, used_sure, false, p_detections);
    match(unsure, taken, used_unsure, true, p_detections);

    // A sure detection that matches nothing starts a track.
    for (std::size_t s = 0; s < sure.size(); ++s)
    {
        if (used_sure[s])
        {
            continue;
        }
        Track& track = m_tracks.emplace_back();
        double const r =
            m_settings.measure_noise.value() * m_settings.measure_noise.value();
        track.position = sure[s].point;
        track.cov_x = { r, 0.0, NEW_SPEED_VARIANCE };
        track.cov_y = { r, 0.0, NEW_SPEED_VARIANCE };
        track.stamp = p_detections.stamp;
        track.seen = p_detections.stamp;
        track.hits = 1U;
        if (track.hits >= m_settings.confirm_after)
        {
            track.id = m_next_id++;
            p_detections.items[sure[s].index].id = track.id;
        }
    }

    // A track not matched for too long is a person gone.
    std::erase_if(
        m_tracks,
        [this, &p_detections](Track const& p_track)
        { return p_detections.stamp - p_track.seen > m_settings.lost_after; });
}

} // namespace robotik
