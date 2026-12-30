// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PeopleDetectors.hpp"

#include "onnx/OnnxVision.hpp"

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <string>

namespace reception
{

using robotik::onnx::channels;
using robotik::onnx::letterbox;
using robotik::onnx::OnnxModel;
using robotik::onnx::openModel;
using robotik::onnx::Region;
using robotik::onnx::ResizeTables;
using robotik::onnx::sample;
using robotik::onnx::suppress;
using robotik::onnx::whole;

//! Side of the square input of YuNet.
static constexpr int YUNET_SIZE = 640;
//! An identity seen on a track less than this ago (s) is not given to
//! another track: the tracker drops a track after 1 s unseen.
static constexpr double BUSY_IDENTITY_S = 1.0;
//! Side of the aligned face of SFace.
static constexpr int SFACE_SIZE = 112;
//! Where the five points of a face fall in the 112 pixel square of SFace
//! (the reference of ArcFace): eyes, nose, mouth corners.
static constexpr std::array<float, 10> FACE_REFERENCE = {
    38.2946F, 51.6963F, 73.5318F, 51.5014F, 56.0252F,
    71.7366F, 41.5493F, 92.3655F, 70.7299F, 92.2041F
};

// -----------------------------------------------------------------------------
// ============================================================================
FaceIdentity::FaceIdentity(std::filesystem::path const& p_faces,
                           std::filesystem::path const& p_embedder,
                           Settings p_settings)
    : m_faces(openModel(p_faces)),
      m_embedder(openModel(p_embedder)),
      m_settings(p_settings),
      m_tables(std::make_unique<ResizeTables>())
{
}

FaceIdentity::~FaceIdentity() = default;

// -----------------------------------------------------------------------------
void FaceIdentity::reset()
{
    m_identities.clear();
    m_track_identity.clear();
    m_identity_seen.clear();
    m_last = robotik::Seconds(-1e9);
}

// -----------------------------------------------------------------------------
std::vector<FaceIdentity::Face> FaceIdentity::findFaces(robotik::Image const& p_image,
                                                       Region const& p_region)
{
    // The region is scaled up to the input when it is small: a face far
    // away gets more pixels than in the whole image.
    float const scale = std::min(float(YUNET_SIZE) / p_region.w, float(YUNET_SIZE) / p_region.h);
    letterbox(p_image, p_region, YUNET_SIZE, scale, 0.0F, false, m_input, m_tables->columns, m_tables->rows);
    std::vector<Ort::Value> out = m_faces->run(m_input, YUNET_SIZE);
    std::vector<std::array<float, 4>> boxes;
    std::vector<float> scores;
    std::vector<std::array<float, 10>> points;
    for (int const stride : { 8, 16, 32 })
    {
        std::string const s = std::to_string(stride);
        float const* cls = out[m_faces->output("cls_" + s)].GetTensorData<float>();
        float const* obj = out[m_faces->output("obj_" + s)].GetTensorData<float>();
        float const* box = out[m_faces->output("bbox_" + s)].GetTensorData<float>();
        float const* kps = out[m_faces->output("kps_" + s)].GetTensorData<float>();
        int const cols = YUNET_SIZE / stride;
        for (int i = 0; i < cols * cols; ++i)
        {
            float const score = std::sqrt(std::clamp(cls[i], 0.0F, 1.0F) *
                                          std::clamp(obj[i], 0.0F, 1.0F));
            if (score < m_settings.face_threshold)
            {
                continue;
            }
            float const c = float(i % cols);
            float const r = float(i / cols);
            float const cx = p_region.x + (c + box[4 * i + 0]) * float(stride) / scale;
            float const cy = p_region.y + (r + box[4 * i + 1]) * float(stride) / scale;
            float const w = std::exp(box[4 * i + 2]) * float(stride) / scale;
            float const h = std::exp(box[4 * i + 3]) * float(stride) / scale;
            boxes.push_back({ cx - 0.5F * w, cy - 0.5F * h, cx + 0.5F * w, cy + 0.5F * h });
            scores.push_back(score);
            std::array<float, 10> p{};
            for (std::size_t k = 0; k < 5U; ++k)
            {
                std::size_t const at = 10U * std::size_t(i) + 2U * k;
                p[2U * k] = p_region.x + (kps[at] + c) * float(stride) / scale;
                p[2U * k + 1U] = p_region.y + (kps[at + 1U] + r) * float(stride) / scale;
            }
            points.push_back(p);
        }
    }
    std::vector<Face> faces;
    for (std::size_t const k : suppress(boxes, scores, 0.3F))
    {
        faces.push_back({ boxes[k], points[k], scores[k] });
    }
    return faces;
}

// -----------------------------------------------------------------------------
std::array<float, 128> FaceIdentity::embed(robotik::Image const& p_image, Face const& p_face)
{
    // Similarity from the reference square to the image, by least squares
    // (Umeyama): image = s R reference + t, with a = s cos, b = s sin.
    float mx = 0, my = 0, rx = 0, ry = 0;
    for (std::size_t k = 0; k < 5U; ++k)
    {
        mx += p_face.points[2U * k] / 5.0F;
        my += p_face.points[2U * k + 1U] / 5.0F;
        rx += FACE_REFERENCE[2U * k] / 5.0F;
        ry += FACE_REFERENCE[2U * k + 1U] / 5.0F;
    }
    float num_a = 0, num_b = 0, den = 0;
    for (std::size_t k = 0; k < 5U; ++k)
    {
        float const px = FACE_REFERENCE[2U * k] - rx, py = FACE_REFERENCE[2U * k + 1U] - ry;
        float const qx = p_face.points[2U * k] - mx, qy = p_face.points[2U * k + 1U] - my;
        num_a += px * qx + py * qy;
        num_b += px * qy - py * qx;
        den += px * px + py * py;
    }
    float const a = num_a / den;
    float const b = num_b / den;
    int const step = channels(p_image);
    std::size_t const plane = std::size_t(SFACE_SIZE) * SFACE_SIZE;
    m_input.resize(3U * plane);
    for (int y = 0; y < SFACE_SIZE; ++y)
    {
        for (int x = 0; x < SFACE_SIZE; ++x)
        {
            float const px = float(x) - rx, py = float(y) - ry;
            float const u = a * px - b * py + mx;
            float const v = b * px + a * py + my;
            std::size_t const i = std::size_t(y) * SFACE_SIZE + std::size_t(x);
            m_input[i] = sample(p_image, step, u, v, 0, 0.0F);             // R
            m_input[plane + i] = sample(p_image, step, u, v, 1, 0.0F);     // G
            m_input[2U * plane + i] = sample(p_image, step, u, v, 2, 0.0F); // B
        }
    }
    std::vector<Ort::Value> out = m_embedder->run(m_input, SFACE_SIZE);
    float const* values = out.front().GetTensorData<float>();
    std::array<float, 128> feature{};
    float norm = 0.0F;
    for (std::size_t i = 0; i < feature.size(); ++i)
    {
        feature[i] = values[i];
        norm += values[i] * values[i];
    }
    norm = std::sqrt(std::max(norm, 1e-12F));
    for (float& value : feature)
    {
        value /= norm;
    }
    return feature;
}

// -----------------------------------------------------------------------------
int FaceIdentity::identify(std::array<float, 128> const& p_feature, int p_track,
                           robotik::Seconds p_now)
{
    Identity* best = nullptr;
    float best_cosine = m_settings.match;
    for (Identity& identity : m_identities)
    {
        // Seen just now on another track: this face is someone else (the
        // faces of the people of the simulation look alike).
        if (auto const seen = m_identity_seen.find(identity.id);
            seen != m_identity_seen.end() && seen->second.second != p_track &&
            p_now - seen->second.first < robotik::Seconds(BUSY_IDENTITY_S))
        {
            continue;
        }
        float cosine = 0.0F;
        float norm = 0.0F;
        for (std::size_t i = 0; i < p_feature.size(); ++i)
        {
            cosine += p_feature[i] * identity.feature[i];
            norm += identity.feature[i] * identity.feature[i];
        }
        cosine /= std::sqrt(std::max(norm, 1e-12F));
        if (cosine >= best_cosine)
        {
            best_cosine = cosine;
            best = &identity;
        }
    }
    if (best == nullptr)
    {
        // A new face: the identity takes the name of its first track.
        m_identities.push_back({ p_track, p_feature, 1 });
        return p_track;
    }
    // The mean of the features gets surer with each view.
    for (std::size_t i = 0; i < p_feature.size(); ++i)
    {
        best->feature[i] = (best->feature[i] * float(best->count) + p_feature[i]) /
                           float(best->count + 1);
    }
    ++best->count;
    return best->id;
}

// -----------------------------------------------------------------------------
void FaceIdentity::detect(robotik::CameraFrame const& p_frame,
                          robotik::Detections& p_detections)
{
    robotik::Image const& image = p_frame.rgb;
    if (image.isEmpty() || channels(image) == 0)
    {
        return;
    }
    // Only tracks that are not told yet need a face, and the faces are
    // looked for in the upper half of their boxes only, a few times a
    // second.
    float x0 = float(image.width()), y0 = float(image.height()),
          x1 = 0.0F, y1 = 0.0F;
    for (robotik::Detection const& d : p_detections.items)
    {
        if (d.label == robotik::PERSON_LABEL && d.id > 0 && !m_track_identity.contains(d.id))
        {
            x0 = std::min(x0, float(d.box[0]));
            y0 = std::min(y0, float(d.box[1]));
            x1 = std::max(x1, float(d.box[2] + 1));
            y1 = std::max(y1, 0.5F * float(d.box[1] + d.box[3]) + 1.0F);
        }
    }
    std::vector<Face> faces;
    if (x1 > x0 && y1 > y0 && p_frame.stamp - m_last >= robotik::Seconds(m_settings.period))
    {
        m_last = p_frame.stamp;
        faces = findFaces(image, { x0, y0, x1 - x0, y1 - y0 });
    }
    for (robotik::Detection& person : p_detections.items)
    {
        if (person.label != robotik::PERSON_LABEL || person.id <= 0)
        {
            continue;
        }
        int const track = person.id;
        if (auto const told = m_track_identity.find(track); told != m_track_identity.end())
        {
            person.id = told->second;
            m_identity_seen[told->second] = { p_frame.stamp, track };
            continue;
        }
        // The face whose centre is in the upper half of the box.
        for (Face const& face : faces)
        {
            float const cx = 0.5F * (face.box[0] + face.box[2]);
            float const cy = 0.5F * (face.box[1] + face.box[3]);
            bool const inside = cx >= float(person.box[0]) && cx <= float(person.box[2]) &&
                                cy >= float(person.box[1]) &&
                                cy <= 0.5F * float(person.box[1] + person.box[3]);
            if (inside && face.box[2] - face.box[0] >= float(m_settings.min_face))
            {
                int const identity = identify(embed(image, face), track, p_frame.stamp);
                m_track_identity[track] = identity;
                m_identity_seen[identity] = { p_frame.stamp, track };
                person.id = identity;
                break;
            }
        }
    }
}

} // namespace reception
