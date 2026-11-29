// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PeopleDetectors.hpp"

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <string>

namespace reception
{

/// Side of the square input of YOLOX-Nano.
static constexpr int YOLOX_SIZE = 416;
/// Grey of the borders of YOLOX.
static constexpr float YOLOX_PAD = 114.0F;
/// Side of the square input of YuNet.
static constexpr int YUNET_SIZE = 640;
/// Side of the aligned face of SFace.
static constexpr int SFACE_SIZE = 112;
/// Where the five points of a face fall in the 112 pixel square of SFace
/// (the reference of ArcFace): eyes, nose, mouth corners.
static constexpr std::array<float, 10> FACE_REFERENCE = {
    38.2946F, 51.6963F, 73.5318F, 51.5014F, 56.0252F,
    71.7366F, 41.5493F, 92.3655F, 70.7299F, 92.2041F
};

// ****************************************************************************
/// One ONNX session with its names.
// ****************************************************************************
struct OnnxModel
{
    explicit OnnxModel(std::filesystem::path const& p_file)
        : env(ORT_LOGGING_LEVEL_ERROR, "robotik_reception"),
          session(env, p_file.c_str(), options()),
          memory(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
    {
        Ort::AllocatorWithDefaultOptions allocator;
        input = session.GetInputNameAllocated(0, allocator).get();
        for (std::size_t i = 0; i < session.GetOutputCount(); ++i)
        {
            outputs.push_back(session.GetOutputNameAllocated(i, allocator).get());
        }
    }

    static Ort::SessionOptions options()
    {
        Ort::SessionOptions options;
        options.SetIntraOpNumThreads(2);
        options.SetInterOpNumThreads(1);
        return options;
    }

    /// Runs the network on a 1 x 3 x side x side tensor.
    std::vector<Ort::Value> run(std::vector<float>& p_input, int p_side)
    {
        std::array<int64_t, 4> const shape{ 1, 3, p_side, p_side };
        Ort::Value tensor = Ort::Value::CreateTensor<float>(
            memory, p_input.data(), p_input.size(), shape.data(), shape.size());
        char const* const in[] = { input.c_str() };
        std::vector<char const*> out;
        for (std::string const& name : outputs)
        {
            out.push_back(name.c_str());
        }
        return session.Run(Ort::RunOptions{ nullptr }, in, &tensor, 1U,
                           out.data(), out.size());
    }

    /// The index of the output named @p p_name.
    std::size_t output(std::string const& p_name) const
    {
        auto const found = std::ranges::find(outputs, p_name);
        if (found == outputs.end())
        {
            throw std::runtime_error("ONNX model has no output '" + p_name + "'");
        }
        return static_cast<std::size_t>(found - outputs.begin());
    }

    Ort::Env env;
    Ort::Session session;
    Ort::MemoryInfo memory;
    std::string input;
    std::vector<std::string> outputs;
};

/// Opens a model; an error names the file.
static std::unique_ptr<OnnxModel> open(std::filesystem::path const& p_file)
{
    try
    {
        return std::make_unique<OnnxModel>(p_file);
    }
    catch (Ort::Exception const& e)
    {
        throw std::runtime_error("ONNX model '" + p_file.string() + "': " + e.what());
    }
}

/// Bytes per pixel of a colour image, or 0 when it is not RGB or RGBA.
static int channels(robotik::Image const& p_image)
{
    switch (p_image.format())
    {
        case robotik::PixelFormat::RGB8:
            return 3;
        case robotik::PixelFormat::RGBA8:
            return 4;
        case robotik::PixelFormat::Gray8:
        case robotik::PixelFormat::Depth32F:
            return 0;
    }
    return 0;
}

/// Bilinear value of channel @p p_c (0 = R) at (x, y), or @p p_pad outside.
static float sample(robotik::Image const& p_image, int p_step,
                    float p_x, float p_y, int p_c, float p_pad)
{
    int const w = static_cast<int>(p_image.width());
    int const h = static_cast<int>(p_image.height());
    if (p_x < 0.0F || p_y < 0.0F || p_x > float(w - 1) || p_y > float(h - 1))
    {
        return p_pad;
    }
    int const x0 = static_cast<int>(p_x);
    int const y0 = static_cast<int>(p_y);
    int const x1 = std::min(x0 + 1, w - 1);
    int const y1 = std::min(y0 + 1, h - 1);
    float const fx = p_x - float(x0);
    float const fy = p_y - float(y0);
    auto at = [&](int p_px, int p_py)
    {
        std::uint8_t const* row = p_image.row<std::uint8_t>(std::uint32_t(p_py));
        return float(row[p_px * p_step + p_c]);
    };
    float const top = at(x0, y0) * (1.0F - fx) + at(x1, y0) * fx;
    float const bottom = at(x0, y1) * (1.0F - fx) + at(x1, y1) * fx;
    return top * (1.0F - fy) + bottom * fy;
}

/// Fills a 3 x side x side tensor with the image scaled by @p p_scale from
/// the top left corner (letterbox), channels in BGR order.
static void letterbox(robotik::Image const& p_image, int p_side, float p_scale,
                      float p_pad, std::vector<float>& p_out)
{
    int const step = channels(p_image);
    std::size_t const plane = std::size_t(p_side) * std::size_t(p_side);
    p_out.resize(3U * plane);
    for (int y = 0; y < p_side; ++y)
    {
        for (int x = 0; x < p_side; ++x)
        {
            float const u = (float(x) + 0.5F) / p_scale - 0.5F;
            float const v = (float(y) + 0.5F) / p_scale - 0.5F;
            std::size_t const i = std::size_t(y) * std::size_t(p_side) + std::size_t(x);
            p_out[i] = sample(p_image, step, u, v, 2, p_pad);             // B
            p_out[plane + i] = sample(p_image, step, u, v, 1, p_pad);     // G
            p_out[2U * plane + i] = sample(p_image, step, u, v, 0, p_pad); // R
        }
    }
}

/// Intersection over union of two boxes x0, y0, x1, y1.
static float overlap(std::array<float, 4> const& p_a, std::array<float, 4> const& p_b)
{
    float const w = std::max(0.0F, std::min(p_a[2], p_b[2]) - std::max(p_a[0], p_b[0]));
    float const h = std::max(0.0F, std::min(p_a[3], p_b[3]) - std::max(p_a[1], p_b[1]));
    float const inter = w * h;
    float const area_a = (p_a[2] - p_a[0]) * (p_a[3] - p_a[1]);
    float const area_b = (p_b[2] - p_b[0]) * (p_b[3] - p_b[1]);
    return inter / std::max(1e-6F, area_a + area_b - inter);
}

/// Indexes of the boxes kept by non-maximum suppression, best first.
static std::vector<std::size_t> suppress(std::vector<std::array<float, 4>> const& p_boxes,
                                         std::vector<float> const& p_scores,
                                         float p_overlap)
{
    std::vector<std::size_t> order(p_boxes.size());
    std::iota(order.begin(), order.end(), 0U);
    std::ranges::sort(order, [&](std::size_t a, std::size_t b)
                      { return p_scores[a] > p_scores[b]; });
    std::vector<std::size_t> kept;
    for (std::size_t const i : order)
    {
        bool const duplicate = std::ranges::any_of(
            kept, [&](std::size_t k) { return overlap(p_boxes[i], p_boxes[k]) > p_overlap; });
        if (!duplicate)
        {
            kept.push_back(i);
        }
    }
    return kept;
}

// ============================================================================
YoloxPersons::YoloxPersons(std::filesystem::path const& p_model, Settings p_settings)
    : m_model(open(p_model)), m_settings(p_settings)
{
}

YoloxPersons::~YoloxPersons() = default;

void YoloxPersons::detect(robotik::CameraFrame const& p_frame,
                          robotik::Detections& p_detections)
{
    robotik::Image const& image = p_frame.rgb;
    if (image.empty() || channels(image) == 0)
    {
        return;
    }
    float const scale = std::min(float(YOLOX_SIZE) / float(image.width()),
                                 float(YOLOX_SIZE) / float(image.height()));
    letterbox(image, YOLOX_SIZE, scale, YOLOX_PAD, m_input);
    std::vector<Ort::Value> out = m_model->run(m_input, YOLOX_SIZE);
    float const* rows = out.front().GetTensorData<float>();
    std::size_t const width = 85U; // 4 box + objectness + 80 classes

    // Decode the three grids: centre and size in pixels of the input.
    std::vector<std::array<float, 4>> boxes;
    std::vector<float> scores;
    std::size_t index = 0;
    for (int const stride : { 8, 16, 32 })
    {
        int const cells = YOLOX_SIZE / stride;
        for (int gy = 0; gy < cells; ++gy)
        {
            for (int gx = 0; gx < cells; ++gx, ++index)
            {
                float const* r = rows + index * width;
                float const score = r[4] * r[5]; // objectness x class person
                if (score < m_settings.threshold)
                {
                    continue;
                }
                float const cx = (r[0] + float(gx)) * float(stride) / scale;
                float const cy = (r[1] + float(gy)) * float(stride) / scale;
                float const w = std::exp(r[2]) * float(stride) / scale;
                float const h = std::exp(r[3]) * float(stride) / scale;
                boxes.push_back({ cx - 0.5F * w, cy - 0.5F * h, cx + 0.5F * w, cy + 0.5F * h });
                scores.push_back(score);
            }
        }
    }
    float const right = float(image.width() - 1U);
    float const bottom = float(image.height() - 1U);
    for (std::size_t const k : suppress(boxes, scores, m_settings.overlap))
    {
        std::array<float, 4> const& b = boxes[k];
        robotik::Detection& person = p_detections.items.emplace_back();
        person.label = robotik::PERSON_LABEL;
        person.confidence = scores[k];
        person.box = { int(std::clamp(b[0], 0.0F, right)), int(std::clamp(b[1], 0.0F, bottom)),
                       int(std::clamp(b[2], 0.0F, right)), int(std::clamp(b[3], 0.0F, bottom)) };
        person.center = { 0.5F * float(person.box[0] + person.box[2]),
                          0.5F * float(person.box[1] + person.box[3]) };
    }
}

// ============================================================================
FaceIdentity::FaceIdentity(std::filesystem::path const& p_faces,
                           std::filesystem::path const& p_embedder,
                           Settings p_settings)
    : m_faces(open(p_faces)), m_embedder(open(p_embedder)), m_settings(p_settings)
{
}

FaceIdentity::~FaceIdentity() = default;

void FaceIdentity::reset()
{
    m_identities.clear();
    m_track_identity.clear();
}

std::vector<FaceIdentity::Face> FaceIdentity::findFaces(robotik::Image const& p_image)
{
    float const scale = std::min(float(YUNET_SIZE) / float(p_image.width()),
                                 float(YUNET_SIZE) / float(p_image.height()));
    letterbox(p_image, YUNET_SIZE, scale, 0.0F, m_input);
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
            float const cx = (c + box[4 * i + 0]) * float(stride) / scale;
            float const cy = (r + box[4 * i + 1]) * float(stride) / scale;
            float const w = std::exp(box[4 * i + 2]) * float(stride) / scale;
            float const h = std::exp(box[4 * i + 3]) * float(stride) / scale;
            boxes.push_back({ cx - 0.5F * w, cy - 0.5F * h, cx + 0.5F * w, cy + 0.5F * h });
            scores.push_back(score);
            std::array<float, 10> p{};
            for (std::size_t k = 0; k < 5U; ++k)
            {
                std::size_t const at = 10U * std::size_t(i) + 2U * k;
                p[2U * k] = (kps[at] + c) * float(stride) / scale;
                p[2U * k + 1U] = (kps[at + 1U] + r) * float(stride) / scale;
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

int FaceIdentity::identify(std::array<float, 128> const& p_feature, int p_track)
{
    Identity* best = nullptr;
    float best_cosine = m_settings.match;
    for (Identity& identity : m_identities)
    {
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

void FaceIdentity::detect(robotik::CameraFrame const& p_frame,
                          robotik::Detections& p_detections)
{
    robotik::Image const& image = p_frame.rgb;
    if (image.empty() || channels(image) == 0)
    {
        return;
    }
    // Only tracks that are not told yet need a face.
    bool any = false;
    for (robotik::Detection const& d : p_detections.items)
    {
        any = any || (d.label == robotik::PERSON_LABEL && d.id > 0 &&
                      !m_track_identity.contains(d.id));
    }
    std::vector<Face> faces;
    if (any)
    {
        faces = findFaces(image);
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
                int const identity = identify(embed(image, face), track);
                m_track_identity[track] = identity;
                person.id = identity;
                break;
            }
        }
    }
}

} // namespace reception
