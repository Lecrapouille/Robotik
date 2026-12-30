// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file YoloxDetector.hpp
//! Finds objects of chosen kinds (people, cups, bottles...) in the colour
//! picture of a camera, with the network YOLOX (Apache-2.0, Megvii), trained
//! on the 80 kinds of the COCO data set. Shared by the demos Reception
//! (people) and HumanoidWalk (cups).
//!
//! @par Contract
//! - Promises: adds one detection per object found, labelled with its COCO
//!   name (@c "person" is @c robotik::PERSON_LABEL, @c "cup"), with its box,
//!   its centre and the score of the network. Boxes of one kind that cover
//!   each other too much are kept once (the best). At most one run per
//!   @ref robotik::onnx::YoloxDetector::Settings::period of camera time.
//! - Expects: the file yolox_nano.onnx (or yolox_s.onnx); an RGB or RGBA
//!   picture. Without a picture (headless) the stage does nothing.
//! - Errors: an unknown kind or an empty list throws
//!   @c std::invalid_argument; a file that is not a model throws
//!   @c std::runtime_error. Both in the setup of a scenario.
//! - Limits: the score is not a probability: it says how sure the network
//!   is, not how often it is right. The network is trained on photos; the
//!   rendered objects of the simulator may be missed.
// ****************************************************************************

#pragma once

#include "OnnxVision.hpp"

#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace robotik::onnx
{

//! The 80 kinds of objects of COCO, in the order of the outputs of YOLOX.
inline constexpr std::array<std::string_view, 80> COCO_NAMES = {
    "person",        "bicycle",      "car",
    "motorcycle",    "airplane",     "bus",
    "train",         "truck",        "boat",
    "traffic light", "fire hydrant", "stop sign",
    "parking meter", "bench",        "bird",
    "cat",           "dog",          "horse",
    "sheep",         "cow",          "elephant",
    "bear",          "zebra",        "giraffe",
    "backpack",      "umbrella",     "handbag",
    "tie",           "suitcase",     "frisbee",
    "skis",          "snowboard",    "sports ball",
    "kite",          "baseball bat", "baseball glove",
    "skateboard",    "surfboard",    "tennis racket",
    "bottle",        "wine glass",   "cup",
    "fork",          "knife",        "spoon",
    "bowl",          "banana",       "apple",
    "sandwich",      "orange",       "broccoli",
    "carrot",        "hot dog",      "pizza",
    "donut",         "cake",         "chair",
    "couch",         "potted plant", "bed",
    "dining table",  "toilet",       "tv",
    "laptop",        "mouse",        "remote",
    "keyboard",      "cell phone",   "microwave",
    "oven",          "toaster",      "sink",
    "refrigerator",  "book",         "clock",
    "vase",          "scissors",     "teddy bear",
    "hair drier",    "toothbrush"
};

// ****************************************************************************
//! A stage of the @c robotik::PerceptionPipeline that finds objects of the
//! chosen COCO kinds with YOLOX.
//!
//! Why: a person detector and a cup detector are the same network with
//! another output read. One class keeps the resize, the decoding and the
//! removal of duplicates in one place for every demo.
//!
//! How: resize the picture into a 416 pixel square with grey borders. The
//! network proposes, in each cell of three grids (strides 8, 16, 32), a box,
//! an objectness and 80 class scores. The score of a kind is objectness x
//! class score. Keep the boxes of the chosen kinds above
//! @ref Settings::threshold, back in the pixels of the picture, then remove
//! the boxes of a kind that cover a better one of the same kind by more
//! than @ref Settings::overlap (intersection over union).
//!
//! @code
//! // demos/HumanoidWalk/src/Cafe.cpp
//! robotik::onnx::YoloxDetector::Settings eyes;
//! eyes.classes = { "cup" };
//! pipeline.add<robotik::onnx::YoloxDetector>(model, eyes);
//! pipeline.add<robotik::DepthEstimator>(3);
//! @endcode
// ****************************************************************************
class YoloxDetector final: public robotik::CameraDetector
{
public:

    //! Side of the square input of YOLOX-Nano.
    static constexpr int SIZE = 416;
    //! Grey of the borders.
    static constexpr float PAD = 114.0F;
    //! Values per cell: 4 box + objectness + 80 classes.
    static constexpr std::size_t WIDTH = 85U;

    // ************************************************************************
    //! What the detector keeps.
    // ************************************************************************
    struct Settings
    {
        //! COCO names of the kinds to find (@ref COCO_NAMES).
        std::vector<std::string> classes{ "person" };
        float threshold = 0.3F; //!< Smallest score kept.
        float overlap = 0.45F;  //!< Intersection over union of a duplicate.
        //! Time between two runs: the camera gives more pictures than the
        //! network can read, a tracker predicts between two runs.
        robotik::Seconds period{ 0.1 };
    };

    //! @param p_model The file yolox_nano.onnx (or yolox_s.onnx).
    //! @param p_settings The kinds to find and the thresholds.
    YoloxDetector(std::filesystem::path const& p_model, Settings p_settings)
        : m_model(openModel(p_model)),
          m_settings(std::move(p_settings)),
          m_tables(std::make_unique<ResizeTables>())
    {
        if (m_settings.classes.empty())
        {
            throw std::invalid_argument("YOLOX: no kind of object to find");
        }
        for (std::string const& name : m_settings.classes)
        {
            auto const found = std::ranges::find(COCO_NAMES, name);
            if (found == COCO_NAMES.end())
            {
                throw std::invalid_argument(
                    "YOLOX: '" + name +
                    "' is not a COCO kind (cup, person, bottle...)");
            }
            m_indexes.push_back(
                static_cast<std::size_t>(found - COCO_NAMES.begin()));
        }
        m_boxes.resize(m_indexes.size());
        m_scores.resize(m_indexes.size());
    }

    // -------------------------------------------------------------------------
    void detect(robotik::CameraFrame const& p_frame,
                robotik::Detections& p_detections) override
    {
        robotik::Image const& image = p_frame.rgb;
        if (image.isEmpty() || channels(image) == 0 ||
            p_frame.stamp - m_last < m_settings.period)
        {
            return;
        }
        m_last = p_frame.stamp;
        float const scale = std::min(float(SIZE) / float(image.width()),
                                     float(SIZE) / float(image.height()));
        letterbox(image,
                  whole(image),
                  SIZE,
                  scale,
                  PAD,
                  false,
                  m_input,
                  m_tables->columns,
                  m_tables->rows);
        std::vector<Ort::Value> out = m_model->run(m_input, SIZE);
        float const* rows = out.front().GetTensorData<float>();
        for (std::size_t k = 0; k < m_indexes.size(); ++k)
        {
            m_boxes[k].clear();
            m_scores[k].clear();
        }

        // Decode the three grids: centre and size in pixels of the input.
        std::size_t index = 0;
        for (int const stride : { 8, 16, 32 })
        {
            int const cells = SIZE / stride;
            for (int gy = 0; gy < cells; ++gy)
            {
                for (int gx = 0; gx < cells; ++gx, ++index)
                {
                    float const* r = rows + index * WIDTH;
                    for (std::size_t k = 0; k < m_indexes.size(); ++k)
                    {
                        float const score = r[4] * r[5U + m_indexes[k]];
                        if (score < m_settings.threshold)
                        {
                            continue;
                        }
                        float const cx =
                            (r[0] + float(gx)) * float(stride) / scale;
                        float const cy =
                            (r[1] + float(gy)) * float(stride) / scale;
                        float const w = std::exp(r[2]) * float(stride) / scale;
                        float const h = std::exp(r[3]) * float(stride) / scale;
                        m_boxes[k].push_back({ cx - 0.5F * w,
                                               cy - 0.5F * h,
                                               cx + 0.5F * w,
                                               cy + 0.5F * h });
                        m_scores[k].push_back(score);
                    }
                }
            }
        }
        float const right = float(image.width() - 1U);
        float const bottom = float(image.height() - 1U);
        for (std::size_t k = 0; k < m_indexes.size(); ++k)
        {
            for (std::size_t const i :
                 suppress(m_boxes[k], m_scores[k], m_settings.overlap))
            {
                std::array<float, 4> const& b = m_boxes[k][i];
                robotik::Detection& found = p_detections.items.emplace_back();
                found.label = std::string(COCO_NAMES[m_indexes[k]]);
                found.confidence = m_scores[k][i];
                found.box = { int(std::clamp(b[0], 0.0F, right)),
                              int(std::clamp(b[1], 0.0F, bottom)),
                              int(std::clamp(b[2], 0.0F, right)),
                              int(std::clamp(b[3], 0.0F, bottom)) };
                found.center = { 0.5F * float(found.box[0] + found.box[2]),
                                 0.5F * float(found.box[1] + found.box[3]) };
            }
        }
    }

private:

    std::unique_ptr<OnnxModel> m_model;
    Settings m_settings;
    //! Index in COCO_NAMES of each kind of @ref Settings::classes.
    std::vector<std::size_t> m_indexes;
    std::vector<float> m_input;
    std::unique_ptr<ResizeTables> m_tables;
    //! Boxes and scores of each kind, kept from picture to picture.
    std::vector<std::vector<std::array<float, 4>>> m_boxes;
    std::vector<std::vector<float>> m_scores;
    //! Time of the last run.
    robotik::Seconds m_last{ -1e9 };
};

} // namespace robotik::onnx
