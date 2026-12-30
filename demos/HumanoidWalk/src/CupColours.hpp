// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file CupColours.hpp
//! Tells which cup a detector found from the colour of its glaze: YOLOX says
//! "a cup", this stage says "the coffee" or "the espresso". What is inside
//! a mug cannot be seen; the colour of the mug can.
//!
//! @par Contract
//! - Promises: a detection of the kind given (@c cup) whose box shows enough
//!   pixels of one colour near a reference takes the name of that
//!   reference; the others keep their kind, so the beliefs ignore them.
//! - Expects: an RGB or RGBA picture; the boxes of the detector before it.
//! - Limits: the hue of the glaze only. Two cups of the same colour cannot
//!   be told apart; a strong coloured light changes the hue.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"

#include <array>
#include <string>
#include <vector>

// ****************************************************************************
//! A stage of the @c robotik::PerceptionPipeline that names a detection by
//! its colour.
//!
//! How: take the middle of the box (the edges show the table behind),
//! keep the pixels coloured enough (saturation and value above
//! @ref Settings), and average their hue on the circle of hues. The name of
//! the nearest reference hue is given when it is nearer than
//! @ref Settings::tolerance.
//!
//! Why the hue: the shade changes the brightness of a glaze much more than
//! its hue. A table of brown wood has a low value and is mostly cut out.
//!
//! @code
//! pipeline.add<robotik::onnx::YoloxDetector>(model, eyes);       // "cup"
//! pipeline.add<CupColours>(std::vector<CupColours::Colour>{
//!     { "coffee", CupColours::hueOf(1.0, 0.80, 0.34) },
//!     { "espresso", CupColours::hueOf(0.93, 0.38, 0.21) } });
//! pipeline.add<robotik::DepthEstimator>(3);
//! @endcode
// ****************************************************************************
class CupColours final: public robotik::CameraDetector
{
public:

    //! A name and the hue that gives it (degrees, 0 = red, 120 = green).
    struct Colour
    {
        std::string name;
        double hue = 0.0;
    };

    //! What a pixel of glaze looks like.
    struct Settings
    {
        //! Kind of the detections to name.
        std::string kind = "cup";
        //! Largest hue difference to a reference (degrees).
        double tolerance = 12.0;
        //! Smallest saturation and value of a pixel of glaze, in [0, 1].
        double saturation = 0.4;
        double value = 0.45;
        //! Smallest part of the middle of the box that must be glaze.
        double coverage = 0.08;
    };

    //! @param p_colours The names and their hues.
    explicit CupColours(std::vector<Colour> p_colours);
    //! @param p_colours The names and their hues.
    //! @param p_settings What a pixel of glaze looks like.
    CupColours(std::vector<Colour> p_colours, Settings p_settings);

    //! Names the detections of @ref Settings::kind (see the class).
    void detect(robotik::CameraFrame const& p_frame,
                robotik::Detections& p_detections) override;

    //! @return The hue (degrees, in [0, 360)) of a colour given as red,
    //! green and blue in [0, 1].
    [[nodiscard]] static double
    hueOf(double p_red, double p_green, double p_blue);

private:

    //! @return The mean hue of the glaze in the middle of @p p_box, or a
    //! negative number when too few pixels are glaze.
    [[nodiscard]] double glazeHue(robotik::Image const& p_image,
                                  std::array<int, 4> const& p_box) const;

    std::vector<Colour> m_colours;
    Settings m_settings;
};
