// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PluginCanvas.hpp
//! What a plugin draws in its panel of the simulator: texts, buttons, curves.
//!
//! @par Contract
//! - Promises: a widget that the host does not have does nothing.
//! - Expects: a canvas is used during the draw call that gives it only.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Package/Plugin/PluginABI.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>

namespace robotik
{

// ****************************************************************************
//! Drawing surface implemented by the host. Valid only during a draw.
//!
//! A plugin cannot call Dear ImGui: the host and the plugin may be built
//! by two compilers, and a headless host has no window. So a panel draws
//! through this small set of widgets, which the simulator turns into ImGui
//! calls. Every method does nothing (or returns false) when the host does
//! not provide the widget, so a panel also works with an older host. The
//! canvas is an immediate-mode surface: draw everything at each call, keep
//! no pointer to it.
//!
//! @code
//! p_host.addPanel("laps", "Laps", [this](robotik::Canvas const& p_canvas)
//! {
//!     p_canvas.text("Laps: " + std::to_string(m_laps));
//!     if (p_canvas.button("Reset"))
//!         m_laps = 0;
//!     (void)p_canvas.checkbox("Show path", m_show_path);
//! });
//! @endcode
// ****************************************************************************
class Canvas
{
public:

    //! @param p_canvas Canvas given by the host to the draw function.
    explicit Canvas(RobotIKCanvas const* p_canvas = nullptr)
        : m_canvas(p_canvas)
    {
    }

    // -------------------------------------------------------------------------
    //! Writes one line of text.
    //! @param p_line Text to write.
    // -------------------------------------------------------------------------
    void text(std::string_view p_line) const
    {
        if (!offers(&RobotIKCanvas::text))
        {
            return;
        }
        std::string line(p_line);
        m_canvas->text(m_canvas, line.c_str());
    }

    // -------------------------------------------------------------------------
    //! Writes one line of text in a color.
    //! @param p_red Red in [0, 1].
    //! @param p_green Green in [0, 1].
    //! @param p_blue Blue in [0, 1].
    //! @param p_line Text to write.
    // -------------------------------------------------------------------------
    void textColored(float p_red,
                     float p_green,
                     float p_blue,
                     std::string_view p_line) const
    {
        if (!offers(&RobotIKCanvas::text_colored))
        {
            return;
        }
        std::string line(p_line);
        m_canvas->text_colored(m_canvas, p_red, p_green, p_blue, line.c_str());
    }

    // -------------------------------------------------------------------------
    //! Draws a button.
    //! @param p_label Text on the button.
    //! @return True when clicked.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool button(std::string_view p_label) const
    {
        if (!offers(&RobotIKCanvas::button))
        {
            return false;
        }
        std::string label(p_label);
        return m_canvas->button(m_canvas, label.c_str()) != 0;
    }

    // -------------------------------------------------------------------------
    //! Draws a check box bound to a boolean.
    //! @param p_label Text next to the box.
    //! @param p_value Value shown and changed by the user.
    //! @return True when the user changed it.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool checkbox(std::string_view p_label, bool& p_value) const
    {
        if (!offers(&RobotIKCanvas::checkbox))
        {
            return false;
        }
        int value = p_value ? 1 : 0;
        std::string label(p_label);
        bool const changed =
            m_canvas->checkbox(m_canvas, label.c_str(), &value) != 0;
        p_value = value != 0;
        return changed;
    }

    // -------------------------------------------------------------------------
    //! Draws an integer slider.
    //! @param p_label Text next to the slider.
    //! @param p_value Value shown and changed by the user.
    //! @param p_min Lowest value.
    //! @param p_max Highest value.
    //! @return True when the user changed it.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool sliderInt(std::string_view p_label,
                                 int& p_value,
                                 int p_min,
                                 int p_max) const
    {
        if (!offers(&RobotIKCanvas::slider_int))
        {
            return false;
        }
        std::string label(p_label);
        return m_canvas->slider_int(
                   m_canvas, label.c_str(), &p_value, p_min, p_max) != 0;
    }

    // -------------------------------------------------------------------------
    //! Draws a radio button.
    //! @param p_label Text next to the button.
    //! @param p_active True to draw it selected.
    //! @return True when clicked.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool radio(std::string_view p_label, bool p_active) const
    {
        if (!offers(&RobotIKCanvas::radio))
        {
            return false;
        }
        std::string label(p_label);
        return m_canvas->radio(m_canvas, label.c_str(), p_active ? 1 : 0) != 0;
    }

    // -------------------------------------------------------------------------
    //! Tells whether a key is held while this panel has the keyboard focus.
    //! A panel that drives a robot with the keys reads them every frame; the
    //! keys never reach it while the user types or looks at another panel.
    //! @param p_key Upper-case letter or digit ('W'), or a ROBOTIK_KEY_*.
    //! @return True while held; false on a host without keys (headless).
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isKeyDown(std::int32_t p_key) const
    {
        if (!offers(&RobotIKCanvas::key_down))
        {
            return false;
        }
        return m_canvas->key_down(m_canvas, p_key) != 0;
    }

    // -------------------------------------------------------------------------
    //! Draws values as a line, oldest first (a curve over time).
    //! @param p_label Text next to the curve (its current value, say).
    //! @param p_values Values to draw.
    //! @param p_min Value at the bottom of the curve.
    //! @param p_max Value at the top of the curve.
    // -------------------------------------------------------------------------
    void plotLines(std::string_view p_label,
                   std::span<float const> p_values,
                   float p_min,
                   float p_max) const
    {
        if (!offers(&RobotIKCanvas::plot_lines))
        {
            return;
        }
        std::string label(p_label);
        m_canvas->plot_lines(m_canvas,
                             label.c_str(),
                             p_values.data(),
                             static_cast<std::int32_t>(p_values.size()),
                             p_min,
                             p_max);
    }

    // -------------------------------------------------------------------------
    //! Puts the next widget on the same line as the last one: buttons in a
    //! row or a grid. No effect on a host without it.
    // -------------------------------------------------------------------------
    void sameLine() const
    {
        if (offers(&RobotIKCanvas::same_line))
        {
            m_canvas->same_line(m_canvas);
        }
    }

    //! Draws a horizontal line.
    void separator() const
    {
        if (offers(&RobotIKCanvas::separator))
        {
            m_canvas->separator(m_canvas);
        }
    }

private:

    // -------------------------------------------------------------------------
    //! @return True when the host draws @p p_function: an older host has a
    //!   shorter table, which ends before it.
    // -------------------------------------------------------------------------
    template <class Function>
    [[nodiscard]] bool offers(Function RobotIKCanvas::* p_function) const
    {
        if (m_canvas == nullptr)
        {
            return false;
        }
        auto const* const start = reinterpret_cast<std::byte const*>(m_canvas);
        auto const* const end =
            reinterpret_cast<std::byte const*>(&(m_canvas->*p_function)) +
            sizeof(Function);
        return end - start <= static_cast<std::ptrdiff_t>(m_canvas->size) &&
               m_canvas->*p_function != nullptr;
    }

    //! C canvas of the host, or null.
    RobotIKCanvas const* m_canvas = nullptr;
};

} // namespace robotik
