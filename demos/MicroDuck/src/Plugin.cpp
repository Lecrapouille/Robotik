// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "DuckScenario.hpp"
#include "PollenScenario.hpp"

#include "RobotIK/Simulation/Package/Plugin/PluginAPI.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <numbers>
#include <span>
#include <string>

//! Trunk below this stands for a duck that is down (home is about 0.12 m).
#define FALLEN_HEIGHT_M 0.07

// -----------------------------------------------------------------------------
//! Prints numbers with a printf format, checked by the compiler.
[[gnu::format(printf, 1, 2)]] static std::string format(char const* p_format,
                                                        ...)
{
    char line[96];
    va_list args;
    va_start(args, p_format);
    std::vsnprintf(line, sizeof(line), p_format, args);
    va_end(args);
    return line;
}

//! Speeds of the keys (m/s, rad/s), inside max_command of the policy.
#define KEY_FORWARD 0.3
#define KEY_LATERAL 0.2
#define KEY_TURN 0.8
//! Speed of the head under the keys (rad/s) and its limit (rad).
#define HEAD_RATE 0.8
#define HEAD_LIMIT 0.6
//! How long the panel shows the last sound (s).
#define SAID_S 1.5

// ****************************************************************************
//! Microduck walking by a learned policy, in RobotIK (MuJoCo) or in Pollen's
//! simulator. The plugin owns the clock (host.clock: plugin) and lets the
//! scenario logic move the run forward (DuckDriver::advance). Its panel
//! changes the walk and head commands (sliders or keys), starts activities
//! and shows the commanded and measured speeds.
// ****************************************************************************
class MicroDuckPlugin final: public robotik::ScenarioPlugin
{
public:

    // -----------------------------------------------------------------------------
    static robotik::PluginInfo describe()
    {
        return { .id = "robotik.microduck" };
    }

    // -----------------------------------------------------------------------------
    MicroDuckPlugin()
        : ScenarioPlugin(
              { { "drive", robotik::logic<DuckScenario>() },
                { "tour", robotik::logic<DuckScenario>() },
                { "walk_forward", robotik::logic<DuckScenario>() },
                { "pollen_drive", robotik::logic<PollenScenario>() },
                { "pollen_walk_forward", robotik::logic<PollenScenario>() } })
    {
    }

    // -----------------------------------------------------------------------------
    void setup(robotik::Host& p_host, std::string_view p_scenario) override
    {
        ScenarioPlugin::setup(p_host, p_scenario);
        m_logged.clear();
        m_keys = {};
        m_request.clear();
        m_cancel = false;
        m_walking = false;
        m_sound = {};
        m_said_left = 0.0;
        m_running.clear();
        p_host.addPanel("microduck",
                        "Micro Duck",
                        [this](robotik::Canvas const& p_canvas)
                        { draw(p_canvas); });
    }

    // -----------------------------------------------------------------------------
    void update(robotik::Host& p_host, robotik::Seconds p_dt) override
    {
        DuckDriver* duck = logic<DuckDriver>();
        robotik::Simulation* simulation = p_host.simulation();
        if (duck == nullptr || simulation == nullptr)
        {
            return;
        }
        drive(*duck, p_dt);
        if (m_cancel)
        {
            duck->cancelActivity(*simulation);
        }
        else if (!m_request.empty())
        {
            duck->startActivity(*simulation, m_request);
        }
        m_request.clear();
        m_cancel = false;
        m_said_left = std::max(0.0, m_said_left - p_dt.value());
        if (!m_sound.tag.empty())
        {
            auto const said = duck->quack(m_sound.tag);
            m_said = said ? std::string(m_sound.label) + "!"
                          : std::string(m_sound.label) + ": " + said.error();
            m_said_left = SAID_S;
            m_sound = {};
        }
        duck->advance(*simulation, p_dt);
        m_running = std::string(duck->getActivity(*simulation));
        // Log a new error once, not at each frame.
        if (duck->getError() != m_logged)
        {
            m_logged = duck->getError();
            if (!m_logged.empty())
            {
                p_host.log(ROBOTIK_LOG_ERROR, m_logged);
            }
        }
    }

    // -----------------------------------------------------------------------------
    void stop(robotik::Host&) override
    {
        if (DuckDriver* duck = logic<DuckDriver>())
        {
            duck->stop();
        }
    }

private:

    //! Keys held in the last frame of the panel.
    struct Keys
    {
        bool forward = false, backward = false;
        bool turn_left = false, turn_right = false;
        bool step_left = false, step_right = false;
        bool head_up = false, head_down = false;
        bool head_left = false, head_right = false;
        bool roll_left = false, roll_right = false;
        //! A walk key was held: its release stops the duck.
        bool walking = false;
    };

    // -----------------------------------------------------------------------------
    //! @return @p p_value moved by @p p_step toward + or -, within the limit.
    static robotik::Radians
    turnHead(robotik::Radians p_value, bool p_plus, bool p_minus, double p_step)
    {
        double const value = p_value.value() + (p_plus ? p_step : 0.0) -
                             (p_minus ? p_step : 0.0);
        return robotik::Radians(std::clamp(value, -HEAD_LIMIT, HEAD_LIMIT));
    }

    // -----------------------------------------------------------------------------
    //! Applies the keys read by the panel: a walk key held gives its speed,
    //! its release stops; a head key turns the head at HEAD_RATE.
    void drive(DuckDriver& p_duck, robotik::Seconds p_dt)
    {
        Keys const& k = m_keys;
        bool const walking = k.forward || k.backward || k.turn_left ||
                             k.turn_right || k.step_left || k.step_right;
        if (walking)
        {
            auto axis = [](bool p_plus, bool p_minus, double p_speed)
            { return (p_plus ? p_speed : 0.0) - (p_minus ? p_speed : 0.0); };
            p_duck.setCommand({ robotik::LinearVelocity(
                                    axis(k.forward, k.backward, KEY_FORWARD)),
                                robotik::LinearVelocity(axis(
                                    k.step_left, k.step_right, KEY_LATERAL)),
                                robotik::AngularVelocity(axis(
                                    k.turn_left, k.turn_right, KEY_TURN)) });
        }
        else if (m_walking)
        {
            p_duck.setCommand({});
        }
        m_walking = walking;

        double const step = HEAD_RATE * p_dt.value();
        DuckHead head = p_duck.getHead();
        head.head_pitch =
            turnHead(head.head_pitch, k.head_down, k.head_up, step);
        head.head_yaw =
            turnHead(head.head_yaw, k.head_left, k.head_right, step);
        head.head_roll =
            turnHead(head.head_roll, k.roll_right, k.roll_left, step);
        p_duck.setHead(head);
    }

    // -----------------------------------------------------------------------------
    //! Reads the keys while the panel has the focus (applied in update).
    void readKeys(robotik::Canvas const& p_canvas)
    {
        m_keys.forward = p_canvas.isKeyDown(ROBOTIK_KEY_UP);
        m_keys.backward = p_canvas.isKeyDown(ROBOTIK_KEY_DOWN);
        m_keys.turn_left = p_canvas.isKeyDown(ROBOTIK_KEY_LEFT);
        m_keys.turn_right = p_canvas.isKeyDown(ROBOTIK_KEY_RIGHT);
        m_keys.step_left = p_canvas.isKeyDown('B');
        m_keys.step_right = p_canvas.isKeyDown('N');
        m_keys.head_up = p_canvas.isKeyDown('I');
        m_keys.head_down = p_canvas.isKeyDown('K');
        m_keys.head_left = p_canvas.isKeyDown('J');
        m_keys.head_right = p_canvas.isKeyDown('L');
        m_keys.roll_left = p_canvas.isKeyDown('U');
        m_keys.roll_right = p_canvas.isKeyDown('O');
    }

    // -----------------------------------------------------------------------------
    //! The other simulator: a button opens its window, apart from RobotIK.
    void drawViewer(robotik::Canvas const& p_canvas, DuckDriver& p_duck)
    {
        if (!p_duck.hasViewer())
        {
            return;
        }
        bool const connected = p_duck.getError().empty();
        if (p_canvas.button(connected
                                ? "Restart Pollen with its window (then Replay)"
                                : "Open the Pollen simulator window"))
        {
            auto const opened = p_duck.openViewer();
            if (!opened)
            {
                m_viewer_error = opened.error();
            }
            else
            {
                m_viewer_error.clear();
            }
        }
        std::string const state = p_duck.pollViewer();
        if (!m_viewer_error.empty())
        {
            p_canvas.textColored(0.90F, 0.25F, 0.25F, m_viewer_error);
        }
        else if (!state.empty())
        {
            p_canvas.text(state);
        }
    }

    // -----------------------------------------------------------------------------
    //! The walk command (sliders and keys).
    void drawCommand(robotik::Canvas const& p_canvas, DuckDriver& p_duck)
    {
        // Sliders speak cm/s and deg/s; the command is SI.
        robotik::PlanarVelocity command = p_duck.getCommand();
        int vx = static_cast<int>(std::lround(command.forward.value() * 100.0));
        int vy = static_cast<int>(std::lround(command.lateral.value() * 100.0));
        int yaw = static_cast<int>(std::lround(command.yaw.value() * DEG));
        p_canvas.text("Walk command (applied at once)");
        if (p_canvas.sliderInt("forward cm/s", vx, -40, 40))
        {
            command.forward = robotik::LinearVelocity(vx / 100.0);
        }
        if (p_canvas.sliderInt("left cm/s", vy, -30, 30))
        {
            command.lateral = robotik::LinearVelocity(vy / 100.0);
        }
        if (p_canvas.sliderInt("turn deg/s", yaw, -57, 57))
        {
            command.yaw = robotik::AngularVelocity(yaw / DEG);
        }
        if (p_canvas.button("Stop"))
        {
            command = {};
        }
        p_duck.setCommand(command);
        p_canvas.text("Keys (click the panel first): arrows walk and turn,");
        p_canvas.text("B/N step left/right, I/K J/L U/O head pitch yaw roll");
    }

    // -----------------------------------------------------------------------------
    //! The head command (sliders in degrees).
    void drawHead(robotik::Canvas const& p_canvas, DuckDriver& p_duck)
    {
        DuckHead head = p_duck.getHead();
        int const limit = static_cast<int>(HEAD_LIMIT * DEG);
        auto slider = [&](char const* p_label, robotik::Radians& p_angle)
        {
            int value = static_cast<int>(std::lround(p_angle.value() * DEG));
            if (p_canvas.sliderInt(p_label, value, -limit, limit))
            {
                p_angle = robotik::Radians(value / DEG);
            }
        };
        p_canvas.text("Head (offsets from home, deg)");
        slider("neck pitch", head.neck_pitch);
        slider("head pitch", head.head_pitch);
        slider("head yaw", head.head_yaw);
        slider("head roll", head.head_roll);
        if (p_canvas.button("Center the head"))
        {
            head = {};
        }
        p_duck.setHead(head);
    }

    // -----------------------------------------------------------------------------
    //! Buttons in a grid of @p p_columns, oldest first.
    //! @return Index of the clicked button, or -1.
    template <class T, class Label>
    static int grid(robotik::Canvas const& p_canvas,
                    std::span<T const> p_items,
                    std::size_t p_columns,
                    Label p_label)
    {
        int clicked = -1;
        for (std::size_t i = 0; i < p_items.size(); ++i)
        {
            if (i % p_columns != 0)
            {
                p_canvas.sameLine();
            }
            if (p_canvas.button(p_label(p_items[i])))
            {
                clicked = static_cast<int>(i);
            }
        }
        return clicked;
    }

    // -----------------------------------------------------------------------------
    //! One button per activity skill, in a grid; Walk takes the body again
    //! at the end.
    void drawActivities(robotik::Canvas const& p_canvas)
    {
        p_canvas.text(m_running.empty() ? std::string("Activities")
                                        : "Activity: " + m_running);
        auto const activities = DuckDriver::activities();
        int const clicked =
            grid(p_canvas,
                 activities,
                 2U,
                 [](DuckDriver::Activity const& p_activity)
                 { return p_activity.name; });
        if (clicked >= 0)
        {
            m_request = std::string(activities[std::size_t(clicked)].name);
        }
        if (!m_running.empty() && p_canvas.button("Cancel the activity"))
        {
            m_cancel = true;
        }
    }

    // -----------------------------------------------------------------------------
    //! One button per sound of the duck, in rows of three.
    void drawSounds(robotik::Canvas const& p_canvas)
    {
        p_canvas.text("Quack");
        auto const sounds = DuckDriver::sounds();
        int const clicked = grid(p_canvas,
                                 sounds,
                                 3U,
                                 [](DuckDriver::Sound const& p_sound)
                                 { return p_sound.label; });
        if (clicked >= 0)
        {
            m_sound = sounds[std::size_t(clicked)];
        }
        if (m_said_left > 0.0)
        {
            p_canvas.textColored(0.95F, 0.80F, 0.20F, m_said);
        }
    }

    // -----------------------------------------------------------------------------
    //! Commanded and measured forward speed, the last ten seconds.
    static void drawSpeeds(robotik::Canvas const& p_canvas,
                           DuckDriver const& p_duck)
    {
        auto const commanded = p_duck.getCommandedSpeeds();
        auto const measured = p_duck.getMeasuredSpeeds();
        p_canvas.plotLines(
            format("commanded %.2f m/s",
                   commanded.empty() ? 0.0 : double(commanded.back())),
            commanded,
            -0.5F,
            0.5F);
        p_canvas.plotLines(
            format("measured %.2f m/s",
                   measured.empty() ? 0.0 : double(measured.back())),
            measured,
            -0.5F,
            0.5F);
    }

    // -----------------------------------------------------------------------------
    //! The panel: source, commands, activities, speeds, state of the duck.
    void draw(robotik::Canvas const& p_canvas)
    {
        DuckDriver* duck = logic<DuckDriver>();
        if (duck == nullptr)
        {
            return;
        }
        readKeys(p_canvas);
        p_canvas.text(duck->getSource());
        drawViewer(p_canvas, *duck);
        if (!duck->getError().empty())
        {
            p_canvas.textColored(0.90F, 0.25F, 0.25F, duck->getError());
        }
        p_canvas.separator();
        drawCommand(p_canvas, *duck);
        p_canvas.separator();
        drawActivities(p_canvas);
        p_canvas.separator();
        drawSounds(p_canvas);
        p_canvas.separator();
        drawHead(p_canvas, *duck);
        p_canvas.separator();
        drawSpeeds(p_canvas, *duck);
        p_canvas.text(format("Distance %.2f m", duck->getDistance().value()));
        double const height = duck->getHeight().value();
        if (height < FALLEN_HEIGHT_M)
        {
            p_canvas.textColored(0.90F, 0.25F, 0.25F, "The duck fell: Replay");
        }
        else
        {
            p_canvas.text(format("Trunk height %.3f m", height));
        }
    }

    //! Radians to degrees, for the sliders.
    static constexpr double DEG = 180.0 / std::numbers::pi;

    //! Last error written to the log: each new error is logged once.
    std::string m_logged;
    //! Last error of the start of the other simulator.
    std::string m_viewer_error;
    //! Keys read by the panel, applied by update.
    Keys m_keys;
    //! A walk key was held at the last update.
    bool m_walking = false;
    //! Activity asked by the panel, started by update.
    std::string m_request;
    //! The panel asked to cancel the running activity.
    bool m_cancel = false;
    //! Sound asked by the panel, played by update.
    DuckDriver::Sound m_sound{};
    //! Last sound played, shown SAID_S seconds.
    std::string m_said;
    double m_said_left = 0.0;
    //! Running activity, read by update for the panel.
    std::string m_running;
};

ROBOTIK_EXPORT_PLUGIN(MicroDuckPlugin)
