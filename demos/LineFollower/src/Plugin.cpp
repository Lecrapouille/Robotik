// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Grid.hpp"
#include "LineFollowerScenario.hpp"
#include "Reach.hpp"

#include "RobotIK/Simulation/Package/Plugin/PluginAPI.hpp"

#include <cmath>
#include <iterator>
#include <numbers>
#include <sstream>
#include <string>

//! Loads the line-follower and grid scenario logics, and their panels.
class LineFollowerPlugin final: public robotik::ScenarioPlugin
{
public:

    // -----------------------------------------------------------------------------
    static robotik::PluginInfo describe()
    {
        return { .id = "robotik.line_follower" };
    }

    // -----------------------------------------------------------------------------
    LineFollowerPlugin()
        : ScenarioPlugin(
              { { "line_follower", robotik::logic<LineFollowerScenario>(1.0) },
                { "grid_mecanum", makeGrid },
                { "grid_kiwi", makeGrid },
                { "grid_mecanum_arm", makeGrid },
                { "grid_reach", robotik::logic<ReachScenario>() } })
    {
    }

    // -----------------------------------------------------------------------------
    void setup(robotik::Host& p_host, std::string_view p_scenario) override
    {
        ScenarioPlugin::setup(p_host, p_scenario);
        if (p_scenario == "grid_reach")
        {
            return;
        }
        if (p_scenario != "line_follower")
        {
            p_host.addPanel("grid",
                            "Grid goal",
                            [this](robotik::Canvas const& p_canvas)
                            { drawGrid(p_canvas); });
            return;
        }
        p_host.addPanel("line",
                        "Line follower",
                        [this](robotik::Canvas const& p_canvas)
                        { draw(p_canvas); });
    }

private:

    // -----------------------------------------------------------------------------
    //! A button per crossing, +Y up: a click sends the base there. Radio
    //! buttons choose the heading. The base takes the goal at its next
    //! crossing; after the end of a run, reset to drive again.
    void drawGrid(robotik::Canvas const& p_canvas) const
    {
        GridScenario* grid = logic<GridScenario>();
        if (grid == nullptr)
        {
            p_canvas.text("Grid goal");
            return;
        }
        GridGoal const shown = grid->getNextGoal().value_or(grid->getGoal());
        int const degrees = static_cast<int>(
            std::lround(shown.heading.value() * 180 / std::numbers::pi));
        p_canvas.text("Click a crossing to send the base there.");
        for (int row = GridGoal::EXTENT; row >= -GridGoal::EXTENT; --row)
        {
            for (int column = -GridGoal::EXTENT; column <= GridGoal::EXTENT;
                 ++column)
            {
                if (column != -GridGoal::EXTENT)
                {
                    p_canvas.sameLine();
                }
                bool const goal = column == grid->getGoal().column &&
                                  row == grid->getGoal().row;
                bool const next = grid->getNextGoal() &&
                                  column == grid->getNextGoal()->column &&
                                  row == grid->getNextGoal()->row;
                std::string label = goal ? "[ * ]" : next ? "[ > ]" : "[   ]";
                label +=
                    "##" + std::to_string(column) + "_" + std::to_string(row);
                if (p_canvas.button(label))
                {
                    grid->aim({ column, row, shown.heading });
                }
            }
            p_canvas.sameLine();
            p_canvas.text("row " + std::to_string(row));
        }
        p_canvas.text("Heading");
        static constexpr int HEADINGS[] = {
            0, 45, 90, 135, 180, -135, -90, -45
        };
        for (size_t i = 0; i < std::size(HEADINGS); ++i)
        {
            if (i % 4 != 0)
            {
                p_canvas.sameLine();
            }
            int const heading = HEADINGS[i];
            if (p_canvas.radio(std::to_string(heading) + " deg",
                               heading == degrees))
            {
                GridGoal goal = shown;
                goal.heading =
                    robotik::Radians(heading * std::numbers::pi / 180);
                grid->aim(goal);
            }
        }
        std::ostringstream state;
        state << "Goal (" << grid->getGoal().column << ", "
              << grid->getGoal().row << ")";
        if (grid->getNextGoal())
        {
            state << "  next (" << grid->getNextGoal()->column << ", "
                  << grid->getNextGoal()->row << ") at the next crossing";
        }
        static constexpr char const* PHASES[] = {
            "turning", "along its row", "along the column", "arrived"
        };
        state << "  - " << PHASES[static_cast<int>(grid->getPhase())];
        p_canvas.text(state.str());
    }

    // -----------------------------------------------------------------------------
    //! Fixes, laps and the estimate against the truth.
    void draw(robotik::Canvas const& p_canvas) const
    {
        LineFollowerScenario const* line = logic<LineFollowerScenario>();
        if (line == nullptr)
        {
            p_canvas.text("Line follower");
            return;
        }
        std::ostringstream fixes;
        fixes << "Fixes " << line->navigation().fixes << "  rejected "
              << line->navigation().rejected << "  error mean "
              << (1000.0 * line->fixErrorMean()) << " mm";
        p_canvas.text(fixes.str());
        double const perimeter = line->track().getPerimeter().value();
        std::ostringstream laps;
        laps << "Laps "
             << (perimeter > 0.0 ? line->followProgress() / perimeter : 0.0)
             << "  cross-track max " << (1000.0 * line->crossTrackMax())
             << " mm";
        p_canvas.text(laps.str());
        if (std::optional<Pose2> const found = line->truth())
        {
            Pose2 const& truth = *found;
            std::ostringstream pose;
            pose << "Truth " << truth.x.value() << " " << truth.y.value()
                 << "   estimate " << line->navigation().estimate().x.value()
                 << " " << line->navigation().estimate().y.value();
            p_canvas.text(pose.str());
        }
    }
};

ROBOTIK_EXPORT_PLUGIN(LineFollowerPlugin)
