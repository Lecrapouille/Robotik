// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PainterScenario.hpp"

#include "PainterScene.hpp"
#include "PainterSkills.hpp"

#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Robot/Trajectory.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <algorithm>
#include <cmath>

// -----------------------------------------------------------------------------
void PainterScenario::setup(robotik::Simulation& p_simulation)
{
    // The world file creates the easel and canvas. Add the painting actions.
    auto& robot = p_simulation.cell().robot();
    auto const& actuators = robot.actuators();
    std::vector<robotik::ResourceRequirement> arm;
    if (auto const* group = actuators.findFirst<robotik::JointGroup>())
    {
        arm.push_back({ actuators.resource(*group) });
    }
    auto describe = [&](std::string p_name)
    {
        return robotik::SkillSpec{ .name = std::move(p_name),
                                   .resources = arm,
                                   .priority = robotik::priority::TASK };
    };
    robotik::SkillScheduler& skills = p_simulation.mission().skills();
    skills.add<painter::DipSkill>(describe("dip"), m_stroke);
    // Read each saved stroke in coordinates relative to the easel.
    painter::MarkSkill::Strokes strokes;
    for (auto const& entry : p_simulation.mission().spec().trajectories)
    {
        std::vector<robotik::Pose> const stroke =
            robotik::toPoses(std::get<robotik::CartesianTrajectory>(
                p_simulation.requireTrajectory(entry.first)));
        strokes.emplace(entry.first, stroke);
        m_paths[entry.first] = stroke;
    }
    // Read the stroke accuracy and motor settings from scenario parameters.
    robotik::ConfigNode const& parameters = p_simulation.parameters();
    painter::MarkSkill::Settings settings;
    settings.step =
        robotik::require(parameters.quantity("stroke_step", settings.step));
    settings.tolerance = robotik::require(
        parameters.quantity("stroke_tolerance", settings.tolerance));
    skills.add<painter::MarkSkill>(
        describe("mark"), m_stroke, std::move(strokes), settings);
    // Apply optional tuning once, before the first stroke. Missing keys
    // preserve each joint's own gains.
    robotik::ConfigNode const& gains = parameters.at("arm_gains");
    if (gains.isMap())
    {
        auto& joints = robot.joints();
        for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
        {
            robotik::JointGains& gain = joints.gains(id);
            gain.kp = robotik::require(gains.number("kp", gain.kp));
            gain.kd = robotik::require(gains.number("kd", gain.kd));
            gain.speed_ratio =
                robotik::require(gains.number("speed_ratio", gain.speed_ratio));
        }
    }
    skills.add<painter::RinseSkill>(describe("rinse"), m_stroke);
    painter::registerNodes(p_simulation.mission().factory(), skills);
    registerPlanning(p_simulation.mission().planning());

    // A sheet on the canvas: the ink is data in the world, drawn by a view
    // if one watches.
    compages::world::Entity const canvas =
        p_simulation.cell().entity(painter::CANVAS);
    if (!canvas)
    {
        throw std::runtime_error("The painter world needs a 'canvas' entity");
    }
    p_simulation.cell().openCanvas(
        canvas, robotik::Length(0.40), robotik::Length(0.50));
}

// -----------------------------------------------------------------------------
void PainterScenario::reset(robotik::Simulation& /*p_simulation*/,
                            robotik::Seed /*p_seed*/)
{
    m_stroke.brush.clear();
    m_stroke.painted.clear();
    m_deviation = 0.0;
    m_inked = 0;
}

// -----------------------------------------------------------------------------
void PainterScenario::measure(robotik::Simulation const& /*p_simulation*/,
                              robotik::Metrics& p_metrics) const
{
    p_metrics.set("painter.stroke_deviation", m_deviation);
    p_metrics.set("painter.inked", static_cast<double>(m_inked));
}

// -----------------------------------------------------------------------------
// The robot cannot see the paint. The planner uses the results saved by
// the painting actions in Stroke::brush and Stroke::painted.
void PainterScenario::registerPlanning(robotik::PlanningDomain& p_domain)
{
    using robotik::Args;
    using robotik::CellContext;
    p_domain.observe("clean",
                     [this](CellContext const&, Args) noexcept
                     { return m_stroke.brush.empty(); });
    p_domain.observe("loaded",
                     [this](CellContext const&, Args p_args) noexcept
                     { return m_stroke.brush == p_args[0]; });
    p_domain.observe("painted",
                     [this](CellContext const&, Args p_args)
                     { return m_stroke.painted.contains(p_args[0]); });
    // The tree actions read the stroke colour from the step shared memory.
    p_domain.bind("dip", { "Dip", "Home" }, { { "color", "{0}" } });
    p_domain.bind("mark", { "Mark", "Home" }, { { "color", "{0}" } });
    p_domain.bind("rinse", { "Rinse", "Home" }, { { "color", "{0}" } });
}

// -----------------------------------------------------------------------------
void PainterScenario::simulate(robotik::SimulatedCell& p_cell,
                            robotik::Seconds /*p_dt*/)
{
    if (!m_stroke.painting)
    {
        return;
    }
    robotik::RobotRuntime const& robot = p_cell.runtime();
    if (robot.robot().tool().empty())
    {
        return;
    }
    // Box centre frame: the painted face is the +X side, half the thickness
    // out.
    robotik::Pose const board = p_cell.requirePose(painter::CANVAS);
    robotik::Vector3 const local =
        board.inverse() *
        robot.requireTrueWorldPose(robot.robot().tool()).position;
    constexpr double FACE = 0.01;
    if (local.x < FACE || local.x > FACE + 0.05 || std::abs(local.y) > 0.19 ||
        std::abs(local.z) > 0.24)
    {
        return;
    }
    // The ink lands here: how far from the straight line of the stroke (its
    // third and fourth waypoints), in the plane of the canvas?
    ++m_inked;
    if (auto const path = m_paths.find(m_stroke.color);
        path != m_paths.end() && path->second.size() >= 4U)
    {
        robotik::Vector3 const a = board.inverse() * path->second[2].position;
        robotik::Vector3 const b = board.inverse() * path->second[3].position;
        double const dy = b.y - a.y;
        double const dz = b.z - a.z;
        double const length2 = dy * dy + dz * dz;
        double const t =
            length2 > 0.0
                ? std::clamp(((local.y - a.y) * dy + (local.z - a.z) * dz) /
                                 length2,
                             0.0,
                             1.0)
                : 0.0;
        m_deviation = std::max(
            m_deviation,
            std::hypot(local.y - (a.y + t * dy), local.z - (a.z + t * dz)));
    }
    float red = 0.0F;
    float green = 0.0F;
    float blue = 0.0F;
    painter::colorRgb(m_stroke.color, red, green, blue);
    p_cell.ink(p_cell.entity(painter::CANVAS),
               robotik::Length(local.y),
               robotik::Length(local.z),
               { red, green, blue });
}
