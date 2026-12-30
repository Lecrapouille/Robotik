// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Grid.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Simulation/Backends/Kinematic/KinematicBase.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

using namespace robotik;

namespace
{
constexpr double PI = std::numbers::pi;
//! Height of the base frame above the floor (the wheel radius), m.
constexpr double RADIUS = 0.1;
//! Height of the arm base above the base frame, m.
constexpr double DECK = 0.12;
//! Side of the painted floor, m.
constexpr double WIDTH = 2 * GridGoal::EXTENT + 1;
//! Distance under which the base is on a line or a heading, m or rad.
constexpr double REACHED = 0.002;
//! Side of the square drawn around the goal, m.
constexpr double MARK = 0.8;
//! Half the width of a painted line, m.
constexpr double LINE = 0.025;
//! Largest error of the wheel radius drawn for each run (2 %).
constexpr double RADIUS_ERROR = 0.02;
//! Share of a line fix taken at each picture.
constexpr double FIX_GAIN = 0.5;
//! Periods the base must stay on its goal, slow, to arrive.
constexpr unsigned SETTLE = 10;
//! Speed under which the base is stopped, m/s.
constexpr double STOPPED = 0.01;

// -----------------------------------------------------------------------------
//! Paint the metre lines. The goal is drawn by marks (GridScenario::simulate),
//! so a new goal needs no new picture.
static Image makeGridImage()
{
    constexpr unsigned SIDE = 1000;

    Image image(SIDE, SIDE, PixelFormat::RGB8);
    for (unsigned row = 0; row < SIDE; ++row)
    {
        auto* pixel = image.row<std::uint8_t>(row);
        double y = WIDTH * (0.5 - (row + 0.5) / SIDE);
        for (unsigned col = 0; col < SIDE; ++col, pixel += 3)
        {
            double x = WIDTH * ((col + 0.5) / SIDE - 0.5);
            bool line = std::min(std::abs(x - std::round(x)),
                                 std::abs(y - std::round(y))) < 0.025;
            std::uint8_t grey = line ? 28 : 215;
            pixel[0] = grey;
            pixel[1] = grey;
            pixel[2] = grey;
        }
    }
    return image;
}

// -----------------------------------------------------------------------------
//! Offset on the floor of a pixel from the camera centre, in world axes.
static Vector3 floorOffset(CameraFrame const& p_frame,
                           Quaternion const& p_rotation,
                           unsigned p_u,
                           unsigned p_v)
{
    auto const& k = p_frame.intrinsics;
    Vector3 ray =
        p_rotation *
        Vector3((p_u + 0.5 - k.cx) / k.fx, (p_v + 0.5 - k.cy) / k.fy, 1);
    return ray * (-(RADIUS + p_frame.pose.position.z) / ray.z);
}

// -----------------------------------------------------------------------------
//! Dark pixels of one painted line: the error of each pixel across the line
//! (where the estimate puts it, minus the line) and its place along it.
struct LineFit
{
    double sum = 0;     //!< Sum of the errors across, m.
    double along = 0;   //!< Sum of the places along, m.
    double along2 = 0;  //!< Sum of the squared places along, m^2.
    double product = 0; //!< Sum of error times place, m^2.
    unsigned count = 0; //!< Dark pixels.

    // -----------------------------------------------------------------------------
    //! Adds a pixel.
    void add(double p_error, double p_along)
    {
        sum += p_error;
        along += p_along;
        along2 += p_along * p_along;
        product += p_error * p_along;
        ++count;
    }

    // -----------------------------------------------------------------------------
    //! @return The mean error across the line, m.
    [[nodiscard]] double offset() const
    {
        return sum / count;
    }

    // -----------------------------------------------------------------------------
    //! @return The slope of the line in the picture against the map, or
    //!   nothing when the dark pixels are too short to give a direction.
    [[nodiscard]] std::optional<double> slope() const
    {
        double const n = count;
        double const spread = along2 / n - (along / n) * (along / n);
        if (spread < 0.03 * 0.03)
        {
            return {};
        }
        return (product / n - (sum / n) * (along / n)) / spread;
    }
};

// -----------------------------------------------------------------------------
//! Correct an estimated pose of the base with the lines that its floor camera
//! sees. The lines of the map are at whole metres: the dark pixels, put on
//! the floor from the estimated pose, must fall on them. Their mean error
//! across a line gives the position across it, and their slope the heading.
//! A line cut by the edge of the picture, or the square where two lines
//! cross, gives nothing.
//! @return The corrected pose, or nothing when no line is fully seen.
static std::optional<Pose> lineFix(CameraFrame const& p_frame,
                                   Pose const& p_estimate)
{
    if (!p_frame.valid)
    {
        return {};
    }
    auto const rotation = p_estimate.rotation * p_frame.pose.rotation;
    auto const& camera = p_estimate.position;
    // A line whose middle is near the edge of the picture is cut.
    constexpr double VISIBLE = 0.04;
    bool const see_x =
        std::abs(camera.x - std::round(camera.x)) < VISIBLE; // a column
    bool const see_y = std::abs(camera.y - std::round(camera.y)) < VISIBLE;
    if (!see_x && !see_y)
    {
        return {};
    }
    LineFit column; // the line x = whole metre
    LineFit row;    // the line y = whole metre
    for (unsigned v = 0; v < p_frame.intrinsics.height; ++v)
    {
        auto const* pixels = p_frame.rgb.row<Rgb8>(v);
        for (unsigned u = 0; u < p_frame.intrinsics.width; ++u)
        {
            if (pixels[u].red >= 100)
            {
                continue;
            }
            auto const p = camera + floorOffset(p_frame, rotation, u, v);
            double const ex = p.x - std::round(p.x);
            double const ey = p.y - std::round(p.y);
            if (std::abs(ex) < LINE + 0.01 && std::abs(ey) < LINE + 0.01)
            {
                continue; // where two lines cross
            }
            if (std::abs(ex) < std::abs(ey))
            {
                column.add(ex, p.y - camera.y);
            }
            else
            {
                row.add(ey, p.x - camera.x);
            }
        }
    }
    constexpr unsigned ENOUGH = 20;
    bool const use_x = see_x && column.count >= ENOUGH;
    bool const use_y = see_y && row.count >= ENOUGH;
    if (!use_x && !use_y)
    {
        return {};
    }
    Pose fixed = p_estimate;
    double heading = yaw(p_estimate.rotation).value();
    double turn = 0;
    unsigned turns = 0;
    if (use_x)
    {
        fixed.position.x -= FIX_GAIN * column.offset();
        // A heading too large by e turns a column by -tan(e) in the map.
        if (auto const slope = column.slope())
        {
            turn += std::atan(*slope);
            ++turns;
        }
    }
    if (use_y)
    {
        fixed.position.y -= FIX_GAIN * row.offset();
        // A heading too large by e turns a row by tan(e) in the map.
        if (auto const slope = row.slope())
        {
            turn -= std::atan(*slope);
            ++turns;
        }
    }
    if (turns > 0)
    {
        heading += FIX_GAIN * turn / turns;
        fixed.rotation =
            Quaternion::fromAngleAxis(Radians(heading), { 0.0, 0.0, 1.0 });
    }
    return fixed;
}

// -----------------------------------------------------------------------------
//! Read signed grid indices and convert the heading to radians.
static Result<GridGoal> readGoal(ConfigNode const& p_node)
{
    double x = 0.0;
    double y = 0.0;
    double h = 0.0;
    ROBOTIK_TRY(p_node.read(
        "grid", { { "column", x }, { "row", y }, { "heading_deg", h } }));
    if (!std::isfinite(x) || !std::isfinite(y) ||
        std::abs(x) > GridGoal::EXTENT || std::abs(y) > GridGoal::EXTENT ||
        std::abs(x - std::round(x)) > 1e-9 ||
        std::abs(y - std::round(y)) > 1e-9)
    {
        return failure("grid column and row must be integers from -2 to 2");
    }
    if (!std::isfinite(h))
    {
        return failure("grid heading_deg must be finite");
    }
    return GridGoal{ static_cast<int>(x),
                     static_cast<int>(y),
                     Radians(std::remainder(h, 360) * PI / 180) };
}

// -----------------------------------------------------------------------------
//! Flat box drawn on the floor to show the goal.
static ecs::Shape mark(std::string p_name, double p_x, double p_y)
{
    ecs::Shape shape;
    shape.name = std::move(p_name);
    shape.size = { Length(p_x), Length(p_y), Length(0.004) };
    shape.color = { 0.96F, 0.47F, 0.1F };
    return shape;
}

} // namespace

// ****************************************************************************
//! Look down from under the chassis at the same image as the viewer.
class GridCamera final: public robotik::FrameSource
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_base Whose true pose the camera follows (simulation only).
    GridCamera(RobotRuntime const& p_base,
               Image p_map,
               CameraIntrinsics const& p_k)
        : m_base(p_base),
          m_map(std::move(p_map)),
          m_buffer(p_k.width, p_k.height, PixelFormat::RGB8)
    {
    }

    // -----------------------------------------------------------------------------
    bool capture(Camera const&, CameraFrame& p_frame) noexcept override
    {
        auto const& k = p_frame.intrinsics;
        auto const& pose = m_base.trueBase().pose;
        auto const rotation = pose.rotation * p_frame.pose.rotation;
        if (p_frame.rgb.isEmpty())
        {
            p_frame.rgb = std::move(m_buffer);
        }
        if (p_frame.rgb.width() != k.width ||
            p_frame.rgb.height() != k.height)
        {
            return false;
        }
        for (unsigned v = 0; v < k.height; ++v)
        {
            auto* row = p_frame.rgb.row<Rgb8>(v);
            for (unsigned u = 0; u < k.width; ++u)
            {
                auto p = pose.position + floorOffset(p_frame, rotation, u, v);
                double x = (0.5 + p.x / WIDTH) * m_map.width();
                double y = (0.5 - p.y / WIDTH) * m_map.height();
                row[u] = x >= 0 && x < m_map.width() && y >= 0 &&
                                 y < m_map.height()
                             ? m_map.row<Rgb8>(static_cast<unsigned>(
                                   y))[static_cast<unsigned>(x)]
                             : Rgb8{ 215, 215, 215 };
            }
        }
        return true;
    }

private:

    RobotRuntime const& m_base;
    Image m_map;
    Image m_buffer;
};

// -----------------------------------------------------------------------------
GridScenario::GridScenario() = default;

// -----------------------------------------------------------------------------
GridScenario::~GridScenario() = default;

// -----------------------------------------------------------------------------
void GridScenario::aim(GridGoal p_goal)
{
    p_goal.column =
        std::clamp(p_goal.column, -GridGoal::EXTENT, GridGoal::EXTENT);
    p_goal.row = std::clamp(p_goal.row, -GridGoal::EXTENT, GridGoal::EXTENT);
    m_next = p_goal;
}

// -----------------------------------------------------------------------------
void GridScenario::setup(Simulation& p_simulation)
{
    m_goal = require(readGoal(p_simulation.parameters()));
    m_next.reset();
    auto& cell = p_simulation.cell();
    m_base = &cell.requireRuntime("base");
    auto& robot = m_base->robot();
    // The robot file says which wheels: the logic is the same for all.
    m_drive = &robot.requireActuator<MobileBase>("drive");
    // The cell moves the base (physics.locomotion): with ideal or kinematic
    // wheels the logic only changes their true size at each run; MuJoCo
    // (dynamic) has its own errors, slip and contacts.
    m_backend = dynamic_cast<KinematicBase*>(m_base->backend());
    // The world fixes the arm on the deck (attach): the cell moves it.
    m_arm = cell.findRuntime("arm");
    auto image = makeGridImage();
    cell.paintGround(image, Length(WIDTH), Length(WIDTH));
    m_camera = m_base->sensors().find<Camera>("floor_camera");
    if (!m_camera)
    {
        throw std::runtime_error("Grid requires floor_camera under the base");
    }
    m_source = std::make_unique<GridCamera>(
        *m_base, std::move(image), m_camera->intrinsics());
    m_camera->setSource(m_source.get());
    m_marks = { cell.decorate(mark("grid_goal_south", MARK, 0.03)),
                cell.decorate(mark("grid_goal_north", MARK, 0.03)),
                cell.decorate(mark("grid_goal_west", 0.03, MARK)),
                cell.decorate(mark("grid_goal_east", 0.03, MARK)),
                cell.decorate(mark("grid_goal_heading", 0.12, 0.12)) };
    m_drawn.reset();
}

// -----------------------------------------------------------------------------
void GridScenario::reset(Simulation&, Seed p_seed)
{
    // The real wheels are not the size of the robot file: each radius
    // within 2 %. The robot commands and estimates with the robot file, so
    // its odometry drifts and only the lines of the floor bring it back.
    if (m_backend != nullptr)
    {
        Random calibration(p_seed.derive("odometry"));
        WheelLayout const& nominal = m_drive->layout();
        std::vector<WheelLayout::Wheel> wheels;
        for (std::size_t i = 0; i < nominal.countWheels(); ++i)
        {
            WheelLayout::Wheel wheel = nominal.wheel(i);
            wheel.radius /=
                1.0 + calibration.uniform(-RADIUS_ERROR, RADIUS_ERROR);
            wheels.push_back(wheel);
        }
        m_backend->setLayout(require(WheelLayout::create(wheels)));
    }
    // The robot knows where it starts (the cell has just placed it).
    m_odometry.reset(m_base->trueBase().pose);
    m_base->estimateBase(m_odometry.state());
    m_settled = 0;
    m_estimate_error = 0;
    if (m_next)
    {
        m_goal = *m_next;
        m_next.reset();
    }
    m_phase = Phase::Turn;
    m_lane = 0;
    m_cross = 0;
    m_mount = 0;
    m_mount_yaw = 0;
    m_frame = 0;
    m_fixes = 0;
}

// -----------------------------------------------------------------------------
void GridScenario::takeNextGoal(Pose const& p_pose)
{
    if (!m_next)
    {
        return;
    }
    m_goal = *m_next;
    m_next.reset();
    m_lane = std::round(p_pose.position.y);
    m_phase = Phase::Turn;
}

// -----------------------------------------------------------------------------
//! Integrate every tick but correct at most once per camera frame.
void GridScenario::localize(Seconds p_dt)
{
    // Localization: the wheels, then the lines that the camera sees.
    m_odometry.update(m_drive->velocity(), p_dt);
    auto const& frame = m_camera->frame();
    if (frame.sequence != m_frame)
    {
        m_frame = frame.sequence;
        if (auto const fixed = lineFix(frame, m_odometry.pose()))
        {
            m_odometry.correct(*fixed);
            ++m_fixes;
        }
    }
    // What the controller reads below (scenario localization: plugin).
    m_base->estimateBase(m_odometry.state());
}

// -----------------------------------------------------------------------------
//! Allow consecutive transitions when already on a crossing.
void GridScenario::updatePhase(Pose const& p_pose, double p_angle)
{
    double const error = std::remainder(m_goal.heading.value() - p_angle, 2 * PI);
    double const dx = m_goal.column - p_pose.position.x;
    double const dy = m_goal.row - p_pose.position.y;
    if (m_phase == Phase::Turn && std::abs(error) < REACHED)
    {
        m_lane = std::round(p_pose.position.y);
        m_phase = Phase::AlongRow;
    }
    if (m_phase == Phase::AlongRow &&
        std::hypot(dx, p_pose.position.y - m_lane) < REACHED)
    {
        m_phase = Phase::AlongColumn;
        takeNextGoal(p_pose); // on the crossing (goal column, lane)
    }
    if (m_phase == Phase::AlongColumn)
    {
        // Arrived: on the goal and slow, for several periods.
        PlanarVelocity const& v = m_odometry.velocity();
        bool const still =
            std::hypot(dx, dy) < REACHED &&
            std::hypot(v.forward.value(), v.lateral.value()) < STOPPED;
        m_settled = still ? m_settled + 1 : 0;
        if (m_settled >= SETTLE)
        {
            m_phase = Phase::Done;
        }
    }
    if (m_phase == Phase::Done || m_phase == Phase::Turn)
    {
        takeNextGoal(p_pose);
    }
}

// -----------------------------------------------------------------------------
//! Follow the active lane in world coordinates before rotating the command.
void GridScenario::driveToGoal(Pose const& p_pose, Radians p_yaw)
{
    // The goal may have changed: read it again.
    double const gx = m_goal.column - p_pose.position.x;
    double const gy = m_goal.row - p_pose.position.y;
    double const heading =
        std::remainder(m_goal.heading.value() - p_yaw.value(), 2 * PI);
    // World velocity from the estimated pose. Turning: stay on the crossing
    // (wheels of unequal sizes push the base aside as it turns). Along a
    // line: to the goal along it, back to it across.
    double tx = gx;
    double ty = gy;
    if (m_phase == Phase::Turn)
    {
        tx = std::round(p_pose.position.x) - p_pose.position.x;
        ty = std::round(p_pose.position.y) - p_pose.position.y;
    }
    else if (m_phase == Phase::AlongRow)
    {
        ty = m_lane - p_pose.position.y;
    }
    double const vx = std::clamp(3 * tx, -0.55, 0.55);
    double const vy = std::clamp(3 * ty, -0.55, 0.55);
    double const turn = std::clamp(3 * heading, -1.2, 1.2);
    m_drive->drive(robotik::toBaseVelocity(p_yaw,
                                           robotik::LinearVelocity(vx),
                                           robotik::LinearVelocity(vy),
                                           robotik::AngularVelocity(turn)));
}

// -----------------------------------------------------------------------------
void GridScenario::act(RobotContext& p_context, Seconds p_dt)
{
    if (&p_context.robot != &m_base->robot())
    {
        return;
    }
    localize(p_dt);
    auto const& pose = p_context.robot.base().pose;
    auto const heading = yaw(pose.rotation);

    // A crossing can change the goal within this tick.
    updatePhase(pose, heading.value());
    if (m_phase == Phase::Done)
    {
        m_drive->stop();
        return;
    }
    driveToGoal(pose, heading);
}

// -----------------------------------------------------------------------------
void GridScenario::simulate(SimulatedCell&, Seconds)
{
    if (m_drawn && m_drawn->column == m_goal.column &&
        m_drawn->row == m_goal.row &&
        std::abs(m_drawn->heading.value() - m_goal.heading.value()) < 1e-9)
    {
        return;
    }
    m_drawn = m_goal;
    auto const x = static_cast<float>(m_goal.column);
    auto const y = static_cast<float>(m_goal.row);
    constexpr auto HALF = static_cast<float>(MARK / 2);
    constexpr float Z = 0.002F;
    m_marks[0].position(x, y - HALF, Z);
    m_marks[1].position(x, y + HALF, Z);
    m_marks[2].position(x - HALF, y, Z);
    m_marks[3].position(x + HALF, y, Z);
    double const h = m_goal.heading.value();
    m_marks[4].position(x + 0.3F * static_cast<float>(std::cos(h)),
                        y + 0.3F * static_cast<float>(std::sin(h)),
                        Z);
}

// -----------------------------------------------------------------------------
void GridScenario::observe(Simulation const&, Seconds)
{
    auto const& pose = m_base->trueBase().pose;
    auto const& p = pose.position;
    // Distance to the line the base follows now: its row, then the column
    // of the goal.
    if (m_phase == Phase::AlongRow)
    {
        m_cross = std::max(m_cross, std::abs(p.y - m_lane));
    }
    else if (m_phase == Phase::AlongColumn)
    {
        m_cross = std::max(m_cross, std::abs(p.x - m_goal.column));
    }
    // The localization of the logic, under both levels of localization.
    auto const& estimate = m_odometry.pose().position;
    m_estimate_error = std::max(m_estimate_error,
                                std::hypot(estimate.x - p.x, estimate.y - p.y));
    if (m_arm)
    {
        auto const& arm = m_arm->trueBase().pose;
        m_mount_yaw =
            std::max(m_mount_yaw,
                     std::abs(std::remainder(yaw(arm.rotation).value() -
                                                 yaw(pose.rotation).value(),
                                             2 * PI)));
        // The deck turns with the base: a base that tilts (dynamic) tilts
        // the arm too.
        Vector3 const deck =
            pose.position + pose.rotation * Vector3(0, 0, DECK);
        m_mount = std::max(m_mount, norm(arm.position - deck));
    }
}

// -----------------------------------------------------------------------------
void GridScenario::measure(Simulation const&, Metrics& p_metrics) const
{
    auto const& pose = m_base->trueBase().pose;
    p_metrics.set("grid.distance",
                  std::hypot(m_goal.column - pose.position.x,
                             m_goal.row - pose.position.y));
    p_metrics.set(
        "grid.heading_error",
        std::abs(std::remainder(
            m_goal.heading.value() - yaw(pose.rotation).value(), 2 * PI)));
    p_metrics.set("grid.cross_track_max", m_cross);
    p_metrics.set("grid.line_fixes", m_fixes);
    p_metrics.set("grid.estimate_error_max", m_estimate_error);
    if (m_arm)
    {
        p_metrics.set("grid.mount_error_max", m_mount);
        p_metrics.set("grid.mount_yaw_max", m_mount_yaw);
    }
}

// -----------------------------------------------------------------------------
Status GridScenario::status(RobotContext const&) const
{
    return m_phase == Phase::Done && !m_next ? Status::SUCCESS
                                             : Status::RUNNING;
}

// -----------------------------------------------------------------------------
std::unique_ptr<robotik::ScenarioLogic> makeGrid()
{
    return std::make_unique<GridScenario>();
}
