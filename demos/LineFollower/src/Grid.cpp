// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Grid.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>

using namespace robotik;

namespace
{
constexpr double PI = std::numbers::pi;
//! Rolling radius of every wheel (roller tips), m. Same as the URDF.
constexpr double RADIUS = 0.1;
//! Height of the arm base above the base frame, m.
constexpr double DECK = 0.12;
//! Side of the painted floor, m.
constexpr double WIDTH = 2 * GridGoal::EXTENT + 1;
//! Distance under which the base is on a line or a heading, m or rad.
constexpr double REACHED = 0.002;
//! Side of the square drawn around the goal, m.
constexpr double MARK = 0.8;

// Mecanum X pattern, half length plus half track = 0.22 + 0.25 m.
constexpr GridWheel MECANUM[] = { { "front_left", 1, -1, -0.47 },
                                  { "front_right", 1, 1, 0.47 },
                                  { "rear_left", 1, 1, -0.47 },
                                  { "rear_right", 1, -1, 0.47 } };
// Wheels at 0, 120 and 240 degrees, 0.30 m from the centre, rolling along
// the tangent. The positive joint axes point inwards.
constexpr double SIN60 = std::numbers::sqrt3 / 2;
constexpr GridWheel KIWI[] = { { "front", 0, 1, 0.30 },
                               { "rear_left", -SIN60, -0.5, 0.30 },
                               { "rear_right", SIN60, -0.5, 0.30 } };

// ****************************************************************************
//! Simulate the wheel servos and integrate their measured speeds without slip.
class GridDrive final: public RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    explicit GridDrive(std::span<GridWheel const> p_layout) : m_layout(p_layout)
    {
    }

    // -----------------------------------------------------------------------------
    void attach(RobotIo& p_io) override
    {
        for (size_t i = 0; i < m_layout.size(); ++i)
        {
            m_joints[i] =
                p_io.requireRevolute(std::string(m_layout[i].motor) + "_joint");
        }
    }

    // -----------------------------------------------------------------------------
    void reset(RobotIo& p_io) override
    {
        m_speed.fill(0);
        m_state = p_io.getTrueBase();
        m_state.twist = {};
        for (size_t i = 0; i < m_layout.size(); ++i)
        {
            p_io.measureJoint(m_joints[i],
                              Radians(p_io.getPosition(m_joints[i].id)),
                              AngularVelocity{});
        }
        p_io.measureBase(m_state);
    }

    // -----------------------------------------------------------------------------
    void write(RobotIo& p_io, Seconds p_dt) noexcept override
    {
        double const dt = p_dt.value();
        double const blend = 1 - std::exp(-dt / 0.05);
        double x = 0, y = 0, w = 0;
        for (size_t i = 0; i < m_layout.size(); ++i)
        {
            auto joint = m_joints[i];
            double target = p_io.getMode(joint.id) == JointMode::Velocity
                                ? p_io.getTarget(joint.id)
                                : 0;
            m_speed[i] += blend * (target - m_speed[i]);
            p_io.measureJoint(
                joint,
                Radians(p_io.getPosition(joint.id) + dt * m_speed[i]),
                AngularVelocity(m_speed[i]));
            x += m_layout[i].forward * m_speed[i];
            y += m_layout[i].lateral * m_speed[i];
            w += m_layout[i].turn * m_speed[i];
        }
        // Orthogonal columns. Divide each projection by its squared length.
        double const scale = RADIUS / m_layout.size();
        double const translation = scale * (m_layout.size() == 3 ? 2 : 1);
        w *= scale / (m_layout.front().turn * m_layout.front().turn);
        double const angle = yaw(m_state.pose.rotation).value();
        double const mid = angle + w * dt / 2;
        double const vx = translation * (x * std::cos(mid) - y * std::sin(mid));
        double const vy = translation * (x * std::sin(mid) + y * std::cos(mid));
        m_state.pose.position.x += dt * vx;
        m_state.pose.position.y += dt * vy;
        m_state.pose.rotation =
            Quaternion::fromAngleAxis(Radians(angle + w * dt), { 0, 0, 1 });
        m_state.twist.linear = { LinearVelocity(vx),
                                 LinearVelocity(vy),
                                 LinearVelocity{} };
        m_state.twist.angular.z = AngularVelocity(w);
    }

    // -----------------------------------------------------------------------------
    void read(RobotIo& p_io) noexcept override
    {
        p_io.measureBase(m_state);
    }

    // -----------------------------------------------------------------------------
    BaseState const& getState() const noexcept
    {
        return m_state;
    }

private:

    std::span<GridWheel const> m_layout;
    std::array<Revolute, 4> m_joints{};
    std::array<double, 4> m_speed{};
    BaseState m_state{};
};

// ****************************************************************************
//! The team writes all drives before it reads any robot. The arm stays at
//! home and receives the new deck pose in the same step, in either robot order.
class MountedArm final: public RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    explicit MountedArm(GridDrive const& p_drive) : m_drive(p_drive) {}

    // -----------------------------------------------------------------------------
    void attach(RobotIo&) override {}

    // -----------------------------------------------------------------------------
    void reset(RobotIo&) override {}

    // -----------------------------------------------------------------------------
    void write(RobotIo&, Seconds) noexcept override {}

    // -----------------------------------------------------------------------------
    void read(RobotIo& p_io) noexcept override
    {
        BaseState arm = m_drive.getState();
        arm.pose.position.z += DECK;
        p_io.measureBase(arm);
    }

private:

    GridDrive const& m_drive;
};

// -----------------------------------------------------------------------------
//! Paint the metre lines. The goal is drawn by marks (GridLogic::simulate),
//! so a new goal needs no new picture.
static Image makeGridImage()
{
    constexpr unsigned SIDE = 1000;

    Image image(SIDE, SIDE, PixelFormat::RGB8);
    for (unsigned row = 0; row < SIDE; ++row)
    {
        auto* pixel = image.getRow<std::uint8_t>(row);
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
//! Measure the centre of the dark stripe across the direction of motion.
//! At a crossing the whole scan is black. Use localization until it clears.
static std::optional<double> lineOffset(CameraFrame const& p_frame,
                                        Quaternion const& p_heading,
                                        bool p_along_x)
{
    if (!p_frame.valid)
    {
        return {};
    }
    auto const rotation = p_heading * p_frame.pose.rotation;
    double sum = 0;
    unsigned dark = 0, total = 0;
    for (unsigned v = 0; v < p_frame.intrinsics.height; ++v)
    {
        auto const* row = p_frame.rgb.getRow<Rgb8>(v);
        for (unsigned u = 0; u < p_frame.intrinsics.width; ++u)
        {
            auto p = floorOffset(p_frame, rotation, u, v);
            if (std::abs(p_along_x ? p.x : p.y) > 0.005)
            {
                continue;
            }
            ++total;
            if (row[u].red < 100)
            {
                ++dark;
                sum += p_along_x ? p.y : p.x;
            }
        }
    }
    if (!dark || dark * 2 > total)
    {
        return {};
    }
    return sum / dark;
}

// -----------------------------------------------------------------------------
//! Read signed grid indices and convert the heading to radians.
static Result<GridGoal> readGoal(ConfigNode const& p_node)
{
    ROBOTIK_TRY(p_node.checkKeys({ "column", "row", "heading_deg" }, "grid"));
    ROBOTIK_TRY_LET(x, p_node.number("column", 0));
    ROBOTIK_TRY_LET(y, p_node.number("row", 0));
    ROBOTIK_TRY_LET(h, p_node.number("heading_deg", 0));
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
    GridCamera(GridDrive const& p_drive,
               Image p_map,
               CameraIntrinsics const& p_k)
        : m_drive(p_drive),
          m_map(std::move(p_map)),
          m_buffer(p_k.width, p_k.height, PixelFormat::RGB8)
    {
    }

    // -----------------------------------------------------------------------------
    bool capture(Camera const&, CameraFrame& p_frame) noexcept override
    {
        auto const& k = p_frame.intrinsics;
        auto const& pose = m_drive.getState().pose;
        auto const rotation = pose.rotation * p_frame.pose.rotation;
        if (p_frame.rgb.isEmpty())
        {
            p_frame.rgb = std::move(m_buffer);
        }
        if (p_frame.rgb.getWidth() != k.width ||
            p_frame.rgb.getHeight() != k.height)
        {
            return false;
        }
        for (unsigned v = 0; v < k.height; ++v)
        {
            auto* row = p_frame.rgb.getRow<Rgb8>(v);
            for (unsigned u = 0; u < k.width; ++u)
            {
                auto p = pose.position + floorOffset(p_frame, rotation, u, v);
                double x = (0.5 + p.x / WIDTH) * m_map.getWidth();
                double y = (0.5 - p.y / WIDTH) * m_map.getHeight();
                row[u] = x >= 0 && x < m_map.getWidth() && y >= 0 &&
                                 y < m_map.getHeight()
                             ? m_map.getRow<Rgb8>(static_cast<unsigned>(
                                   y))[static_cast<unsigned>(x)]
                             : Rgb8{ 215, 215, 215 };
            }
        }
        return true;
    }

private:

    GridDrive const& m_drive;
    Image m_map;
    Image m_buffer;
};

// -----------------------------------------------------------------------------
GridLogic::GridLogic() = default;

// -----------------------------------------------------------------------------
GridLogic::~GridLogic() = default;

// -----------------------------------------------------------------------------
void GridLogic::aim(GridGoal p_goal)
{
    p_goal.column =
        std::clamp(p_goal.column, -GridGoal::EXTENT, GridGoal::EXTENT);
    p_goal.row = std::clamp(p_goal.row, -GridGoal::EXTENT, GridGoal::EXTENT);
    m_next = p_goal;
}

// -----------------------------------------------------------------------------
void GridLogic::setup(SimulatedMission& p_mission)
{
    m_goal = require(readGoal(p_mission.getParameters()));
    m_next.reset();
    auto& cell = p_mission.cell();
    m_base = &cell.requireRuntime("base");
    auto& robot = m_base->robot();
    m_layout = robot.findActuator<Motor>("front")
                   ? std::span<GridWheel const>(KIWI)
                   : std::span<GridWheel const>(MECANUM);
    for (size_t i = 0; i < m_layout.size(); ++i)
    {
        m_motors[i] = &robot.requireActuator<Motor>(m_layout[i].motor);
    }
    auto drive = std::make_unique<GridDrive>(m_layout);
    auto& chassis = *drive;
    m_base->connect(std::move(drive));
    m_arm = cell.findRuntime("arm");
    if (m_arm)
    {
        m_arm->connect(std::make_unique<MountedArm>(chassis));
    }
    auto image = makeGridImage();
    cell.paintGround(image, Length(WIDTH), Length(WIDTH));
    m_camera = m_base->getSensors().find<Camera>("floor_camera");
    if (!m_camera)
    {
        throw std::runtime_error("Grid requires floor_camera under the base");
    }
    m_source = std::make_unique<GridCamera>(
        chassis, std::move(image), m_camera->getIntrinsics());
    m_camera->setSource(m_source.get());
    m_marks = { cell.decorate(mark("grid_goal_south", MARK, 0.03)),
                cell.decorate(mark("grid_goal_north", MARK, 0.03)),
                cell.decorate(mark("grid_goal_west", 0.03, MARK)),
                cell.decorate(mark("grid_goal_east", 0.03, MARK)),
                cell.decorate(mark("grid_goal_heading", 0.12, 0.12)) };
    m_drawn.reset();
}

// -----------------------------------------------------------------------------
void GridLogic::reset(SimulatedMission&, Seed)
{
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
    m_offset.reset();
    m_fixes = 0;
}

// -----------------------------------------------------------------------------
void GridLogic::takeNextGoal(Pose const& p_pose)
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
void GridLogic::act(RobotContext& p_context, Seconds)
{
    if (&p_context.robot != &m_base->robot())
    {
        return;
    }
    auto const& pose = p_context.robot.getBase().pose;
    double const angle = yaw(pose.rotation).value();
    double const error = std::remainder(m_goal.heading.value() - angle, 2 * PI);
    double const dx = m_goal.column - pose.position.x;
    double const dy = m_goal.row - pose.position.y;
    if (m_phase == Phase::Turn && std::abs(error) < REACHED)
    {
        m_lane = std::round(pose.position.y);
        m_phase = Phase::AlongRow;
    }
    if (m_phase == Phase::AlongRow &&
        std::hypot(dx, pose.position.y - m_lane) < REACHED)
    {
        m_phase = Phase::AlongColumn;
        takeNextGoal(pose); // on the crossing (goal column, lane)
    }
    if (m_phase == Phase::AlongColumn && std::hypot(dx, dy) < REACHED)
    {
        m_phase = Phase::Done;
    }
    if (m_phase == Phase::Done || m_phase == Phase::Turn)
    {
        takeNextGoal(pose);
    }
    // The goal may have changed: read it again.
    double const gx = m_goal.column - pose.position.x;
    double const gy = m_goal.row - pose.position.y;
    double const heading =
        std::remainder(m_goal.heading.value() - angle, 2 * PI);
    bool const moving =
        m_phase == Phase::AlongRow || m_phase == Phase::AlongColumn;
    bool const along_x = m_phase == Phase::AlongRow;
    auto const& frame = m_camera->getFrame();
    if (moving && (frame.sequence != m_frame || along_x != m_along_x))
    {
        m_frame = frame.sequence;
        m_along_x = along_x;
        m_offset = lineOffset(frame, pose.rotation, along_x);
        if (m_offset)
        {
            ++m_fixes;
        }
    }
    // World velocity: along the line to the goal, across it back to the
    // line (the camera, or the estimated pose at a crossing).
    double const vx =
        std::clamp(3 * (along_x ? gx : m_offset.value_or(gx)), -0.55, 0.55);
    double const vy = std::clamp(
        3 * (along_x ? m_offset.value_or(m_lane - pose.position.y) : gy),
        -0.55,
        0.55);
    double const forward =
        moving ? vx * std::cos(angle) + vy * std::sin(angle) : 0;
    double const lateral =
        moving ? vy * std::cos(angle) - vx * std::sin(angle) : 0;
    double const turn = std::clamp(3 * heading, -1.2, 1.2);
    for (size_t i = 0; i < m_layout.size(); ++i)
    {
        GridWheel const& wheel = m_layout[i];
        double const rim = wheel.forward * forward + wheel.lateral * lateral +
                           wheel.turn * turn;
        m_motors[i]->spin(
            AngularVelocity(m_phase == Phase::Done ? 0 : rim / RADIUS));
    }
}

// -----------------------------------------------------------------------------
void GridLogic::simulate(RoboticCell&, Seconds)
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
void GridLogic::observe(SimulatedMission const&, Seconds)
{
    auto const& pose = m_base->getTrueBase().pose;
    auto const& p = pose.position;
    // Distance to the nearest line of the path: the lane, or the goal column.
    double const off_row = std::abs(p.y - m_lane);
    double const off_column = std::abs(p.x - m_goal.column);
    if (m_phase == Phase::AlongRow || m_phase == Phase::AlongColumn)
    {
        m_cross = std::max(m_cross, std::min(off_row, off_column));
    }
    if (m_arm)
    {
        auto const& arm = m_arm->getTrueBase().pose;
        m_mount_yaw =
            std::max(m_mount_yaw,
                     std::abs(std::remainder(yaw(arm.rotation).value() -
                                                 yaw(pose.rotation).value(),
                                             2 * PI)));
        m_mount =
            std::max(m_mount, norm(arm.position - p - Vector3(0, 0, DECK)));
    }
}

// -----------------------------------------------------------------------------
void GridLogic::measure(SimulatedMission const&, Metrics& p_metrics) const
{
    auto const& pose = m_base->getTrueBase().pose;
    p_metrics.set("grid.distance",
                  std::hypot(m_goal.column - pose.position.x,
                             m_goal.row - pose.position.y));
    p_metrics.set(
        "grid.heading_error",
        std::abs(std::remainder(
            m_goal.heading.value() - yaw(pose.rotation).value(), 2 * PI)));
    p_metrics.set("grid.cross_track_max", m_cross);
    p_metrics.set("grid.line_fixes", m_fixes);
    if (m_arm)
    {
        p_metrics.set("grid.mount_error_max", m_mount);
        p_metrics.set("grid.mount_yaw_max", m_mount_yaw);
    }
}

// -----------------------------------------------------------------------------
Status GridLogic::status(RobotContext const&) const
{
    return m_phase == Phase::Done && !m_next ? Status::SUCCESS
                                             : Status::RUNNING;
}

// -----------------------------------------------------------------------------
std::unique_ptr<robotik::ScenarioLogic> makeGrid()
{
    return std::make_unique<GridLogic>();
}
