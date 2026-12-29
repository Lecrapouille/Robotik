// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Motion/MotionPlanning.hpp"

#include "TimeLaw.hpp"

#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/Kinematics.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

namespace robotik
{

//! A speed or a value below it counts as zero.
static constexpr double AT_REST = 1e-6;
//! A joint that moves less than it along the line is not part of the move.
static constexpr double STILL = 1e-9;
//! Most times the line is slowed down before it is refused.
static constexpr int MAX_SLOWDOWNS = 30;
//! Allowed excess over a joint limit before the line is slowed down.
static constexpr double LIMIT_MARGIN = 1.0;
//! Extra slowdown at each try, so that the next try passes.
static constexpr double SLOWDOWN = 1.02;
//! A goal this close outside a position limit is a rounding error.
static constexpr double ROUNDING = 1e-6;
//! A tool slower than it (m/s) counts as still when the joints move.
static constexpr double TOOL_STILL = 1e-4;
//! Smallest radius of the turn of a blend (m).
static constexpr double MIN_TURN_RADIUS = 0.002;
//! Allowed excess of the speed of the link at the start of a blend.
static constexpr double TOOL_MARGIN = 1.05;
//! Time step of the finite differences of the tool motion (s).
static constexpr double PROBE = 1e-3;

// ----------------------------------------------------------------------------
//! Angle of the turn from @p_a to @p_b, the shorter way (0 to pi).
// ----------------------------------------------------------------------------
static double turnAngle(Quaternion const& p_a, Quaternion const& p_b)
{
    double const dot =
        std::abs(p_a.w * p_b.w + p_a.x * p_b.x + p_a.y * p_b.y + p_a.z * p_b.z);
    return 2.0 * std::acos(std::min(dot, 1.0));
}

// ----------------------------------------------------------------------------
//! Rotation at @p_s of the turn from @p_a to @p_b, the shorter way (slerp).
// ----------------------------------------------------------------------------
static Quaternion slerp(Quaternion const& p_a, Quaternion p_b, double p_s)
{
    double dot = p_a.w * p_b.w + p_a.x * p_b.x + p_a.y * p_b.y + p_a.z * p_b.z;
    if (dot < 0.0)
    {
        p_b = Quaternion(-p_b.w, -p_b.x, -p_b.y, -p_b.z);
        dot = -dot;
    }
    double wa = 1.0 - p_s;
    double wb = p_s;
    if (dot < 0.9995)
    {
        double const theta = std::acos(dot);
        double const sine = std::sin(theta);
        wa = std::sin((1.0 - p_s) * theta) / sine;
        wb = std::sin(p_s * theta) / sine;
    }
    return Quaternion(wa * p_a.w + wb * p_b.w,
                      wa * p_a.x + wb * p_b.x,
                      wa * p_a.y + wb * p_b.y,
                      wa * p_a.z + wb * p_b.z)
        .normalized();
}

// ----------------------------------------------------------------------------
//! The full configuration of the model for joint values by @ref JointId:
//! the joints are written over the current configuration (a free base
//! keeps its value).
// ----------------------------------------------------------------------------
static std::vector<double> toModel(Robot const& p_robot,
                                   std::span<double const> p_joints)
{
    std::span<double const> const now =
        p_robot.getKinematics().getConfiguration();
    std::vector<double> q(now.begin(), now.end());
    std::vector<int> const& indices = p_robot.getModel().q_indices;
    for (std::size_t id = 0; id < p_joints.size() && id < indices.size(); ++id)
    {
        if (indices[id] >= 0)
        {
            q[static_cast<std::size_t>(indices[id])] = p_joints[id];
        }
    }
    return q;
}

// ----------------------------------------------------------------------------
//! Joint values by @ref JointId from a configuration of the model.
// ----------------------------------------------------------------------------
static void fromModel(Robot const& p_robot,
                      std::span<double const> p_q,
                      std::vector<double>& p_joints)
{
    std::vector<int> const& indices = p_robot.getModel().q_indices;
    for (std::size_t id = 0; id < p_joints.size() && id < indices.size(); ++id)
    {
        if (indices[id] >= 0)
        {
            p_joints[id] = p_q[static_cast<std::size_t>(indices[id])];
        }
    }
}

// ----------------------------------------------------------------------------
//! Lowest and highest position of joint @p_id; infinite for a wheel.
// ----------------------------------------------------------------------------
static std::pair<double, double> rangeOf(JointSet const& p_joints, JointId p_id)
{
    if (p_joints.isPrismatic(p_id))
    {
        auto const l = p_joints.getLimits(p_joints.requirePrismatic(p_id));
        return { l.lower.value(), l.upper.value() };
    }
    if (p_joints.getType(p_id) == JointType::Continuous)
    {
        double const inf = std::numeric_limits<double>::infinity();
        return { -inf, inf };
    }
    auto const l = p_joints.getLimits(p_joints.requireRevolute(p_id));
    return { l.lower.value(), l.upper.value() };
}

// ****************************************************************************
//! The line sampled in space: the joint values at each point, by
//! @ref JointId, the first point being the start.
// ****************************************************************************
struct SampledLine
{
    std::vector<std::vector<double>> points{}; //!< Joint values per point.
    //! First derivative of each joint along the line (d q / d s), per point.
    std::vector<std::vector<double>> slopes{};
    //! Second derivative of each joint along the line (d² q / d s²), per
    //! point: the bend of the joint path, which asks for an acceleration
    //! even at a constant speed of the tool.
    std::vector<std::vector<double>> bends{};
};

// ----------------------------------------------------------------------------
//! Fills the derivatives of the joints along the line, by finite
//! differences between the points (central inside, one-sided at the ends).
// ----------------------------------------------------------------------------
static void deriveLine(SampledLine& p_line)
{
    std::size_t const count = p_line.points.size();
    std::size_t const segments = count - 1U;
    std::size_t const joints = p_line.points.front().size();
    double const ds = 1.0 / static_cast<double>(segments);
    p_line.slopes.assign(count, std::vector<double>(joints, 0.0));
    p_line.bends.assign(count, std::vector<double>(joints, 0.0));
    auto const& q = p_line.points;
    for (std::size_t k = 0; k < count; ++k)
    {
        for (std::size_t j = 0; j < joints; ++j)
        {
            if (segments == 1U)
            {
                p_line.slopes[k][j] = q[1][j] - q[0][j];
                continue;
            }
            if (k == 0U)
            {
                p_line.slopes[k][j] = (q[1][j] - q[0][j]) / ds;
            }
            else if (k == segments)
            {
                p_line.slopes[k][j] = (q[k][j] - q[k - 1U][j]) / ds;
            }
            else
            {
                p_line.slopes[k][j] =
                    (q[k + 1U][j] - q[k - 1U][j]) / (2.0 * ds);
                p_line.bends[k][j] =
                    (q[k + 1U][j] - 2.0 * q[k][j] + q[k - 1U][j]) / (ds * ds);
            }
        }
    }
    if (segments > 2U)
    {
        // The first point is the commanded posture, not an answer of the
        // inverse kinematics: its offset to the line, within the tolerance
        // of the solver, is no bend. The first two points take the bend of
        // the third one; the last point the bend of its neighbour.
        p_line.bends[0] = p_line.bends[2];
        p_line.bends[1] = p_line.bends[2];
        p_line.bends.back() = p_line.bends[segments - 1U];
        // Same for the slopes: from the second point on, back with the bend.
        for (std::size_t j = 0; j < joints; ++j)
        {
            p_line.slopes[1][j] =
                (q[2][j] - q[1][j]) / ds - 0.5 * p_line.bends[1][j] * ds;
            p_line.slopes[0][j] = p_line.slopes[1][j] - p_line.bends[1][j] * ds;
        }
    }
    else if (segments == 2U)
    {
        p_line.bends.front() = p_line.bends[1];
        p_line.bends.back() = p_line.bends[1];
    }
}

// ----------------------------------------------------------------------------
//! Solves the inverse kinematics at each point of the line and checks the
//! postures. @return The sampled line or why it cannot be done.
// ----------------------------------------------------------------------------
static Result<SampledLine> sampleLine(Robot const& p_robot,
                                      std::vector<double> const& p_start,
                                      std::string const& p_frame,
                                      std::function<Pose(double)> const& p_path,
                                      std::size_t p_count,
                                      double p_min_manipulability)
{
    Kinematics const& kinematics = p_robot.getKinematics();
    JointSet const& joints = p_robot.getJoints();
    SampledLine line;
    line.points.reserve(p_count + 1U);
    line.points.push_back(p_start);
    std::vector<double> q = toModel(p_robot, p_start);
    for (std::size_t k = 1; k <= p_count; ++k)
    {
        double const s = static_cast<double>(k) / static_cast<double>(p_count);
        Pose const target = p_path(s);
        std::optional<std::vector<double>> solution =
            kinematics.solveIK(p_frame, target, q);
        if (!solution)
        {
            return failure("no_ik_solution: " + p_frame +
                           " cannot reach the point at " +
                           std::to_string(int(s * 100.0)) + " % of the line");
        }
        std::vector<double> values = line.points.back();
        fromModel(p_robot, *solution, values);
        std::vector<double> const& before = line.points.back();
        for (JointId id = 0; id < values.size(); ++id)
        {
            auto const [lower, upper] = rangeOf(joints, id);
            if (values[id] >= lower - ROUNDING &&
                values[id] <= upper + ROUNDING)
            {
                values[id] = std::clamp(values[id], lower, upper);
            }
            if (values[id] < lower || values[id] > upper)
            {
                return failure("joint_limit: joint " + joints.getName(id) +
                               " leaves its limits at " +
                               std::to_string(int(s * 100.0)) +
                               " % of the line");
            }
            if (std::abs(values[id] - before[id]) > LINE_JOINT_JUMP)
            {
                return failure(
                    "configuration_change: joint " + joints.getName(id) +
                    " jumps by " + std::to_string(values[id] - before[id]) +
                    " at " + std::to_string(int(s * 100.0)) + " % of the line");
            }
        }
        if (kinematics.requireManipulability(p_frame, *solution) <
            p_min_manipulability)
        {
            return failure("singular: the posture at " +
                           std::to_string(int(s * 100.0)) +
                           " % of the line is too close to a singular one");
        }
        q = std::move(*solution);
        line.points.push_back(std::move(values));
    }
    return line;
}

// ----------------------------------------------------------------------------
//! Joint values and their first and second derivatives along the line at
//! @p_s (0 to 1): the points are joined by segments, the derivatives are
//! interpolated between the points.
// ----------------------------------------------------------------------------
static void interpolate(SampledLine const& p_line,
                        std::span<JointId const> p_ids,
                        double p_s,
                        std::vector<double>& p_q,
                        std::vector<double>& p_dq,
                        std::vector<double>& p_ddq)
{
    std::size_t const segments = p_line.points.size() - 1U;
    double const at = std::clamp(p_s, 0.0, 1.0) * static_cast<double>(segments);
    std::size_t const k = std::min(static_cast<std::size_t>(at), segments - 1U);
    double const u = at - static_cast<double>(k);
    for (std::size_t i = 0; i < p_ids.size(); ++i)
    {
        JointId const id = p_ids[i];
        auto const mix = [&](std::vector<std::vector<double>> const& p_values)
        {
            return p_values[k][id] +
                   (p_values[k + 1U][id] - p_values[k][id]) * u;
        };
        p_q[i] = mix(p_line.points);
        p_dq[i] = mix(p_line.slopes);
        p_ddq[i] = mix(p_line.bends);
    }
}

// ----------------------------------------------------------------------------
//! Fills the table of the move from the time law of @p_law on the line:
//! speed = q' ṡ, acceleration = q' s̈ + q'' ṡ² (chain rule).
// ----------------------------------------------------------------------------
static void tabulateLine(detail::TimeLaw const& p_law,
                         SampledLine const& p_line,
                         std::span<JointId const> p_ids,
                         Motion& p_motion)
{
    std::size_t const n = p_ids.size();
    double const duration = p_motion.duration.value();
    double const step = p_motion.step.value();
    auto const rows =
        static_cast<std::size_t>(std::ceil(duration / step - 1e-9)) + 1U;
    p_motion.positions.assign(rows * n, 0.0);
    p_motion.velocities.assign(rows * n, 0.0);
    p_motion.accelerations.assign(rows * n, 0.0);
    MotionState s;
    s.position.resize(1);
    s.velocity.resize(1);
    s.acceleration.resize(1);
    std::vector<double> q(n);
    std::vector<double> dq(n);
    std::vector<double> ddq(n);
    for (std::size_t k = 0; k < rows; ++k)
    {
        bool const last = k + 1U == rows;
        double const t = last ? duration : static_cast<double>(k) * step;
        p_law.at(Seconds(t), s);
        interpolate(p_line, p_ids, s.position[0], q, dq, ddq);
        double const sd = s.velocity[0];
        double const sdd = s.acceleration[0];
        for (std::size_t i = 0; i < n; ++i)
        {
            p_motion.positions[k * n + i] = q[i];
            // The last row is the goal at rest, exactly.
            p_motion.velocities[k * n + i] = last ? 0.0 : dq[i] * sd;
            p_motion.accelerations[k * n + i] =
                last ? 0.0 : dq[i] * sdd + ddq[i] * sd * sd;
        }
    }
}

// ----------------------------------------------------------------------------
//! The largest ratio of a joint speed and of a joint acceleration of the
//! move to its limit (1 or less: within the limits). @p_moving: the first
//! row of a blend is the state the move before left, plus the start of the
//! turn; no time law can change it, so its acceleration is not checked.
// ----------------------------------------------------------------------------
static std::pair<double, double> excess(Motion const& p_motion,
                                        std::span<JointId const> p_ids,
                                        std::span<double const> p_velocity,
                                        std::span<double const> p_acceleration,
                                        bool p_moving)
{
    std::size_t const n = p_ids.size();
    std::size_t const rows = countSamples(p_motion);
    double speed = 0.0;
    double acceleration = 0.0;
    for (std::size_t k = 0; k < rows; ++k)
    {
        for (std::size_t i = 0; i < n; ++i)
        {
            speed = std::max(speed,
                             std::abs(p_motion.velocities[k * n + i]) /
                                 p_velocity[p_ids[i]]);
            if (k == 0U && p_moving)
            {
                continue;
            }
            acceleration =
                std::max(acceleration,
                         std::abs(p_motion.accelerations[k * n + i]) /
                             p_acceleration[p_ids[i]]);
        }
    }
    return { speed, acceleration };
}

// ****************************************************************************
//! Where the link is, how fast it goes and how it accelerates, from the
//! state of the joints.
// ****************************************************************************
struct ToolState
{
    Vector3 position{};     //!< Position (m).
    Vector3 velocity{};     //!< Speed (m/s).
    Vector3 acceleration{}; //!< Acceleration (m/s²).
};

// ----------------------------------------------------------------------------
//! The motion of @p_frame for the joint state @p_from: finite differences
//! of the forward kinematics along the joint motion.
// ----------------------------------------------------------------------------
static ToolState toolState(Robot const& p_robot,
                           std::string const& p_frame,
                           MotionState const& p_from)
{
    Kinematics const& kinematics = p_robot.getKinematics();
    auto const at = [&](double p_t)
    {
        std::vector<double> q = p_from.position;
        for (std::size_t i = 0; i < q.size(); ++i)
        {
            double const acceleration =
                i < p_from.acceleration.size() ? p_from.acceleration[i] : 0.0;
            q[i] += p_from.velocity[i] * p_t + 0.5 * acceleration * p_t * p_t;
        }
        return kinematics.requireFramePose(p_frame, toModel(p_robot, q))
            .position;
    };
    Vector3 const now = at(0.0);
    Vector3 const after = at(PROBE);
    Vector3 const before = at(-PROBE);
    return { now,
             (after - before) / (2.0 * PROBE),
             (after - now * 2.0 + before) / (PROBE * PROBE) };
}

// ****************************************************************************
//! The path of a blend: an arc of a circle tangent to the motion of the
//! tool, then a straight line to the goal. Without a turn, the line alone.
// ****************************************************************************
struct TurnPath
{
    Vector3 center{};      //!< Centre of the arc.
    Vector3 e1{};          //!< From the centre to the start of the arc.
    Vector3 e2{};          //!< Direction of the tool at the start.
    Vector3 corner{};      //!< End of the arc, start of the line.
    Vector3 goal{};        //!< End of the line.
    double radius = 0.0;   //!< Radius of the arc (m).
    double arc = 0.0;      //!< Length of the arc (m).
    double straight = 0.0; //!< Length of the line (m).
};

// ----------------------------------------------------------------------------
//! The point of @p_path at the distance @p_sigma from its start.
// ----------------------------------------------------------------------------
static Vector3 pointOf(TurnPath const& p_path, double p_sigma)
{
    if (p_sigma < p_path.arc)
    {
        double const angle = p_sigma / p_path.radius;
        return p_path.center +
               (p_path.e1 * std::cos(angle) + p_path.e2 * std::sin(angle)) *
                   p_path.radius;
    }
    double const u =
        p_path.straight > 0.0
            ? std::min(1.0, (p_sigma - p_path.arc) / p_path.straight)
            : 1.0;
    return p_path.corner + (p_path.goal - p_path.corner) * u;
}

// ----------------------------------------------------------------------------
//! The arc and the line from @p_start, moving along the unit vector
//! @p_direction, to @p_goal, with an arc of @p_radius at most.
// ----------------------------------------------------------------------------
static Result<TurnPath> turnPath(Vector3 const& p_start,
                                 Vector3 const& p_direction,
                                 double p_radius,
                                 Vector3 const& p_goal)
{
    using compages::vector::dot;
    TurnPath path;
    path.goal = p_goal;
    Vector3 const to_goal = p_goal - p_start;
    double const ahead = dot(to_goal, p_direction);
    Vector3 const side = to_goal - p_direction * ahead;
    double const offset = side.norm();
    if (offset < 1e-9)
    {
        if (ahead <= 0.0)
        {
            return failure("moving_start: the goal is behind the moving tool");
        }
        path.corner = p_start;
        path.straight = to_goal.norm();
        return path;
    }
    // The goal must stay outside the circle: radius < |w|² / (2 offset).
    // A tighter arc would ask the tool for more than its acceleration.
    double const room = dot(to_goal, to_goal) / (2.0 * offset);
    path.radius = std::max(MIN_TURN_RADIUS, p_radius);
    if (path.radius > 0.9 * room)
    {
        return failure("moving_start: the goal is too close to the moving "
                       "tool for a turn at this speed: give the move before "
                       "it a smaller zone");
    }
    Vector3 const normal = side / offset;
    path.center = p_start + normal * path.radius;
    path.e1 = normal * -1.0;
    path.e2 = p_direction;
    // In the plane of the turn: the tangent from the goal to the circle.
    Vector3 const g = p_goal - path.center;
    double const g1 = dot(g, path.e1);
    double const g2 = dot(g, path.e2);
    double const far = std::hypot(g1, g2);
    double const phi = std::atan2(g2, g1);
    double const spread = std::acos(path.radius / far);
    double best = std::numeric_limits<double>::infinity();
    for (double const candidate : { phi - spread, phi + spread })
    {
        double angle = std::fmod(candidate, 2.0 * std::numbers::pi);
        angle += angle < 0.0 ? 2.0 * std::numbers::pi : 0.0;
        // The tool leaves the arc toward the goal, not away from it.
        double const x = path.radius * std::cos(angle);
        double const y = path.radius * std::sin(angle);
        if ((g1 - x) * -std::sin(angle) + (g2 - y) * std::cos(angle) > 0.0)
        {
            best = std::min(best, angle);
        }
    }
    if (!(best <= std::numbers::pi))
    {
        return failure("moving_start: the goal is behind the moving tool");
    }
    path.arc = path.radius * best;
    path.corner =
        path.center +
        (path.e1 * std::cos(best) + path.e2 * std::sin(best)) * path.radius;
    path.straight = (p_goal - path.corner).norm();
    return path;
}

// ----------------------------------------------------------------------------
//! The start and the limits have one value per joint, the link exists.
// ----------------------------------------------------------------------------
static Result<void> checkInputs(Robot const& p_robot,
                                MotionState const& p_from,
                                std::string const& p_frame,
                                MotionLimits const& p_limits)
{
    std::size_t const count = p_robot.getJoints().countJoints();
    if (p_from.position.size() != count || p_from.velocity.size() != count)
    {
        return failure("the start state has not one value per joint");
    }
    if (p_limits.velocity.size() != count ||
        p_limits.acceleration.size() != count)
    {
        return failure("the limits have not one value per joint");
    }
    if (!(p_limits.speed_scale > 0.0 && p_limits.speed_scale <= 1.0))
    {
        return failure("the speed scale is not in ]0, 1]");
    }
    if (!p_robot.getKinematics().hasFrame(p_frame))
    {
        return failure("robot '" + p_robot.getId() + "' has no link '" +
                       p_frame + "'");
    }
    return success();
}

// ****************************************************************************
//! The path of the link in space, and how fast the link already goes along it
//! at the start (zero at rest).
// ****************************************************************************
struct ToolPath
{
    TurnPath way{};
    Quaternion from{};         //!< Rotation of the link at the start.
    Quaternion to{};           //!< Rotation at the goal.
    double length = 0.0;       //!< Of the arc and of the line (m).
    double turn = 0.0;         //!< Angle between the rotations (rad).
    double speed = 0.0;        //!< Of the link at the start (m/s).
    double acceleration = 0.0; //!< Along the path, at the start (m/s²).
};

// ----------------------------------------------------------------------------
//! From where the link is to the goal. At rest, a straight line; moving (a
//! blend), an arc that keeps the direction of the tool, then a straight line.
// ----------------------------------------------------------------------------
static Result<ToolPath> toolPath(Robot const& p_robot,
                                 MotionState const& p_from,
                                 std::string const& p_frame,
                                 Pose const& p_goal,
                                 MotionLimits const& p_limits,
                                 bool p_moving)
{
    Pose const from = p_robot.getKinematics().requireFramePose(
        p_frame, toModel(p_robot, p_from.position));
    ToolPath path;
    path.from = from.rotation;
    path.to = p_goal.rotation;
    path.turn = turnAngle(from.rotation, p_goal.rotation);
    path.way.corner = from.position;
    path.way.goal = p_goal.position;
    path.way.straight = distance(from.position, p_goal.position).value();
    if (p_moving)
    {
        double const scale = p_limits.speed_scale;
        ToolState const tool = toolState(p_robot, p_frame, p_from);
        path.speed = tool.velocity.norm();
        if (path.speed < TOOL_STILL)
        {
            return failure("moving_start: the joints move but the link does "
                           "not: wait for the end of the move before");
        }
        if (path.speed > p_limits.tool_speed.value() * scale * TOOL_MARGIN)
        {
            return failure("moving_start: the link moves faster than the "
                           "line allows: give the move before it no zone, or "
                           "the same tool speed");
        }
        Vector3 const direction = tool.velocity / path.speed;
        path.acceleration = compages::vector::dot(tool.acceleration, direction);
        // The tightest turn at this speed under the tool acceleration.
        double const lateral =
            p_limits.tool_acceleration.value() * scale * scale;
        ROBOTIK_TRY_ASSIGN(path.way,
                           turnPath(from.position,
                                    direction,
                                    path.speed * path.speed / lateral,
                                    p_goal.position));
    }
    path.length = path.way.arc + path.way.straight;
    return path;
}

// ----------------------------------------------------------------------------
//! The joints of the move: those that change along the line, and those
//! that still move at the start.
// ----------------------------------------------------------------------------
static std::vector<JointId> movingJoints(SampledLine const& p_line,
                                         std::span<double const> p_velocity)
{
    std::vector<double> const& start = p_line.points.front();
    std::vector<JointId> ids;
    for (JointId id = 0; id < p_velocity.size(); ++id)
    {
        if (std::abs(p_velocity[id]) > AT_REST ||
            std::ranges::any_of(
                p_line.points,
                [&](std::vector<double> const& p_point) noexcept
                { return std::abs(p_point[id] - start[id]) > STILL; }))
        {
            ids.push_back(id);
        }
    }
    return ids;
}

//! Highest rates of the abscissa s of the line, from 0 to 1.
struct LineRates
{
    double speed = std::numeric_limits<double>::infinity();
    double acceleration = std::numeric_limits<double>::infinity();
};

// ----------------------------------------------------------------------------
//! The rates of s under the limits of the tool, its speed and its turn.
// ----------------------------------------------------------------------------
static LineRates ratesOf(ToolPath const& p_path, MotionLimits const& p_limits)
{
    double const scale = p_limits.speed_scale;
    LineRates rates;
    auto const limit =
        [&](double p_size, double p_speed, double p_acceleration) noexcept
    {
        if (p_size > 0.0)
        {
            rates.speed = std::min(rates.speed, p_speed * scale / p_size);
            rates.acceleration = std::min(
                rates.acceleration, p_acceleration * scale * scale / p_size);
        }
    };
    limit(p_path.length,
          p_limits.tool_speed.value(),
          p_limits.tool_acceleration.value());
    limit(p_path.turn,
          p_limits.tool_turn_rate.value(),
          p_limits.tool_turn_acceleration.value());
    if (!std::isfinite(rates.speed) || !std::isfinite(rates.acceleration))
    {
        // Only joints that do not move the link: a joint move does it.
        return { 1.0, 1.0 };
    }
    return rates;
}

// ----------------------------------------------------------------------------
Result<Motion> planLinearMove(Robot const& p_robot,
                              MotionState const& p_from,
                              std::string const& p_frame,
                              Pose const& p_goal,
                              MotionLimits const& p_limits,
                              std::optional<Seconds> p_duration)
{
    ROBOTIK_TRY(checkInputs(p_robot, p_from, p_frame, p_limits));
    bool const moving = std::ranges::any_of(
        p_from.velocity,
        [](double p_v) noexcept { return std::abs(p_v) > AT_REST; });
    ROBOTIK_TRY_LET(
        path, toolPath(p_robot, p_from, p_frame, p_goal, p_limits, moving));

    // The joints at each point of the line.
    auto const count_points = std::max<std::size_t>(
        1U,
        static_cast<std::size_t>(
            std::max(std::ceil(path.length / LINE_STEP.value()),
                     std::ceil(path.turn / LINE_TURN_STEP.value()))));
    auto const at = [&path](double p_s)
    {
        return Pose{ pointOf(path.way, p_s * path.length),
                     slerp(path.from, path.to, p_s) };
    };
    ROBOTIK_TRY_LET(line,
                    sampleLine(p_robot,
                               p_from.position,
                               p_frame,
                               at,
                               count_points,
                               p_limits.min_manipulability));
    deriveLine(line);

    std::vector<JointId> const ids = movingJoints(line, p_from.velocity);
    Motion motion;
    motion.kind = Motion::Kind::Linear;
    motion.joints = ids.size();
    motion.ids = ids;
    if (ids.empty())
    {
        return motion;
    }

    // Slow the line down until every joint is within its limits.
    double const scale = p_limits.speed_scale;
    std::vector<double> velocity = p_limits.velocity;
    std::vector<double> acceleration = p_limits.acceleration;
    for (JointId id = 0; id < velocity.size(); ++id)
    {
        velocity[id] *= scale;
        acceleration[id] *= scale * scale;
    }
    MotionState start;
    start.position = { 0.0 };
    // A blend starts at the speed of the tool along the path.
    double const inverse = path.length > 0.0 ? 1.0 / path.length : 0.0;
    start.velocity = { path.speed * inverse };
    start.acceleration = { path.acceleration * inverse };
    std::vector<double> const goal{ 1.0 };
    LineRates rates = ratesOf(path, p_limits);
    for (int attempt = 0; attempt < MAX_SLOWDOWNS; ++attempt)
    {
        std::unique_ptr<detail::TimeLaw> law = detail::makeRuckigLaw(1U);
        std::vector<double> const v{ rates.speed };
        std::vector<double> const a{ rates.acceleration };
        std::vector<double> const j{ rates.acceleration /
                                     DEFAULT_RISE_TIME.value() };
        ROBOTIK_TRY_ASSIGN(motion.duration,
                           within("linear move",
                                  law->plan(detail::TimeLawInput{
                                      start, goal, v, a, j, p_duration })));
        tabulateLine(*law, line, ids, motion);
        if (moving)
        {
            // The first row is the commanded state the move starts from.
            for (std::size_t i = 0; i < ids.size(); ++i)
            {
                motion.velocities[i] = p_from.velocity[ids[i]];
            }
        }
        auto const [speed, acc] =
            excess(motion, ids, velocity, acceleration, moving);
        if (speed <= LIMIT_MARGIN && acc <= LIMIT_MARGIN)
        {
            return motion;
        }
        // Slower in time: the speed scales by r, the acceleration by r².
        double const r = std::max(speed, std::sqrt(acc)) * SLOWDOWN;
        rates.speed /= r;
        rates.acceleration /= r * r;
        // A blend cannot be slower than the speed it starts with.
        if (rates.speed < start.velocity[0])
        {
            return failure("moving_start: the joints cannot follow the turn "
                           "at the speed of the move before: give it a "
                           "smaller zone, or a slower speed");
        }
    }
    return failure("joint_limit: the line cannot be slowed down enough for "
                   "the joints");
}

} // namespace robotik
