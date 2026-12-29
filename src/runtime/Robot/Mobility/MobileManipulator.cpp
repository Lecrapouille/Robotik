// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Mobility/MobileManipulator.hpp"
#include "RobotIK/Robot/Kinematics.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace robotik
{

//! Size of a tool twist: linear X, Y, Z then angular X, Y, Z.
static constexpr std::size_t TWIST = 6;

//! 6 x 6 matrix, row major.
using Matrix6 = std::array<double, TWIST * TWIST>;

//! Twist or error of the tool.
using Vector6 = std::array<double, TWIST>;

// -----------------------------------------------------------------------------
//! Solves A x = b for a symmetric positive matrix (Cholesky), in place: @p
//! p_b becomes x. @return false when A is not positive.
static bool solveCholesky(Matrix6& p_a, Vector6& p_b)
{
    for (std::size_t j = 0; j < TWIST; ++j)
    {
        double diagonal = p_a[j * TWIST + j];
        for (std::size_t k = 0; k < j; ++k)
        {
            diagonal -= p_a[j * TWIST + k] * p_a[j * TWIST + k];
        }
        if (!(diagonal > 0.0))
        {
            return false;
        }
        double const root = std::sqrt(diagonal);
        p_a[j * TWIST + j] = root;
        for (std::size_t i = j + 1; i < TWIST; ++i)
        {
            double sum = p_a[i * TWIST + j];
            for (std::size_t k = 0; k < j; ++k)
            {
                sum -= p_a[i * TWIST + k] * p_a[j * TWIST + k];
            }
            p_a[i * TWIST + j] = sum / root;
        }
    }
    // L y = b, then L^T x = y.
    for (std::size_t i = 0; i < TWIST; ++i)
    {
        double sum = p_b[i];
        for (std::size_t k = 0; k < i; ++k)
        {
            sum -= p_a[i * TWIST + k] * p_b[k];
        }
        p_b[i] = sum / p_a[i * TWIST + i];
    }
    for (std::size_t i = TWIST; i-- > 0;)
    {
        double sum = p_b[i];
        for (std::size_t k = i + 1; k < TWIST; ++k)
        {
            sum -= p_a[k * TWIST + i] * p_b[k];
        }
        p_b[i] = sum / p_a[i * TWIST + i];
    }
    return true;
}

// -----------------------------------------------------------------------------
//! Smallest eigenvalue of a symmetric matrix (cyclic Jacobi rotations).
static double smallestEigenvalue(Matrix6 p_a)
{
    for (int sweep = 0; sweep < 30; ++sweep)
    {
        double off = 0.0;
        for (std::size_t p = 0; p < TWIST; ++p)
        {
            for (std::size_t q = p + 1; q < TWIST; ++q)
            {
                off += p_a[p * TWIST + q] * p_a[p * TWIST + q];
            }
        }
        if (off < 1e-24)
        {
            break;
        }
        for (std::size_t p = 0; p < TWIST; ++p)
        {
            for (std::size_t q = p + 1; q < TWIST; ++q)
            {
                double const apq = p_a[p * TWIST + q];
                if (std::abs(apq) < 1e-300)
                {
                    continue;
                }
                double const theta =
                    (p_a[q * TWIST + q] - p_a[p * TWIST + p]) / (2.0 * apq);
                double const t =
                    std::copysign(1.0, theta) /
                    (std::abs(theta) + std::sqrt(theta * theta + 1.0));
                double const c = 1.0 / std::sqrt(t * t + 1.0);
                double const s = t * c;
                for (std::size_t k = 0; k < TWIST; ++k)
                {
                    double const akp = p_a[k * TWIST + p];
                    double const akq = p_a[k * TWIST + q];
                    p_a[k * TWIST + p] = c * akp - s * akq;
                    p_a[k * TWIST + q] = s * akp + c * akq;
                }
                for (std::size_t k = 0; k < TWIST; ++k)
                {
                    double const apk = p_a[p * TWIST + k];
                    double const aqk = p_a[q * TWIST + k];
                    p_a[p * TWIST + k] = c * apk - s * aqk;
                    p_a[q * TWIST + k] = s * apk + c * aqk;
                }
            }
        }
    }
    double smallest = p_a[0];
    for (std::size_t i = 1; i < TWIST; ++i)
    {
        smallest = std::min(smallest, p_a[i * TWIST + i]);
    }
    return smallest;
}

// -----------------------------------------------------------------------------
//! Rotation vector (axis times angle) of the shortest rotation @p p_rotation.
static Vector3 logOf(Quaternion const& p_rotation)
{
    double w = p_rotation[0];
    Vector3 axis(p_rotation[1], p_rotation[2], p_rotation[3]);
    if (w < 0.0)
    {
        w = -w;
        axis = -axis;
    }
    double const sine =
        std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    if (sine < 1e-12)
    {
        return axis * 2.0;
    }
    return axis * (2.0 * std::atan2(sine, w) / sine);
}

// -----------------------------------------------------------------------------
MobileManipulator::MobileManipulator(Kinematics const& p_arm,
                                     std::size_t p_tool,
                                     Pose const& p_mount,
                                     bool p_holonomic)
    : m_arm(p_arm),
      m_tool(p_tool),
      m_mount(p_mount),
      m_holonomic(p_holonomic),
      m_base_columns(p_holonomic ? 3U : 2U),
      m_arm_jacobian(TWIST * p_arm.countV()),
      m_jacobian(TWIST * (m_base_columns + p_arm.countV())),
      m_joints(p_arm.countV()),
      m_posture(p_arm.getConfiguration().begin(),
                p_arm.getConfiguration().end()),
      m_solution(m_base_columns + p_arm.countV()),
      m_pull(m_base_columns + p_arm.countV())
{
}

// -----------------------------------------------------------------------------
void MobileManipulator::setPosture(std::span<double const> p_q)
{
    if (p_q.size() == m_posture.size())
    {
        std::copy(p_q.begin(), p_q.end(), m_posture.begin());
    }
}

// -----------------------------------------------------------------------------
MobileManipulator::Command
MobileManipulator::track(Pose const& p_target,
                         Pose const& p_base,
                         std::span<double const> p_q) noexcept
{
    std::size_t const joints = m_joints.size();
    std::size_t const unknowns = m_base_columns + joints;
    std::fill(m_joints.begin(), m_joints.end(), 0.0);
    Command command{};
    command.joints = m_joints;
    if (p_q.size() != m_posture.size())
    {
        return command;
    }

    // Tool pose and arm Jacobian, turned from the arm base axes to the world.
    Pose const arm_base = p_base * m_mount;
    command.tool =
        arm_base * m_arm.getFrameJacobian(m_tool, p_q, m_arm_jacobian);
    Vector3 const tool = command.tool.position;
    Vector3 const lever = tool - p_base.position;
    double const heading = yaw(p_base.rotation).value();
    double const cosine = std::cos(heading);
    double const sine = std::sin(heading);

    // Base columns: forward, (sideways), turn, as base speeds.
    double const weight = m_gains.base_weight;
    auto at = [&](std::size_t p_row, std::size_t p_column) -> double&
    { return m_jacobian[p_row * unknowns + p_column]; };
    std::fill(m_jacobian.begin(), m_jacobian.end(), 0.0);
    std::size_t column = 0;
    at(0, column) = cosine;
    at(1, column) = sine;
    ++column;
    if (m_holonomic)
    {
        at(0, column) = -sine;
        at(1, column) = cosine;
        ++column;
    }
    at(0, column) = -lever[1];
    at(1, column) = lever[0];
    at(5, column) = 1.0;
    for (std::size_t j = 0; j < joints; ++j)
    {
        for (std::size_t half = 0; half < 2; ++half)
        {
            std::size_t const row = 3 * half;
            Vector3 const local(m_arm_jacobian[(row + 0) * joints + j],
                                m_arm_jacobian[(row + 1) * joints + j],
                                m_arm_jacobian[(row + 2) * joints + j]);
            Vector3 const world = compages::rotate(arm_base.rotation, local);
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                at(row + axis, m_base_columns + j) = world[axis];
            }
        }
    }

    // Wanted tool twist: the error times the gains.
    Vector3 const position_error = p_target.position - tool;
    Vector3 const rotation_error =
        logOf(p_target.rotation * command.tool.rotation.conjugate());
    command.distance = Length(norm(position_error));
    command.angle = Radians(norm(rotation_error));
    Vector6 twist{};
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        twist[axis] = m_gains.position.value() * position_error[axis];
        twist[3 + axis] = m_gains.rotation.value() * rotation_error[axis];
    }

    // A = J W J^T + lambda^2 I, factored once for the task and the pull.
    // Damping only near a singular pose (smallest singular value under the
    // threshold): elsewhere the solve is exact and the posture pull leaves
    // no error at the tool.
    Matrix6 normal{};
    for (std::size_t r = 0; r < TWIST; ++r)
    {
        for (std::size_t c = 0; c <= r; ++c)
        {
            double sum = 0.0;
            for (std::size_t k = 0; k < unknowns; ++k)
            {
                double const w = (k < m_base_columns) ? weight : 1.0;
                sum += at(r, k) * w * at(c, k);
            }
            normal[r * TWIST + c] = sum;
            normal[c * TWIST + r] = sum;
        }
    }
    double const threshold = m_gains.singular * m_gains.singular;
    double const smallest = std::max(0.0, smallestEigenvalue(normal));
    if (smallest < threshold)
    {
        double const closeness = 1.0 - smallest / threshold;
        double const lambda2 =
            m_gains.damping * m_gains.damping * closeness * closeness;
        for (std::size_t r = 0; r < TWIST; ++r)
        {
            normal[r * TWIST + r] += lambda2;
        }
    }

    // Pull toward the posture (arm only), and the twist it would give.
    std::fill(m_pull.begin(), m_pull.end(), 0.0);
    if (m_arm.countQ() == joints)
    {
        for (std::size_t j = 0; j < joints; ++j)
        {
            m_pull[m_base_columns + j] =
                m_gains.posture.value() * (m_posture[j] - p_q[j]);
        }
    }
    Vector6 pulled{};
    for (std::size_t r = 0; r < TWIST; ++r)
    {
        for (std::size_t k = 0; k < unknowns; ++k)
        {
            pulled[r] += at(r, k) * m_pull[k];
        }
        // Solve for (twist - J pull): the pull keeps only what does not
        // move the tool.
        pulled[r] = twist[r] - pulled[r];
    }
    Matrix6 factors = normal;
    if (!solveCholesky(factors, pulled))
    {
        return command;
    }
    // x = pull + W J^T A^-1 (twist - J pull).
    for (std::size_t k = 0; k < unknowns; ++k)
    {
        double sum = 0.0;
        for (std::size_t r = 0; r < TWIST; ++r)
        {
            sum += at(r, k) * pulled[r];
        }
        double const w = (k < m_base_columns) ? weight : 1.0;
        m_solution[k] = m_pull[k] + w * sum;
    }

    // Scale everything down together when one speed passes its limit.
    double const forward = m_solution[0];
    double const lateral = m_holonomic ? m_solution[1] : 0.0;
    double const turn = m_solution[m_base_columns - 1];
    double ratio = std::hypot(forward, lateral) / m_limits.linear.value();
    ratio = std::max(ratio, std::abs(turn) / m_limits.turn.value());
    for (std::size_t j = 0; j < joints; ++j)
    {
        ratio = std::max(ratio,
                         std::abs(m_solution[m_base_columns + j]) /
                             m_limits.joint.value());
    }
    double const scale = (ratio > 1.0) ? 1.0 / ratio : 1.0;
    command.base.forward = LinearVelocity(forward * scale);
    command.base.lateral = LinearVelocity(lateral * scale);
    command.base.yaw = AngularVelocity(turn * scale);
    for (std::size_t j = 0; j < joints; ++j)
    {
        m_joints[j] = m_solution[m_base_columns + j] * scale;
    }
    return command;
}

} // namespace robotik
