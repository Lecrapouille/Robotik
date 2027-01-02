// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Kinematics.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

static constexpr int IK_MAX_ITERATIONS = 500;
static constexpr double IK_STEP = 0.5;
static constexpr double IK_DAMPING = 1e-4;
static constexpr double IK_TOLERANCE = 1e-4;
//! Largest joint move of one iteration (rad or m, norm over the joints).
static constexpr double IK_MAX_JOINT_STEP = 0.2;
//! Joint change of one iteration under which a part goal has stopped at its
//! closest point.
static constexpr double IK_STALL = 1e-9;
//! Treat a movement direction as unavailable below this sensitivity threshold.
//! The calculation uses a matrix called the Jacobian, in metres or radians per
//! joint unit.
static constexpr double JACOBIAN_RANK_TOLERANCE = 1e-3;
//! A direction is movable when the joints produce at least this share of it.
static constexpr double MOVABLE_SHARE = 0.9;

namespace robotik
{

// ****************************************************************************
//! The memory of one IK search, reserved once with the model: a search
//! then allocates nothing (see Kinematics::solveIK).
// ****************************************************************************
struct IkWorkspace
{
    //! Pinocchio data of the search: the model keeps its own.
    pinocchio::Data data;
    //! Joint values of the search, and of the iteration before.
    Eigen::VectorXd q;
    Eigen::VectorXd previous;
    //! Joint change of one iteration (nv).
    Eigen::VectorXd velocity;
    //! Right side of the normal equations (nv).
    Eigen::VectorXd rhs;
    //! Jacobian of the frame, and the rows the goal uses (6 x nv).
    Eigen::MatrixXd jacobian;
    Eigen::MatrixXd rows;
    //! Normal matrix and its factors (nv x nv).
    Eigen::MatrixXd jtj;
    Eigen::LDLT<Eigen::MatrixXd> ldlt;

    // -----------------------------------------------------------------------------
    explicit IkWorkspace(pinocchio::Model const& p_model)
        : data(p_model),
          q(p_model.nq),
          previous(p_model.nq),
          velocity(p_model.nv),
          rhs(p_model.nv),
          jacobian(6, p_model.nv),
          rows(6, p_model.nv),
          jtj(p_model.nv, p_model.nv),
          ldlt(p_model.nv)
    {
    }
};

struct Kinematics::Impl
{
    pinocchio::Model model;
    std::unique_ptr<pinocchio::Data> data;
    Eigen::VectorXd q;
    Eigen::VectorXd v;
    //! Memory of the IK search.
    std::unique_ptr<IkWorkspace> ik;
};

// -----------------------------------------------------------------------------
//! Pose of tcp in the mount frame of the tool. The mount itself is the
//! identity on the robot flange, so this is also the pose of tcp on the
//! flange.
static pinocchio::SE3 tcpInMount(ToolMount const& p_tool)
{
    pinocchio::Model tool;
    pinocchio::urdf::buildModel(p_tool.urdf.string(), tool);
    if (!tool.existFrame(p_tool.mount) || !tool.existFrame("tcp"))
    {
        throw std::runtime_error("Tool '" + p_tool.urdf.string() +
                                 "' needs frames " + p_tool.mount + " and tcp");
    }
    pinocchio::Data data(tool);
    Eigen::VectorXd const q = pinocchio::neutral(tool);
    pinocchio::forwardKinematics(tool, data, q);
    pinocchio::updateFramePlacements(tool, data);
    return data.oMf[tool.getFrameId(p_tool.mount)].inverse() *
           data.oMf[tool.getFrameId("tcp")];
}

// -----------------------------------------------------------------------------
Kinematics::Kinematics(std::filesystem::path const& p_urdf,
                       ToolMount const& p_tool)
    : Kinematics(require(loadUrdf(p_urdf)), p_tool)
{
}

// -----------------------------------------------------------------------------
Kinematics::Kinematics(Urdf const& p_urdf, ToolMount const& p_tool)
    : m_impl(std::make_unique<Impl>())
{
    pinocchio::urdf::buildModelFromXML(p_urdf.text, m_impl->model);
    if (hasTool(p_tool))
    {
        if (!m_impl->model.existFrame(p_tool.flange))
        {
            throw std::runtime_error(nameOf(p_urdf) + " has no frame " +
                                     p_tool.flange);
        }
        pinocchio::SE3 const tcp = tcpInMount(p_tool);
        pinocchio::FrameIndex const flange_id =
            m_impl->model.getFrameId(p_tool.flange);
        pinocchio::Frame const& flange = m_impl->model.frames[flange_id];
        pinocchio::JointIndex const parent = flange.parentJoint;
        pinocchio::SE3 const placement = flange.placement * tcp;
        m_impl->model.addFrame(
            pinocchio::Frame(
                "tcp", parent, flange_id, placement, pinocchio::OP_FRAME),
            false);
    }
    m_impl->q = pinocchio::neutral(m_impl->model);
    m_impl->v = Eigen::VectorXd::Zero(m_impl->model.nv);
    reserve();
}

// -----------------------------------------------------------------------------
Kinematics::Kinematics(std::unique_ptr<Impl> p_impl) : m_impl(std::move(p_impl))
{
    reserve();
}

// -----------------------------------------------------------------------------
void Kinematics::reserve()
{
    m_impl->data = std::make_unique<pinocchio::Data>(m_impl->model);
    m_impl->ik = std::make_unique<IkWorkspace>(m_impl->model);
    updateKinematics();
}

// -----------------------------------------------------------------------------
std::unique_ptr<Kinematics> Kinematics::copy() const
{
    auto twin = std::make_unique<Impl>();
    twin->model = m_impl->model;
    twin->q = m_impl->q;
    twin->v = m_impl->v;
    return std::unique_ptr<Kinematics>(new Kinematics(std::move(twin)));
}

Kinematics::~Kinematics() = default;

// -----------------------------------------------------------------------------
std::size_t Kinematics::countQ() const
{
    return static_cast<std::size_t>(m_impl->model.nq);
}

// -----------------------------------------------------------------------------
std::size_t Kinematics::countV() const
{
    return static_cast<std::size_t>(m_impl->model.nv);
}

// -----------------------------------------------------------------------------
std::span<double> Kinematics::configuration()
{
    return { m_impl->q.data(), static_cast<std::size_t>(m_impl->q.size()) };
}

// -----------------------------------------------------------------------------
std::span<double const> Kinematics::configuration() const
{
    return { m_impl->q.data(), static_cast<std::size_t>(m_impl->q.size()) };
}

// -----------------------------------------------------------------------------
std::span<double> Kinematics::velocity()
{
    return { m_impl->v.data(), static_cast<std::size_t>(m_impl->v.size()) };
}

// -----------------------------------------------------------------------------
std::span<double const> Kinematics::velocity() const
{
    return { m_impl->v.data(), static_cast<std::size_t>(m_impl->v.size()) };
}

// -----------------------------------------------------------------------------
void Kinematics::updateKinematics()
{
    pinocchio::forwardKinematics(
        m_impl->model, *m_impl->data, m_impl->q, m_impl->v);
    pinocchio::updateFramePlacements(m_impl->model, *m_impl->data);
}

// -----------------------------------------------------------------------------
bool Kinematics::hasJoint(std::string const& p_name) const
{
    return m_impl->model.existJointName(p_name);
}

// -----------------------------------------------------------------------------
std::size_t Kinematics::jointId(std::string const& p_name) const
{
    return static_cast<std::size_t>(m_impl->model.getJointId(p_name));
}

// -----------------------------------------------------------------------------
int Kinematics::qIndex(std::string const& p_name) const
{
    if (!hasJoint(p_name))
    {
        return -1;
    }
    auto const id = m_impl->model.getJointId(p_name);
    if (m_impl->model.nqs[id] != 1)
    {
        return -1;
    }
    return m_impl->model.idx_qs[id];
}

// -----------------------------------------------------------------------------
int Kinematics::vIndex(std::string const& p_name) const
{
    if (!hasJoint(p_name))
    {
        return -1;
    }
    auto const id = m_impl->model.getJointId(p_name);
    if (m_impl->model.nvs[id] != 1)
    {
        return -1;
    }
    return m_impl->model.idx_vs[id];
}

// -----------------------------------------------------------------------------
bool Kinematics::hasFrame(std::string const& p_name) const
{
    return m_impl->model.existFrame(p_name);
}

// -----------------------------------------------------------------------------
std::vector<std::string> Kinematics::linkFrames() const
{
    std::vector<std::string> names;
    for (pinocchio::Frame const& frame : m_impl->model.frames)
    {
        if (frame.type == pinocchio::BODY && frame.parentJoint != 0)
        {
            names.push_back(frame.name);
        }
    }
    return names;
}

// -----------------------------------------------------------------------------
//! A placement of Pinocchio as a pose of RobotIK.
static Pose toPose(pinocchio::SE3 const& p_placement)
{
    Eigen::Quaterniond const rotation(p_placement.rotation());
    return Pose{ { p_placement.translation().x(),
                   p_placement.translation().y(),
                   p_placement.translation().z() },
                 { rotation.w(), rotation.x(), rotation.y(), rotation.z() } };
}

// -----------------------------------------------------------------------------
//! Where a frame is for the joint values of @p_work.
static Pose placeFrame(pinocchio::Model const& p_model,
                       IkWorkspace& p_work,
                       std::size_t p_frame)
{
    pinocchio::forwardKinematics(p_model, p_work.data, p_work.q);
    pinocchio::updateFramePlacements(p_model, p_work.data);
    return toPose(p_work.data.oMf[static_cast<pinocchio::FrameIndex>(p_frame)]);
}

// -----------------------------------------------------------------------------
std::size_t Kinematics::frameId(std::string const& p_name) const
{
    return static_cast<std::size_t>(m_impl->model.getFrameId(p_name));
}

// -----------------------------------------------------------------------------
Pose Kinematics::framePose(std::size_t p_frame,
                           std::span<double const> p_q) const
{
    IkWorkspace& work = *m_impl->ik;
    work.q = Eigen::Map<Eigen::VectorXd const>(
        p_q.data(), static_cast<Eigen::Index>(p_q.size()));
    return placeFrame(m_impl->model, work, p_frame);
}

// -----------------------------------------------------------------------------
Pose Kinematics::framePose(std::size_t p_frame,
                           std::span<int const> p_indices,
                           std::span<JointId const> p_ids,
                           std::span<double const> p_positions) const
{
    IkWorkspace& work = *m_impl->ik;
    work.q = m_impl->q;
    std::size_t const count = std::min(p_ids.size(), p_positions.size());
    for (std::size_t i = 0; i < count; ++i)
    {
        int const index =
            p_ids[i] < p_indices.size() ? p_indices[p_ids[i]] : -1;
        if (index >= 0)
        {
            work.q[index] = p_positions[i];
        }
    }
    return placeFrame(m_impl->model, work, p_frame);
}

// -----------------------------------------------------------------------------
Pose Kinematics::frameJacobian(std::size_t p_frame,
                               std::span<double const> p_q,
                               std::span<double> p_jacobian) const
{
    pinocchio::Model const& model = m_impl->model;
    IkWorkspace& work = *m_impl->ik;
    work.q = Eigen::Map<Eigen::VectorXd const>(
        p_q.data(), static_cast<Eigen::Index>(p_q.size()));
    auto const frame = static_cast<pinocchio::FrameIndex>(p_frame);
    pinocchio::forwardKinematics(model, work.data, work.q);
    pinocchio::updateFramePlacements(model, work.data);
    if (p_jacobian.size() == 6U * static_cast<std::size_t>(model.nv))
    {
        // Only the columns of the joints above the frame are written.
        work.jacobian.setZero();
        pinocchio::computeFrameJacobian(model,
                                        work.data,
                                        work.q,
                                        frame,
                                        pinocchio::LOCAL_WORLD_ALIGNED,
                                        work.jacobian);
        for (Eigen::Index row = 0; row < 6; ++row)
        {
            for (Eigen::Index column = 0; column < model.nv; ++column)
            {
                p_jacobian[static_cast<std::size_t>(row * model.nv + column)] =
                    work.jacobian(row, column);
            }
        }
    }
    return toPose(work.data.oMf[frame]);
}

// -----------------------------------------------------------------------------
Pose Kinematics::framePose(std::size_t p_frame) const
{
    return toPose(m_impl->data->oMf[p_frame]);
}

// -----------------------------------------------------------------------------
std::optional<std::vector<double>>
Kinematics::solveIK(std::string const& p_frame,
                    Pose const& p_target,
                    std::span<double const> p_seed,
                    IkGoal p_goal) const
{
    if (!hasFrame(p_frame))
    {
        return std::nullopt;
    }
    std::vector<double> solution(countQ());
    if (!solveIK(frameId(p_frame), p_target, p_seed, solution, p_goal))
    {
        return std::nullopt;
    }
    return solution;
}

// -----------------------------------------------------------------------------
bool Kinematics::solveIK(std::size_t p_frame,
                         Pose const& p_target,
                         std::span<double const> p_seed,
                         std::span<double> p_solution,
                         IkGoal p_goal) const
{
    pinocchio::Model const& model = m_impl->model;
    if (p_frame >= model.frames.size() || p_solution.size() != countQ())
    {
        return false;
    }
    IkWorkspace& work = *m_impl->ik;
    Eigen::VectorXd& q = work.q;
    if (p_seed.size() == countQ())
    {
        q = Eigen::Map<Eigen::VectorXd const>(
            p_seed.data(), static_cast<Eigen::Index>(p_seed.size()));
    }
    else
    {
        q = m_impl->q;
    }

    Eigen::Quaterniond rotation(p_target.rotation.w,
                                p_target.rotation.x,
                                p_target.rotation.y,
                                p_target.rotation.z);
    if (rotation.norm() < 1e-12)
    {
        rotation = Eigen::Quaterniond::Identity();
    }
    rotation.normalize();
    pinocchio::SE3 const oMdes(rotation.toRotationMatrix(),
                               Eigen::Vector3d(p_target.position.x,
                                               p_target.position.y,
                                               p_target.position.z));
    auto const frame = static_cast<pinocchio::FrameIndex>(p_frame);
    auto const write = [&q, p_solution]()
    {
        std::copy(q.data(), q.data() + q.size(), p_solution.begin());
        return true;
    };

    // The whole pose uses six rows of the Jacobian, a part goal three.
    Eigen::Index const count = p_goal == IkGoal::Whole ? 6 : 3;
    Eigen::Matrix<double, 6, 1> error;
    for (int iteration = 0; iteration < IK_MAX_ITERATIONS; ++iteration)
    {
        pinocchio::forwardKinematics(model, work.data, q);
        pinocchio::updateFramePlacements(model, work.data);
        pinocchio::SE3 const& oMf = work.data.oMf[frame];

        if (p_goal == IkGoal::Whole)
        {
            pinocchio::SE3 const iMd = oMf.actInv(oMdes);
            error = pinocchio::log6(iMd).toVector();
        }
        else if (p_goal == IkGoal::Position)
        {
            // In the base frame; the joints must close the gap.
            error.head<3>() = oMf.translation() - oMdes.translation();
        }
        else
        {
            error.head<3>() =
                -(oMf.rotation() * pinocchio::log3(oMf.rotation().transpose() *
                                                   oMdes.rotation()));
        }
        if (error.head(count).norm() < IK_TOLERANCE)
        {
            return write();
        }

        // Pinocchio fills only the columns of the joints that carry the
        // frame: the others must be zero (a frame on link3 does not move
        // with joint4).
        work.jacobian.setZero();
        if (p_goal == IkGoal::Whole)
        {
            pinocchio::computeFrameJacobian(
                model, work.data, q, frame, pinocchio::LOCAL, work.jacobian);
            pinocchio::Data::Matrix6 jlog;
            pinocchio::Jlog6(oMf.actInv(oMdes).inverse(), jlog);
            work.rows.noalias() = -jlog * work.jacobian;
        }
        else
        {
            // Base axes at the frame origin: the error above is in them.
            pinocchio::computeFrameJacobian(model,
                                            work.data,
                                            q,
                                            frame,
                                            pinocchio::LOCAL_WORLD_ALIGNED,
                                            work.jacobian);
            work.rows.topRows(3) = p_goal == IkGoal::Position
                                       ? work.jacobian.topRows(3)
                                       : work.jacobian.bottomRows(3);
        }
        auto const rows = work.rows.topRows(count);

        // Solve the target error using small joint adjustments, with damping to
        // keep the calculation stable. This works even when a part has fewer
        // than six movement directions. For example, the first arm link cannot
        // move freely along X. The alternative 6x6 calculation magnifies
        // unreachable errors by 1 / damping.
        work.jtj.noalias() = rows.transpose() * rows;
        work.jtj.diagonal().array() += IK_DAMPING;
        work.ldlt.compute(work.jtj);
        work.rhs.noalias() = rows.transpose() * error.head(count);
        work.velocity = work.ldlt.solve(work.rhs);
        work.velocity *= -1.0;
        if (!work.velocity.allFinite())
        {
            return false;
        }
        // A bounded step per iteration: far targets are approached, not jumped
        // to.
        double const norm = work.velocity.norm() * IK_STEP;
        if (norm > IK_MAX_JOINT_STEP)
        {
            work.velocity *= IK_MAX_JOINT_STEP / norm;
        }
        work.velocity *= IK_STEP;
        work.previous = q;
        pinocchio::integrate(model, work.previous, work.velocity, q);
        // MuJoCo enforces model joint limits. A target outside those limits
        // cannot be reached.
        q = q.cwiseMax(model.lowerPositionLimit)
                .cwiseMin(model.upperPositionLimit);
        // A part of the pose may be out of reach of few joints: they stop
        // at the closest point (least squares), which is the answer.
        if (p_goal != IkGoal::Whole && (q - work.previous).norm() < IK_STALL)
        {
            return write();
        }
    }

    if (p_goal != IkGoal::Whole && q.allFinite())
    {
        return write();
    }
    return false;
}

// -----------------------------------------------------------------------------
//! Matrix that relates small joint changes to movement of @p_frame at the
//! current @b q. Its axes follow the robot base. Rows describe linear movement
//! first, then rotation. This matrix is called the Jacobian.
static Eigen::MatrixXd alignedJacobian(pinocchio::Model const& p_model,
                                       Eigen::VectorXd const& p_q,
                                       pinocchio::FrameIndex p_frame)
{
    pinocchio::Data data(p_model);
    Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(6, p_model.nv);
    pinocchio::computeFrameJacobian(
        p_model, data, p_q, p_frame, pinocchio::LOCAL_WORLD_ALIGNED, jacobian);
    return jacobian;
}

// -----------------------------------------------------------------------------
std::vector<int> Kinematics::chainAxes(std::size_t p_frame) const
{
    // A joint above the frame always moves it: a revolute one turns it, a
    // prismatic one shifts it. A joint elsewhere gives a zero column.
    Eigen::MatrixXd const jacobian = alignedJacobian(
        m_impl->model, m_impl->q, static_cast<pinocchio::FrameIndex>(p_frame));
    std::vector<int> axes;
    for (Eigen::Index column = 0; column < jacobian.cols(); ++column)
    {
        if (jacobian.col(column).squaredNorm() > 0.0)
        {
            axes.push_back(static_cast<int>(column));
        }
    }
    return axes;
}

// -----------------------------------------------------------------------------
double Kinematics::manipulability(std::size_t p_frame,
                                  std::span<double const> p_q) const
{
    Eigen::VectorXd const q = Eigen::Map<Eigen::VectorXd const>(
        p_q.data(), static_cast<Eigen::Index>(p_q.size()));
    Eigen::MatrixXd const jacobian = alignedJacobian(
        m_impl->model, q, static_cast<pinocchio::FrameIndex>(p_frame));
    // The axes of the chain: the columns of the joints of the robot that
    // move the link. A floating base (a free or planar root of the model)
    // always moves it: its columns would hide a singular arm.
    pinocchio::Model const& model = m_impl->model;
    std::vector<Eigen::Index> columns;
    for (pinocchio::JointIndex joint = 1; joint < model.joints.size(); ++joint)
    {
        std::string const kind = model.joints[joint].shortname();
        if (kind.find("FreeFlyer") != std::string::npos ||
            kind.find("Planar") != std::string::npos)
        {
            continue;
        }
        for (int k = 0; k < model.joints[joint].nv(); ++k)
        {
            Eigen::Index const column = model.joints[joint].idx_v() + k;
            if (jacobian.col(column).squaredNorm() > 0.0)
            {
                columns.push_back(column);
            }
        }
    }
    auto const axes =
        std::min<Eigen::Index>(static_cast<Eigen::Index>(columns.size()), 6);
    if (axes == 0)
    {
        return 0.0;
    }
    Eigen::MatrixXd arm(6, static_cast<Eigen::Index>(columns.size()));
    for (std::size_t i = 0; i < columns.size(); ++i)
    {
        arm.col(static_cast<Eigen::Index>(i)) = jacobian.col(columns[i]);
    }
    Eigen::JacobiSVD<Eigen::MatrixXd> const svd(arm);
    double product = 1.0;
    for (Eigen::Index i = 0; i < axes; ++i)
    {
        product *= svd.singularValues()(i);
    }
    return product;
}

// -----------------------------------------------------------------------------
//! Share of the unit direction @p_axis that the columns of @p_rows
//! produce: 1 when it lies in their span, 0 when no joint helps.
static double producedShare(Eigen::MatrixXd const& p_rows, Eigen::Index p_axis)
{
    Eigen::JacobiSVD<Eigen::MatrixXd> const svd(p_rows, Eigen::ComputeThinU);
    Eigen::VectorXd const& values = svd.singularValues();
    double share = 0.0;
    for (Eigen::Index i = 0; i < values.size(); ++i)
    {
        if (values(i) > JACOBIAN_RANK_TOLERANCE)
        {
            double const along = svd.matrixU()(p_axis, i);
            share += along * along;
        }
    }
    return std::sqrt(share);
}

// -----------------------------------------------------------------------------
std::array<bool, 6> Kinematics::movableAxes(std::size_t p_frame,
                                            IkGoal p_goal) const
{
    Eigen::MatrixXd const jacobian = alignedJacobian(
        m_impl->model, m_impl->q, static_cast<pinocchio::FrameIndex>(p_frame));
    std::array<bool, 6> movable{};
    if (jacobian.cols() == 0)
    {
        return movable;
    }
    for (Eigen::Index axis = 0; axis < 6; ++axis)
    {
        double share = 0.0;
        if (p_goal == IkGoal::Whole)
        {
            share = producedShare(jacobian, axis);
        }
        else
        {
            // A translation frees the orientation, a rotation the position.
            Eigen::Index const first = axis < 3 ? 0 : 3;
            share = producedShare(jacobian.middleRows(first, 3), axis - first);
        }
        movable[static_cast<std::size_t>(axis)] = share > MOVABLE_SHARE;
    }
    return movable;
}

} // namespace robotik
