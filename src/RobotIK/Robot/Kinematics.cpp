// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Kinematics.hpp"

// Pinocchio's joint variant has more alternatives than Boost.MPL's default
// list. These have to be set before any Boost header.
#ifndef BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS
#    define BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS
#endif
#ifndef BOOST_MPL_LIMIT_LIST_SIZE
#    define BOOST_MPL_LIMIT_LIST_SIZE 30
#endif
#ifndef BOOST_MPL_LIMIT_VECTOR_SIZE
#    define BOOST_MPL_LIMIT_VECTOR_SIZE 30
#endif
#ifndef BOOST_VARIANT_LIMIT_TYPES
#    define BOOST_VARIANT_LIMIT_TYPES 30
#endif

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial.hpp>

#include <Eigen/Core>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#define IK_MAX_ITERATIONS 500
#define IK_STEP 0.5
#define IK_DAMPING 1e-4
#define IK_TOLERANCE 1e-4
//! Largest joint move of one iteration (rad or m, norm over the joints).
#define IK_MAX_JOINT_STEP 0.2
//! Joint change of one iteration under which a part goal has stopped at its
//! closest point.
#define IK_STALL 1e-9
//! Treat a movement direction as unavailable below this sensitivity threshold.
//! The calculation uses a matrix called the Jacobian, in metres or radians per
//! joint unit.
#define JACOBIAN_RANK_TOLERANCE 1e-3
//! A direction is movable when the joints produce at least this share of it.
#define MOVABLE_SHARE 0.9

namespace robotik
{

struct Kinematics::Impl
{
    pinocchio::Model model;
    std::unique_ptr<pinocchio::Data> data;
    Eigen::VectorXd q;
    Eigen::VectorXd v;
};

// -----------------------------------------------------------------------------
static std::vector<double> toVector(Eigen::VectorXd const& p_value)
{
    return { p_value.data(), p_value.data() + p_value.size() };
}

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
    : m_impl(std::make_unique<Impl>())
{
    pinocchio::urdf::buildModel(p_urdf.string(), m_impl->model);
    if (hasTool(p_tool))
    {
        if (!m_impl->model.existFrame(p_tool.flange))
        {
            throw std::runtime_error("Robot '" + p_urdf.string() +
                                     "' has no frame " + p_tool.flange);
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
    m_impl->data = std::make_unique<pinocchio::Data>(m_impl->model);
    m_impl->q = pinocchio::neutral(m_impl->model);
    m_impl->v = Eigen::VectorXd::Zero(m_impl->model.nv);
    updateKinematics();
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
std::span<double> Kinematics::getConfiguration()
{
    return { m_impl->q.data(), static_cast<std::size_t>(m_impl->q.size()) };
}

// -----------------------------------------------------------------------------
std::span<double const> Kinematics::getConfiguration() const
{
    return { m_impl->q.data(), static_cast<std::size_t>(m_impl->q.size()) };
}

// -----------------------------------------------------------------------------
std::span<double> Kinematics::getVelocity()
{
    return { m_impl->v.data(), static_cast<std::size_t>(m_impl->v.size()) };
}

// -----------------------------------------------------------------------------
std::span<double const> Kinematics::getVelocity() const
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
std::size_t Kinematics::getJointId(std::string const& p_name) const
{
    return static_cast<std::size_t>(m_impl->model.getJointId(p_name));
}

// -----------------------------------------------------------------------------
int Kinematics::getQIndex(std::string const& p_name) const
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
int Kinematics::getVIndex(std::string const& p_name) const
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
std::vector<std::string> Kinematics::getLinkFrames() const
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
std::size_t Kinematics::getFrameId(std::string const& p_name) const
{
    return static_cast<std::size_t>(m_impl->model.getFrameId(p_name));
}

// -----------------------------------------------------------------------------
Pose Kinematics::requireFramePose(std::string const& p_frame) const
{
    if (!hasFrame(p_frame))
    {
        throw std::invalid_argument("Unknown Pinocchio frame: " + p_frame);
    }
    return getFramePose(
        static_cast<std::size_t>(m_impl->model.getFrameId(p_frame)));
}

// -----------------------------------------------------------------------------
Pose Kinematics::requireFramePose(std::string const& p_frame,
                                  std::span<double const> p_q) const
{
    if (!hasFrame(p_frame))
    {
        throw std::invalid_argument("Unknown Pinocchio frame: " + p_frame);
    }
    if (p_q.size() != countQ())
    {
        throw std::invalid_argument(
            "configuration of size " + std::to_string(p_q.size()) +
            ", the model has " + std::to_string(countQ()));
    }
    Eigen::VectorXd const q = Eigen::Map<Eigen::VectorXd const>(
        p_q.data(), static_cast<Eigen::Index>(p_q.size()));
    pinocchio::Data data(m_impl->model);
    pinocchio::forwardKinematics(m_impl->model, data, q);
    pinocchio::updateFramePlacements(m_impl->model, data);
    pinocchio::SE3 const& placement =
        data.oMf[m_impl->model.getFrameId(p_frame)];
    Eigen::Quaterniond const rotation(placement.rotation());
    return Pose{ { placement.translation().x(),
                   placement.translation().y(),
                   placement.translation().z() },
                 { rotation.w(), rotation.x(), rotation.y(), rotation.z() } };
}

// -----------------------------------------------------------------------------
Pose Kinematics::getFramePose(std::size_t p_frame) const
{
    pinocchio::SE3 const& placement = m_impl->data->oMf[p_frame];
    Eigen::Quaterniond const rotation(placement.rotation());
    return Pose{ { placement.translation().x(),
                   placement.translation().y(),
                   placement.translation().z() },
                 { rotation.w(), rotation.x(), rotation.y(), rotation.z() } };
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

    Eigen::VectorXd q = m_impl->q;
    if (p_seed.size() == countQ())
    {
        q = Eigen::Map<Eigen::VectorXd const>(
            p_seed.data(), static_cast<Eigen::Index>(p_seed.size()));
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

    auto const frame = m_impl->model.getFrameId(p_frame);
    pinocchio::Data data(m_impl->model);
    // Pinocchio fills only the columns of the joints that carry the frame:
    // the others must be zero (a frame on link3 does not move with joint4).
    Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(6, m_impl->model.nv);

    Eigen::VectorXd error;
    Eigen::MatrixXd rows;
    for (int iteration = 0; iteration < IK_MAX_ITERATIONS; ++iteration)
    {
        pinocchio::forwardKinematics(m_impl->model, data, q);
        pinocchio::updateFramePlacements(m_impl->model, data);
        pinocchio::SE3 const& oMf = data.oMf[frame];

        if (p_goal == IkGoal::Whole)
        {
            pinocchio::SE3 const iMd = oMf.actInv(oMdes);
            error = pinocchio::log6(iMd).toVector();
        }
        else if (p_goal == IkGoal::Position)
        {
            // In the base frame; the joints must close the gap.
            error = oMf.translation() - oMdes.translation();
        }
        else
        {
            error =
                -(oMf.rotation() * pinocchio::log3(oMf.rotation().transpose() *
                                                   oMdes.rotation()));
        }
        if (error.norm() < IK_TOLERANCE)
        {
            return toVector(q);
        }

        if (p_goal == IkGoal::Whole)
        {
            pinocchio::computeFrameJacobian(
                m_impl->model, data, q, frame, pinocchio::LOCAL, jacobian);
            pinocchio::Data::Matrix6 jlog;
            pinocchio::Jlog6(oMf.actInv(oMdes).inverse(), jlog);
            jacobian = -jlog * jacobian;
            rows = jacobian;
        }
        else
        {
            // Base axes at the frame origin: the error above is in them.
            pinocchio::computeFrameJacobian(m_impl->model,
                                            data,
                                            q,
                                            frame,
                                            pinocchio::LOCAL_WORLD_ALIGNED,
                                            jacobian);
            rows = p_goal == IkGoal::Position ? jacobian.topRows(3)
                                              : jacobian.bottomRows(3);
        }

        // Solve the target error using small joint adjustments, with damping to
        // keep the calculation stable. This works even when a part has fewer
        // than six movement directions. For example, the first arm link cannot
        // move freely along X. The alternative 6x6 calculation magnifies
        // unreachable errors by 1 / damping.
        Eigen::MatrixXd jtj = rows.transpose() * rows;
        jtj.diagonal().array() += IK_DAMPING;
        Eigen::VectorXd velocity = -jtj.ldlt().solve(rows.transpose() * error);
        if (!velocity.allFinite())
        {
            return std::nullopt;
        }
        // A bounded step per iteration: far targets are approached, not jumped
        // to.
        double const norm = velocity.norm() * IK_STEP;
        if (norm > IK_MAX_JOINT_STEP)
        {
            velocity *= IK_MAX_JOINT_STEP / norm;
        }
        Eigen::VectorXd const previous = q;
        q = pinocchio::integrate(m_impl->model, q, velocity * IK_STEP);
        // MuJoCo enforces model joint limits. A target outside those limits
        // cannot be reached.
        q = q.cwiseMax(m_impl->model.lowerPositionLimit)
                .cwiseMin(m_impl->model.upperPositionLimit);
        // A part of the pose may be out of reach of few joints: they stop
        // at the closest point (least squares), which is the answer.
        if (p_goal != IkGoal::Whole && (q - previous).norm() < IK_STALL)
        {
            return toVector(q);
        }
    }

    if (p_goal != IkGoal::Whole && q.allFinite())
    {
        return toVector(q);
    }
    return std::nullopt;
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
std::size_t Kinematics::requireChainDofs(std::string const& p_frame) const
{
    return requireChainAxes(p_frame).size();
}

// -----------------------------------------------------------------------------
std::vector<int> Kinematics::requireChainAxes(std::string const& p_frame) const
{
    if (!hasFrame(p_frame))
    {
        throw std::invalid_argument("Unknown Pinocchio frame: " + p_frame);
    }
    // A joint above the frame always moves it: a revolute one turns it, a
    // prismatic one shifts it. A joint elsewhere gives a zero column.
    Eigen::MatrixXd const jacobian = alignedJacobian(
        m_impl->model, m_impl->q, m_impl->model.getFrameId(p_frame));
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
double Kinematics::requireManipulability(std::string const& p_frame,
                                         std::span<double const> p_q) const
{
    if (!hasFrame(p_frame))
    {
        throw std::invalid_argument("Unknown Pinocchio frame: " + p_frame);
    }
    if (p_q.size() != countQ())
    {
        throw std::invalid_argument(
            "configuration of size " + std::to_string(p_q.size()) +
            ", the model has " + std::to_string(countQ()));
    }
    Eigen::VectorXd const q = Eigen::Map<Eigen::VectorXd const>(
        p_q.data(), static_cast<Eigen::Index>(p_q.size()));
    Eigen::MatrixXd const jacobian =
        alignedJacobian(m_impl->model, q, m_impl->model.getFrameId(p_frame));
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
std::array<bool, 6> Kinematics::requireMovableAxes(std::string const& p_frame,
                                                   IkGoal p_goal) const
{
    if (!hasFrame(p_frame))
    {
        throw std::invalid_argument("Unknown Pinocchio frame: " + p_frame);
    }
    Eigen::MatrixXd const jacobian = alignedJacobian(
        m_impl->model, m_impl->q, m_impl->model.getFrameId(p_frame));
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
