/**
 * @file Robot.cpp
 * @brief Robot class implementation (extends Hierarchy).
 *
 * Copyright (c) 2025 Quentin Quadrat <lecrapouille@gmail.com>
 * distributed under MIT License
 * @see https://github.com/Lecrapouille/Robotik
 */

#include "Robotik/Core/Robot.hpp"
#include "Robotik/Core/Conversions.hpp"

#include <algorithm>
#include <functional>

namespace robotik
{

// ----------------------------------------------------------------------------
std::vector<double> Robot::jointPositions() const
{
    std::vector<double> values;
    values.reserve(joints().size());

    for (const auto& joint_ref : joints())
    {
        values.push_back(joint_ref.get().position());
    }

    return values;
}

// ----------------------------------------------------------------------------
bool Robot::setJointValues(std::vector<double> const& p_values)
{
    if (p_values.size() != joints().size())
    {
        return false;
    }

    // Set all joint values
    auto& joint_refs =
        const_cast<std::vector<std::reference_wrapper<Joint>>&>(joints());
    for (size_t i = 0; i < joint_refs.size(); ++i)
    {
        joint_refs[i].get().position(p_values[i]);
    }

    return true;
}

// ----------------------------------------------------------------------------
void Robot::setNeutralPosition()
{
    std::vector<double> neutral_joints(joints().size(), 0.0);
    setJointValues(neutral_joints);
}

// ----------------------------------------------------------------------------
Pose Robot::calculatePoseError(Pose const& p_target_pose,
                               Pose const& p_current_pose) const
{
    Pose error;

    // Position error is straightforward
    error.head<3>() = p_target_pose.head<3>() - p_current_pose.head<3>();

    // Orientation error: convert to rotation matrices for proper subtraction
    Eigen::Vector3d target_euler = p_target_pose.tail<3>();
    Eigen::Vector3d current_euler = p_current_pose.tail<3>();

    Eigen::Matrix3d target_rot = utils::eulerToRotation(
        target_euler(0), target_euler(1), target_euler(2));
    Eigen::Matrix3d current_rot = utils::eulerToRotation(
        current_euler(0), current_euler(1), current_euler(2));

    // Compute rotation error: R_error = R_target * R_current^T
    Eigen::Matrix3d error_rot = target_rot * current_rot.transpose();

    // Convert back to Euler angles
    Eigen::Vector3d error_euler = utils::rotationToEuler(error_rot);
    error.tail<3>() = error_euler;

    return error;
}

// ----------------------------------------------------------------------------
Jacobian Robot::jacobian(hierarchy::Node const& p_end_effector) const
{
    const size_t num_joints = joints().size();
    Jacobian J(6, num_joints);

    // Position of the end effector
    Transform end_effector_transform = p_end_effector.worldTransform();
    Eigen::Vector3d end_pos = end_effector_transform.block<3, 1>(0, 3);

    for (size_t i = 0; i < num_joints; ++i)
    {
        Joint const& joint = joints()[i].get();

        // Transformation of the joint in the global space
        Transform joint_transform = joint.worldTransform();

        // Position of the joint
        Eigen::Vector3d joint_pos = joint_transform.block<3, 1>(0, 3);

        // Orientation of the joint axis in the global space
        Eigen::Vector3d joint_axis =
            joint_transform.block<3, 3>(0, 0) * joint.axis();

        if ((joint.type() == Joint::Type::REVOLUTE) ||
            (joint.type() == Joint::Type::CONTINUOUS))
        {
            // Contribution to linear velocity: cross(axis, (end - joint))
            Eigen::Vector3d r = end_pos - joint_pos;
            Eigen::Vector3d v = joint_axis.cross(r);

            // Fill the Jacobian
            J.block<3, 1>(0, i) = v;
            J.block<3, 1>(3, i) = joint_axis;
        }
        else if (joint.type() == Joint::Type::PRISMATIC)
        {
            // Contribution to linear velocity: axis
            J.block<3, 1>(0, i) = joint_axis;
            J.block<3, 1>(3, i) = Eigen::Vector3d::Zero();
        }
    }

    return J;
}

} // namespace robotik
