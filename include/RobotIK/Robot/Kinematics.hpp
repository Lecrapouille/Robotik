// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file Kinematics.hpp
/// The geometry of one robot: where each link is for given joint angles
/// (kinematics), and which joint angles put a link at a wanted pose (inverse
/// kinematics, IK).
///
/// It uses the Pinocchio library and knows nothing of physics: it gives the
/// same answer in simulation and on a real robot. It is not a
/// @ref robotik::RobotBackend: it moves nothing, it computes. Every robot
/// owns one, on its measured joints (@ref robotik::Robot::getKinematics).
///
/// @par Contract
/// - Promises: frame poses are in the robot base frame, after
///   @c updateKinematics.
/// - Expects: a URDF file that Pinocchio can read.
/// - Errors: a file it cannot read throws @c std::runtime_error at
///   construction; an unknown frame name throws @c std::invalid_argument.
#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Hal/ToolMount.hpp"

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
/// What an IK solve places. A link with fewer than six joints above it
/// cannot reach a whole pose, but may still reach a position (its
/// orientation then follows) or an orientation (its position follows).
// ****************************************************************************
enum class IkGoal : std::uint8_t
{
    Whole,       ///< Position and orientation.
    Position,    ///< Position only; the orientation is free.
    Orientation, ///< Orientation only; the position is free.
};
// A part goal out of reach gives the closest reachable one (least
// squares), not a failure: check the direction first (movableAxes).

// ****************************************************************************
/// Analytical kinematics backend built on Pinocchio.
///
/// A <em>backend</em> is a thin adapter around an external library that owns
/// one URDF instance and exposes a stable API for the rest of the stack.
/// @ref Robot owns this class for FK and IK; time stepping is done by a
/// @ref RobotBackend such as @ref MujocoBackend.
///
/// Pinocchio builds a rigid-body model from URDF and runs fast analytical
/// kinematics (no contact simulation). This wrapper hides @c pinocchio::Model
/// and @c pinocchio::Data and maps RobotIK joint and link names to Pinocchio
/// indices.
///
/// @par Pinocchio configuration (see also method names below)
/// @li @b q — generalized coordinates (@c model.nq scalars). Revolute and
///     prismatic joints use one entry each (rad or m); floating bases and
///     spherical joints use several consecutive entries. Stored internally and
///     exposed via @ref configuration.
/// @li @b v — generalized velocities (@c model.nv scalars), aligned with
///     velocity degrees of freedom. Updated through @ref velocity; used when
///     differential kinematics or IK Jacobians are needed.
/// @li @b nq / @b nv — sizes of @b q and @b v (@ref nq, @ref nv). They differ
///     when the model uses quaternions or other redundant position parameters.
/// @li @b FK — forward kinematics: @ref updateKinematics propagates @b q to
///     every frame placement; @ref requireFramePose reads one link pose in the base
///     frame.
/// @li @b IK — inverse kinematics: @ref solveIK iterates damped least squares
///     on the frame Jacobian toward a @ref Pose target.
///
/// @par Example
/// @code
/// robotik::Kinematics kin("arm.urdf");
/// std::ranges::copy(seed_q, kin.configuration().begin());
/// kin.updateKinematics();
/// robotik::Pose tcp = kin.requireFramePose("link6");
/// if (auto q = kin.solveIK("link6", target_pose, kin.configuration()))
///     applyJointTargets(*q);
/// @endcode
// ****************************************************************************
class Kinematics
{
public:

    Kinematics(Kinematics const&) = delete;
    Kinematics& operator=(Kinematics const&) = delete;

    // -------------------------------------------------------------------------
    /// Builds the Pinocchio model from URDF.
    /// @param p_urdf Path to URDF file.
    /// @param p_tool Tool mounted on the robot, or none: adds the frame
    ///   @c tcp of the tool on the flange.
    /// @throws std::runtime_error if Pinocchio cannot parse the file.
    // -------------------------------------------------------------------------
    explicit Kinematics(std::filesystem::path const& p_urdf,
                        ToolMount const& p_tool = {});

    // -------------------------------------------------------------------------
    /// Releases model and data.
    // -------------------------------------------------------------------------
    ~Kinematics();

    // -------------------------------------------------------------------------
    /// Runs forward kinematics and updates frame placements. Call it after
    /// changing @ref configuration and before @ref requireFramePose.
    // -------------------------------------------------------------------------
    void updateKinematics();

    // -------------------------------------------------------------------------
    /// Damped least-squares IK: moves @b q step by step until the frame
    /// reaches the target.
    /// @param p_frame Link or frame name (e.g. tool link).
    /// @param p_target Desired pose in the robot base frame.
    /// @param p_seed Initial @b q; if size mismatches @ref nq, internal @b q is
    ///   used.
    /// @return Joint vector on success, or empty if iteration did not converge.
    // -------------------------------------------------------------------------
    /// @param p_goal What to place: the whole pose, or a part of it (the
    ///   other part of @p_target is ignored). A part goal returns the
    ///   closest reachable one when the target is out of reach.
    [[nodiscard]] std::optional<std::vector<double>>
    solveIK(std::string const& p_frame,
            Pose const& p_target,
            std::span<double const> p_seed,
            IkGoal p_goal = IkGoal::Whole) const;

    // -------------------------------------------------------------------------
    /// Reads the pose of a frame after @ref updateKinematics.
    /// @param p_frame Link or operational frame name.
    /// @return The pose in the robot base frame.
    /// @throws std::invalid_argument if the frame is unknown.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose requireFramePose(std::string const& p_frame) const;

    // -------------------------------------------------------------------------
    /// Pose of a frame for a configuration, without changing the one of the
    /// model (forward kinematics on a copy of the data).
    /// @param p_frame Link or operational frame name.
    /// @param p_q Configuration, of size @ref nq.
    /// @return The pose in the robot base frame.
    /// @throws std::invalid_argument if the frame is unknown or @p_q has not
    ///   the size @ref nq.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose requireFramePose(std::string const& p_frame,
                                        std::span<double const> p_q) const;

    // -------------------------------------------------------------------------
    /// Same as @ref requireFramePose, with no search by
    /// name.
    /// @param p_frame Frame index from @ref frameId.
    /// @return The pose in the robot base frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose framePose(std::size_t p_frame) const;

    // -------------------------------------------------------------------------
    /// Directions in which a frame can move now, from the current @b q: a
    /// direction is movable when its joints can produce it (it lies in the
    /// span of the frame Jacobian). Axes of the base frame, about the frame
    /// origin: X, Y, Z translations then X, Y, Z rotations.
    /// @param p_frame Link or frame name.
    /// @param p_goal @c Whole: a move keeps the rest of the pose (a
    ///   translation keeps the orientation). @c Position or @c Orientation:
    ///   a translation frees the orientation, a rotation frees the position.
    /// @return One flag per axis.
    /// @throws std::invalid_argument for an unknown frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::array<bool, 6>
    requireMovableAxes(std::string const& p_frame, IkGoal p_goal) const;

    // -------------------------------------------------------------------------
    /// Degrees of freedom of the joints between the base and a frame: six
    /// or more can place its whole pose, none cannot move it.
    /// @param p_frame Link or frame name.
    /// @return The count; 0 for the base and the links fixed to it.
    /// @throws std::invalid_argument for an unknown frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t
    requireChainDofs(std::string const& p_frame) const;

    // -------------------------------------------------------------------------
    /// @return Names of the link frames, in model order (the root excluded).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<std::string> linkFrames() const;

    // -------------------------------------------------------------------------
    /// @param p_name Joint name from the URDF.
    /// @return True if @p_name is a Pinocchio joint in the model.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasJoint(std::string const& p_name) const;

    // -------------------------------------------------------------------------
    /// @param p_name Frame name.
    /// @return True if @p_name is a frame (link) in the model.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasFrame(std::string const& p_name) const;

    // -------------------------------------------------------------------------
    /// @param p_name Joint name.
    /// @return First index in @b q for the joint, or -1.
    // -------------------------------------------------------------------------
    [[nodiscard]] int qIndex(std::string const& p_name) const;

    // -------------------------------------------------------------------------
    /// @param p_name Joint name.
    /// @return First index in @b v for the joint, or -1.
    // -------------------------------------------------------------------------
    [[nodiscard]] int vIndex(std::string const& p_name) const;

    // -------------------------------------------------------------------------
    /// @param p_name Joint name.
    /// @return Pinocchio joint id.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t jointId(std::string const& p_name) const;

    // -------------------------------------------------------------------------
    /// @param p_name Frame name.
    /// @return Pinocchio frame index.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t frameId(std::string const& p_name) const;

    // -------------------------------------------------------------------------
    /// Internal @b q, written in place before @ref updateKinematics.
    /// @return The @ref nq entries.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<double> configuration();

    /// @copydoc configuration()
    [[nodiscard]] std::span<double const> configuration() const;

    // -------------------------------------------------------------------------
    /// Internal @b v.
    /// @return The @ref nv entries.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<double> velocity();

    /// @copydoc velocity()
    [[nodiscard]] std::span<double const> velocity() const;

    // -------------------------------------------------------------------------
    /// @return Number of generalized coordinates (@c model.nq).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t nq() const;

    // -------------------------------------------------------------------------
    /// @return Number of velocity DoFs (@c model.nv).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t nv() const;

private:

    /// Pinocchio model, data, and configuration buffers.
    struct Impl;
    /// Heap-allocated implementation (PIMPL).
    std::unique_ptr<Impl> m_impl;
};

} // namespace robotik
