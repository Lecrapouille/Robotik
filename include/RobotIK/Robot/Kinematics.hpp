// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Kinematics.hpp
//! Calculates where each part of a robot is. It also finds the joint positions
//! needed to put a part at a chosen position and direction. This calculation is
//! called inverse kinematics, or IK.
//!
//! It uses the Pinocchio library and knows nothing of physics: it gives the
//! same answer in simulation and on a real robot. It is not a
//! @ref robotik::RobotBackend: it moves nothing, it computes. Every robot
//! owns one, on its measured joints (@ref robotik::Robot::kinematics).
//!
//! @par Contract
//! - Promises: frame poses are in the robot base frame, after
//!   @c updateKinematics.
//! - Expects: a URDF file that Pinocchio can read.
//! - Errors: a file it cannot read throws @c std::runtime_error at
//!   construction; an unknown frame name throws @c std::invalid_argument.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Raise.hpp"
#include "RobotIK/Hal/JointTypes.hpp"
#include "RobotIK/Hal/ToolMount.hpp"
#include "RobotIK/Robot/Urdf.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! What an IK solve places. A link with fewer than six joints above it
//! cannot reach a whole pose, but may still reach a position (its
//! orientation then follows) or an orientation (its position follows).
// ****************************************************************************
enum class IkGoal : std::uint8_t
{
    Whole,       //!< Position and orientation.
    Position,    //!< Position only; the orientation is free.
    Orientation, //!< Orientation only; the position is free.
};
// A part goal out of reach gives the closest reachable one (least
// squares), not a failure: check the direction first (requireMovableAxes).

// ****************************************************************************
//! Calculates the geometry of one robot from its model file, using Pinocchio.
//!
//! A skill can ask where its tool is from the measured joint positions. This is
//! forward kinematics, or FK. It can also ask which joint positions reach a
//! chosen target. This is inverse kinematics, or IK. These calculations use
//! geometry only. They neither move the robot nor advance time; a @ref
//! RobotBackend does that.
//!
//! Pinocchio stores the robot model and calculations privately. This class
//! matches joint and part names from the model file to Pinocchio numbers. The
//! API uses these terms:
//! @li @b q: joint positions, read and written through @ref configuration. A
//! turning or sliding joint uses one value. A freely moving base or ball joint
//! uses several.
//! @li @b v: joint speeds. Position and speed arrays can have different sizes.
//! For example, a freely moving base uses four numbers for rotation, called a
//! quaternion, but three for turning speed.
//! @li @b FK: @ref updateKinematics calculates part positions from q. @ref
//! requireFramePose reads one result.
//! @li @b IK: @ref solveIK makes small joint changes until the selected part
//! reaches its target. The solver uses a damped least-squares calculation to
//! keep the adjustments stable. Its memory is reserved with the model: the
//! version with a frame index and an output span allocates nothing, for the
//! control cycle.
//!
//! Limits: no contact, no mass, no collision; the robot owns one instance on
//! its measured joints (@ref Robot::kinematics).
//!
//! @code
//! robotik::Kinematics kin("arm.urdf");
//! std::ranges::copy(seed_q, kin.configuration().begin());
//! kin.updateKinematics();
//! robotik::Pose tcp = kin.requireFramePose("link6");
//! if (auto q = kin.solveIK("link6", target_pose, kin.configuration()))
//!     applyJointTargets(*q);
//! @endcode
// ****************************************************************************
class Kinematics: private compages::NotCopiable
{
    // It calculates in its own thread: it needs a model whose memory nobody
    // else uses.
    friend class LinePlanner;
    // It knows the place of its joints in the model.
    friend class Robot;

public:

    // -------------------------------------------------------------------------
    //! Builds the Pinocchio model from a URDF.
    //! @param p_urdf The model of the robot (@ref loadUrdf reads a file).
    //! @param p_tool Tool mounted on the robot, or none: adds the frame
    //!   @c tcp of the tool on the flange.
    //! @throws std::runtime_error if Pinocchio cannot read the model.
    // -------------------------------------------------------------------------
    explicit Kinematics(Urdf const& p_urdf, ToolMount const& p_tool = {});

    //! Same, for a URDF file.
    explicit Kinematics(std::filesystem::path const& p_urdf,
                        ToolMount const& p_tool = {});

    // -------------------------------------------------------------------------
    //! Releases the model and its data.
    // -------------------------------------------------------------------------
    ~Kinematics();

    // -------------------------------------------------------------------------
    //! Computes where every link is for the current @b q (forward
    //! kinematics). Call it after a change of @ref configuration and
    //! before @ref requireFramePose: the poses are not updated alone.
    // -------------------------------------------------------------------------
    void updateKinematics();

    // -------------------------------------------------------------------------
    //! Finds the joint values that put a link at a pose (inverse
    //! kinematics): moves @b q step by step from @p_seed. The model keeps
    //! its own @b q.
    //! @param p_frame Link or frame name (for example the tool link).
    //! @param p_target Pose wanted, in the robot base frame.
    //! @param p_seed Start of the search; when its size is not
    //!   @ref countQ, the search starts from the current @b q.
    //! @param p_goal What to place: the whole pose, or a part of it (the
    //!   other part of @p_target is not used). A part goal out of reach
    //!   gives the closest reachable one, not a failure.
    //! @return The joint values (@ref countQ numbers), or nothing if the
    //!   search did not converge (a pose out of reach).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<std::vector<double>>
    solveIK(std::string const& p_frame,
            Pose const& p_target,
            std::span<double const> p_seed,
            IkGoal p_goal = IkGoal::Whole) const;

    // -------------------------------------------------------------------------
    //! Same search as the other @ref solveIK, for the control cycle: the
    //! link is a handle found once, the answer goes into memory of the
    //! caller, and the search allocates nothing (its memory is reserved
    //! with the model). One search at a time per instance: the memory is
    //! shared by the searches of this model.
    //!
    //! @code
    //! std::size_t const tool = kinematics.frameId("tool0"); // once
    //! std::vector<double> q(kinematics.countQ());              // once
    //! // at each step:
    //! if (kinematics.solveIK(tool, target, kinematics.configuration(), q))
    //!     ...
    //! @endcode
    //!
    //! @param p_frame Frame index from @ref frameId.
    //! @param p_target Pose wanted, in the robot base frame.
    //! @param p_seed Start of the search; when its size is not
    //!   @ref countQ, the search starts from the current @b q.
    //! @param[out] p_solution @ref countQ numbers: the joint values when the
    //!   search succeeds, unchanged otherwise.
    //! @param p_goal What to place (see the other @ref solveIK).
    //! @return False when the search did not converge, the frame index is
    //!   unknown or @p p_solution has not @ref countQ numbers.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool solveIK(std::size_t p_frame,
                               Pose const& p_target,
                               std::span<double const> p_seed,
                               std::span<double> p_solution,
                               IkGoal p_goal = IkGoal::Whole) const;

    // -------------------------------------------------------------------------
    //! Reads where a link is, as computed by the last @ref updateKinematics.
    //! @param p_frame Link or frame name.
    //! @return The pose in the robot base frame.
    //! @throws std::invalid_argument if the frame is unknown.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose requireFramePose(std::string const& p_frame) const
    {
        return framePose(requireFrame(p_frame));
    }

    // -------------------------------------------------------------------------
    //! Computes where a link would be for other joint values, without
    //! changing the @b q of the model (forward kinematics on a copy of the
    //! data).
    //! @param p_frame Link or frame name.
    //! @param p_q Joint values, @ref countQ numbers.
    //! @return The pose in the robot base frame.
    //! @throws std::invalid_argument if the frame is unknown or @p_q has not
    //!   @ref countQ numbers.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose requireFramePose(std::string const& p_frame,
                                        std::span<double const> p_q) const
    {
        std::size_t const frame = requireFrame(p_frame);
        requireSize(p_q);
        return framePose(frame, p_q);
    }

    // -------------------------------------------------------------------------
    //! Same as the other @ref requireFramePose, with a frame index.
    //! @param p_frame Frame index from @ref frameId.
    //! Allocates nothing: it uses the memory of the IK search, so one call at a
    //! time per instance.
    //! @param p_q Joint values: exactly @ref countQ numbers (not checked).
    //! @return The pose in the robot base frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose framePose(std::size_t p_frame,
                                 std::span<double const> p_q) const;

    // -------------------------------------------------------------------------
    //! Where a link is for the joint values @p p_q, and how it moves with
    //! each joint (its Jacobian), for a controller of the cycle: allocates
    //! nothing (the memory of the IK search, one call at a time per
    //! instance).
    //! @param p_frame Frame index from @ref frameId.
    //! @param p_q Joint values: exactly @ref countQ numbers (not checked).
    //! @param[out] p_jacobian 6 x @ref countV numbers, row after row: the
    //!   speed of the link (linear X, Y, Z, then angular X, Y, Z, in the
    //!   robot base axes, at the link origin) per unit speed of each joint.
    //!   Left unchanged when it has not 6 x @ref countV numbers.
    //! @return The pose of the link in the robot base frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose frameJacobian(std::size_t p_frame,
                                     std::span<double const> p_q,
                                     std::span<double> p_jacobian) const;

    // -------------------------------------------------------------------------
    //! Same as @ref requireFramePose, with no search by name: for code that
    //! reads the same link at every step.
    //! @param p_frame Frame index from @ref frameId.
    //! @return The pose in the robot base frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose framePose(std::size_t p_frame) const;

    // -------------------------------------------------------------------------
    //! Return the directions in which this part can move from its current joint
    //! positions. A direction is available if a combination of joint movements
    //! can produce it. The teach pendant disables the other directions. The six
    //! entries use the robot base axes, measured at the part origin: movement
    //! along X, Y, Z, then rotation about X, Y, Z.
    //! @param p_frame Link or frame name.
    //! @param p_goal @c Whole: a move keeps the rest of the pose (a
    //!   translation keeps the orientation). @c Position or @c Orientation:
    //!   a translation frees the orientation, a rotation frees the position.
    //! @return One flag per axis.
    //! @throws std::invalid_argument for an unknown frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::array<bool, 6>
    requireMovableAxes(std::string const& p_frame, IkGoal p_goal) const
    {
        return movableAxes(requireFrame(p_frame), p_goal);
    }

    //! @ref requireMovableAxes with a frame index from @ref frameId.
    [[nodiscard]] std::array<bool, 6> movableAxes(std::size_t p_frame,
                                                  IkGoal p_goal) const;

    // -------------------------------------------------------------------------
    //! Counts the joint axes between the base and a link (its degrees of
    //! freedom): six or more can place its whole pose, none cannot move it.
    //! @param p_frame Link or frame name.
    //! @return The count; 0 for the base and the links fixed to it.
    //! @throws std::invalid_argument for an unknown frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t requireChainDofs(std::string const& p_frame) const
    {
        return requireChainAxes(p_frame).size();
    }

    // -------------------------------------------------------------------------
    //! Lists the joint axes between the base and a link: what moves it.
    //! @param p_frame Link or frame name.
    //! @return Indices in the velocity vector of the model (@c nv numbers),
    //!   ascending; empty for the base and the links fixed to it.
    //! @throws std::invalid_argument for an unknown frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<int>
    requireChainAxes(std::string const& p_frame) const
    {
        return chainAxes(requireFrame(p_frame));
    }

    //! @ref requireChainAxes with a frame index from @ref frameId.
    [[nodiscard]] std::vector<int> chainAxes(std::size_t p_frame) const;

    // -------------------------------------------------------------------------
    //! Tells how far the joints are from a singular posture (manipulability):
    //! the product of the singular values of the Jacobian of the link, one
    //! per axis its chain can move (six at most; a floating base of the
    //! model does not count). Near zero, the link has
    //! lost a direction (a wrist aligned): a small move of the link then
    //! needs a very fast joint. A straight line refuses such a posture.
    //! @param p_frame Link or frame name.
    //! @param p_q Joint values, @ref countQ numbers.
    //! @return Zero or more; the unit mixes metres and radians, so compare
    //!   it with a threshold for one robot.
    //! @throws std::invalid_argument for an unknown frame or a wrong size.
    // -------------------------------------------------------------------------
    [[nodiscard]] double
    requireManipulability(std::string const& p_frame,
                          std::span<double const> p_q) const
    {
        std::size_t const frame = requireFrame(p_frame);
        requireSize(p_q);
        return manipulability(frame, p_q);
    }

    //! @ref requireManipulability with a frame index from @ref frameId
    //! and exactly @ref countQ values (not checked).
    [[nodiscard]] double manipulability(std::size_t p_frame,
                                        std::span<double const> p_q) const;

    // -------------------------------------------------------------------------
    //! Finds a frame by a name written in the code.
    //! @param p_name Link or frame name.
    //! @return Its index, for the functions that take one.
    //! @throws std::invalid_argument if the model has no such frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t requireFrame(std::string const& p_name) const
    {
        if (!hasFrame(p_name))
        {
            raise<std::invalid_argument>("Unknown Pinocchio frame: " + p_name);
        }
        return frameId(p_name);
    }

    // -------------------------------------------------------------------------
    //! @param p_name Joint name from the URDF.
    //! @return True if the model has this joint (a fixed joint of the URDF
    //!   is not a joint of the model).
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasJoint(std::string const& p_name) const;

    // -------------------------------------------------------------------------
    //! @param p_name Frame name.
    //! @return True if the model has this link or frame: check a name read
    //!   from a file before a @c require call.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasFrame(std::string const& p_name) const;

    // -------------------------------------------------------------------------
    //! @return The joint values @b q, writable: write them, then call
    //!   @ref updateKinematics.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<double> configuration();

    // -------------------------------------------------------------------------
    //! @copydoc configuration()
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<double const> configuration() const;

    // -------------------------------------------------------------------------
    //! @return The joint speeds @b v (@ref countV numbers), writable.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<double> velocity();

    // -------------------------------------------------------------------------
    //! @copydoc velocity()
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<double const> velocity() const;

    // -------------------------------------------------------------------------
    //! @return The names of the links, in the order of the model (the root
    //!   excluded): the choices of a list in the interface.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<std::string> linkFrames() const;

    // -------------------------------------------------------------------------
    //! @param p_name Joint name.
    //! @return The index of the joint in @b q, or -1 when it is not a joint
    //!   of one value (unknown, free base, ball joint).
    // -------------------------------------------------------------------------
    [[nodiscard]] int qIndex(std::string const& p_name) const;

    // -------------------------------------------------------------------------
    //! @param p_name Joint name.
    //! @return The index of the joint in @b v, or -1 when it is not a joint
    //!   of one value.
    // -------------------------------------------------------------------------
    [[nodiscard]] int vIndex(std::string const& p_name) const;

    // -------------------------------------------------------------------------
    //! @param p_name Joint name; check it with @ref hasJoint first.
    //! @return The Pinocchio joint id (the number of joints of the model when
    //!   the name is unknown).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t jointId(std::string const& p_name) const;

    // -------------------------------------------------------------------------
    //! @param p_name Frame name; check it with @ref hasFrame first.
    //! @return The Pinocchio frame index, for @ref framePose (the number
    //!   of frames of the model when the name is unknown).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t frameId(std::string const& p_name) const;

    // -------------------------------------------------------------------------
    //! @return The number of joint values in @b q (@c model.nq of Pinocchio).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t countQ() const;

    // -------------------------------------------------------------------------
    //! @return The number of joint speeds in @b v (@c model.nv of Pinocchio).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t countV() const;

private:

    // -------------------------------------------------------------------------
    //! Raises unless @p_q has @ref countQ numbers.
    // -------------------------------------------------------------------------
    void requireSize(std::span<double const> p_q) const
    {
        if (p_q.size() != countQ())
        {
            raise<std::invalid_argument>(
                "configuration of size " + std::to_string(p_q.size()) +
                ", the model has " + std::to_string(countQ()));
        }
    }

    //! Pinocchio model, data, and configuration buffers.
    struct Impl;

    //! Takes a model that is complete, and reserves its memory.
    explicit Kinematics(std::unique_ptr<Impl> p_impl);

    // -------------------------------------------------------------------------
    //! Where a link would be with some joints elsewhere, the others where they
    //! are (@ref Robot::framePose).
    //! @param p_frame Frame index from @ref frameId.
    //! @param p_indices Place of each joint of the robot in @b q.
    //! @param p_ids The joints that are elsewhere.
    //! @param p_positions Their positions, in the same order.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose framePose(std::size_t p_frame,
                                 std::span<int const> p_indices,
                                 std::span<JointId const> p_ids,
                                 std::span<double const> p_positions) const;

    //! Makes the data and the memory of the searches for the model.
    void reserve();

    //! @return The same model at the same joint values, with its own memory.
    [[nodiscard]] std::unique_ptr<Kinematics> copy() const;

    //! Private model data stored separately from this public class.
    std::unique_ptr<Impl> m_impl;
};

} // namespace robotik
