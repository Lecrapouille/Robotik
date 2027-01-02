// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file LinePlanner.hpp
//! Calculates the straight lines of a robot in a thread of its own, while the
//! robot runs.
//!
//! A straight line needs the joint values at each millimetre. This takes much
//! longer than a control period. When the goal comes from a camera, nobody can
//! calculate the line before the run. Here the control loop asks for the line,
//! continues, and plays it when it is ready.
//!
//! @par Contract
//! - Promises: @ref robotik::LinePlanner::ask, @c poll and the two @c take
//!   functions never wait, lock nor allocate. The thread has its own copy of the
//!   model: it reads nothing of the robot that moves.
//! - Expects: one thread asks, the one of the control loop. The joint limits are
//!   final: the copy is made by the constructor.
//! - Errors: a line that cannot be done is a refusal, with the code of
//!   @ref robotik::planLinearMove.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/LatestValue.hpp"
#include "RobotIK/Common/PeriodicThread.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/Motion/Motion.hpp"
#include "RobotIK/Robot/Motion/MotionLimits.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace robotik
{

class Kinematics;
class MotionPlayer;
class Robot;

// ****************************************************************************
//! The lines of one robot, calculated in another thread (see the file comment).
//!
//! When: a skill uses @ref MoveLinearSkill, which asks by itself: the mission
//! gives one planner to each real robot (@c RobotContext::planner). Use this
//! class for a skill of your own. In a simulation, call @ref planLinearMove: a
//! thread gives a run that changes from one time to the next.
//!
//! How: one question at a time. @ref ask answers 0 while another line is
//! calculated: ask again at the next step. The robot must be at rest and wait.
//!
//! @code
//! robotik::LinePlanner planner(robot);    // before the loop
//! player.reserve(robot.joints().countJoints());
//! // At a step, the arm being at rest:
//! std::uint32_t ticket = planner.ask(robot.joints(), tool, goal, {});
//! // At each step after that:
//! if (planner.poll(ticket) == robotik::LinePlanner::Progress::READY)
//!     planner.takeLine(player);
//! @endcode
//!
//! Limits: straight lines only. A joint move (@ref JointMover) is short enough
//! for a step.
// ****************************************************************************
class LinePlanner: private compages::NotCopiable
{
public:

    //! Where a question is.
    enum class Progress : std::uint8_t
    {
        WAITING, //!< The thread has it.
        READY,   //!< Call @ref takeLine.
        REFUSED, //!< The line cannot be done: call @ref takeRefusal.
        NONE     //!< No such question, or a later one took its place.
    };

    //! Why a line cannot be done.
    struct Refusal
    {
        std::string code; //!< Short name, as @c no_ik_solution.
        std::string why;  //!< The same in words.
    };

    // -------------------------------------------------------------------------
    //! Copies the model of the robot and starts the thread.
    //! @param p_robot The robot, with its final joint limits. Not kept.
    //! @param p_on_start Called first in the thread, e.g. to give it a priority
    //!   below the one of the motors.
    // -------------------------------------------------------------------------
    explicit LinePlanner(Robot const& p_robot,
                         std::function<void()> p_on_start = {});

    //! Waits for the end of the line in progress, then ends the thread.
    ~LinePlanner();

    // -------------------------------------------------------------------------
    //! Asks for the line from where the joints are commanded now, at rest.
    //! @param p_joints Joints of the robot.
    //! @param p_frame Index of the link (@c Kinematics::frameId).
    //! @param p_goal Pose of the link at the end, in the robot base frame.
    //! @param p_limits Limits of the move; without joint values, those of the
    //!   robot (@ref limitsOf).
    //! @return A number for @ref poll, or 0 when another line is calculated.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint32_t ask(JointSet const& p_joints,
                                    std::size_t p_frame,
                                    Pose const& p_goal,
                                    MotionLimits const& p_limits);

    //! @return Where the question @p p_ticket is; @c NONE for 0.
    [[nodiscard]] Progress poll(std::uint32_t p_ticket) noexcept;

    //! Starts the line in @p p_player, once, after @c READY. The player needs
    //! its memory before (@ref MotionPlayer::reserve).
    void takeLine(MotionPlayer& p_player);

    //! @return Why the line cannot be done, once, after @c REFUSED.
    [[nodiscard]] Refusal takeRefusal() noexcept;

private:

    //! What the control loop asks.
    struct Question
    {
        std::uint32_t ticket = 0U;
        MotionState from{};
        std::size_t frame = 0U;
        Pose goal{};
        MotionLimits limits{};
    };

    //! What the thread answers.
    struct Answer
    {
        std::uint32_t ticket = 0U;
        bool done = false; //!< @ref motion is the line, else @ref refusal.
        Motion motion{};
        Refusal refusal{};
    };

    //! One period of the thread: answers the last question, if there is one.
    void work();

    //! Takes the last answer of the thread, if there is one.
    void refresh() noexcept;

    // What the thread reads: nobody writes it after the constructor.
    std::unique_ptr<Kinematics> m_kinematics; //!< Its own copy.
    JointSet m_joints;                        //!< Copy, for the limits.
    std::vector<int> m_indices;               //!< Joints in the model.
    std::string m_robot;                      //!< Name of the robot.
    std::vector<std::string> m_frames;        //!< Name of each link.
    MotionLimits m_limits;                    //!< Of the robot.
    std::vector<JointId> m_ids;               //!< Every joint.

    LatestValue<Question> m_questions;
    LatestValue<Answer> m_answers;
    // Of the control loop.
    std::uint32_t m_asked = 0U;    //!< Ticket of the last question.
    std::uint32_t m_answered = 0U; //!< Ticket of the last answer taken.

    PeriodicThread m_thread; //!< Last: it stops before the rest goes.
};

} // namespace robotik
