// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Motion/LinePlanner.hpp"

#include "LineModel.hpp"
#include "TimeLaw.hpp"

#include "RobotIK/Robot/Kinematics.hpp"
#include "RobotIK/Robot/Motion/MotionPlayer.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <numeric>
#include <utility>

namespace robotik
{

//! How often the thread looks for a question.
static constexpr Seconds LOOK_PERIOD{ 0.002 };

// ----------------------------------------------------------------------------
LinePlanner::LinePlanner(Robot const& p_robot, std::function<void()> p_on_start)
    : m_kinematics(p_robot.kinematics().copy()),
      m_joints(p_robot.joints()),
      m_indices(p_robot.model().q_indices),
      m_robot(p_robot.id()),
      m_limits(limitsOf(p_robot.joints())),
      m_ids(p_robot.joints().countJoints())
{
    std::iota(m_ids.begin(), m_ids.end(), JointId{ 0 });
    // The control loop gives the index of a link: a name may allocate.
    auto const remember = [this](std::string const& p_name)
    {
        if (!m_kinematics->hasFrame(p_name))
        {
            return;
        }
        std::size_t const frame = m_kinematics->frameId(p_name);
        if (frame >= m_frames.size())
        {
            m_frames.resize(frame + 1U);
        }
        m_frames[frame] = p_name;
    };
    for (std::string const& name : m_kinematics->linkFrames())
    {
        remember(name);
    }
    remember(p_robot.tool());

    // The questions take their memory now: to ask allocates nothing.
    Question question;
    question.from.position.resize(m_ids.size());
    question.from.velocity.resize(m_ids.size());
    question.from.acceleration.resize(m_ids.size());
    question.limits = m_limits;
    question.limits.estimated = m_ids;
    m_questions.fill(question);

    m_thread.start({ .period = LOOK_PERIOD, .on_start = std::move(p_on_start) },
                   [this](Seconds) noexcept { work(); });
}

// ----------------------------------------------------------------------------
LinePlanner::~LinePlanner() = default;

// ----------------------------------------------------------------------------
std::uint32_t LinePlanner::ask(JointSet const& p_joints,
                               std::size_t p_frame,
                               Pose const& p_goal,
                               MotionLimits const& p_limits)
{
    refresh();
    if (m_asked != m_answered)
    {
        return 0U;
    }
    Question& question = m_questions.draft();
    detail::readCommandedState(p_joints, m_ids, question.from);
    question.from.velocity.assign(m_ids.size(), 0.0);
    question.from.acceleration.assign(m_ids.size(), 0.0);
    question.frame = p_frame;
    question.goal = p_goal;
    question.limits = p_limits;
    m_asked = m_asked + 1U == 0U ? 1U : m_asked + 1U;
    question.ticket = m_asked;
    m_questions.publish();
    return m_asked;
}

// ----------------------------------------------------------------------------
LinePlanner::Progress LinePlanner::poll(std::uint32_t p_ticket) noexcept
{
    refresh();
    if (p_ticket == 0U || p_ticket != m_asked)
    {
        return Progress::NONE;
    }
    if (m_asked != m_answered)
    {
        return Progress::WAITING;
    }
    return m_answers.get().done ? Progress::READY : Progress::REFUSED;
}

// ----------------------------------------------------------------------------
void LinePlanner::takeLine(MotionPlayer& p_player)
{
    // A swap: the thread frees the move before when it writes its next answer.
    Motion& motion = m_answers.get().motion;
    motion = p_player.replace(std::move(motion));
}

// ----------------------------------------------------------------------------
LinePlanner::Refusal LinePlanner::takeRefusal() noexcept
{
    return std::move(m_answers.get().refusal);
}

// ----------------------------------------------------------------------------
void LinePlanner::refresh() noexcept
{
    if (m_answers.take())
    {
        m_answered = m_answers.get().ticket;
    }
}

// ----------------------------------------------------------------------------
void LinePlanner::work()
{
    if (!m_questions.take())
    {
        return;
    }
    Question const& question = m_questions.get();
    static std::string const UNKNOWN;
    std::string const& frame =
        question.frame < m_frames.size() ? m_frames[question.frame] : UNKNOWN;
    Result<Motion> line = detail::planLine(
        { .kinematics = *m_kinematics,
          .joints = m_joints,
          .indices = m_indices,
          .robot = m_robot },
        question.from,
        frame,
        question.goal,
        question.limits.velocity.empty() ? m_limits : question.limits);
    Answer& answer = m_answers.draft();
    answer.ticket = question.ticket;
    answer.done = bool(line);
    if (line)
    {
        answer.motion = line.take();
    }
    else
    {
        answer.refusal = { .code = detail::codeOf(line.error()),
                           .why = line.error() };
    }
    m_answers.publish();
}

} // namespace robotik
