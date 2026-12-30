// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Common/LatestValue.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

#include <array>

using namespace robotik::literals;
using robotik::SkillState;
using robotik::Status;

// ****************************************************************************
//! A learned model that needs longer than a step (a vision-language-action
//! model on a GPU, a server). It answers with several commands at once, which
//! the skill plays while the next answer is computed. In a program, a thread
//! calls @ref think in a loop; here, the test does, so that the delay is chosen.
// ****************************************************************************
class SlowModel
{
public:

    //! What the robot measured, and for which run.
    struct Question
    {
        std::uint32_t run = 0U;
        robotik::Seconds stamp{};
        double position = 0.0;
    };

    //! The next commands, and the question that they answer.
    struct Answer
    {
        std::uint32_t run = 0U;
        robotik::Seconds stamp{};
        std::array<double, 3> targets{};
    };

    // -------------------------------------------------------------------------
    //! The side of the model: takes the last question, answers it.
    void think()
    {
        questions.take();
        SlowModel::Question const& asked = questions.get();
        SlowModel::Answer& answer = answers.draft();
        answer.run = asked.run;
        answer.stamp = asked.stamp;
        answer.targets = { asked.position + 0.1,
                           asked.position + 0.2,
                           asked.position + 0.3 };
        answers.publish();
    }

    robotik::LatestValue<Question> questions;
    robotik::LatestValue<Answer> answers;
};

// ****************************************************************************
//! Moves a joint as the model says. The model never touches the robot: the
//! skill alone holds the arm, so it alone commands it.
// ****************************************************************************
class FollowModelSkill final: public robotik::Skill
{
public:

    //! An answer older than this is about a world that has changed.
    static constexpr robotik::Seconds MAX_AGE{ 0.10 };

    // -------------------------------------------------------------------------
    explicit FollowModelSkill(SlowModel& p_model) : m_model(p_model) {}

    // -------------------------------------------------------------------------
    std::vector<robotik::ResourceRequirement>
    needs(robotik::Robot const& p_robot) const override
    {
        return { p_robot.resources().require("arm") };
    }

    // -------------------------------------------------------------------------
    void reset() override
    {
        ++m_run; // The answers of the last run are not for this one.
        m_since.reset();
        m_next = m_plan.size();
    }

    // -------------------------------------------------------------------------
    Status tick(robotik::RobotContext& p_context, robotik::Seconds) override
    {
        robotik::JointSet& joints = p_context.robot.joints();
        m_since = m_since.value_or(p_context.time);
        // Never wait: ask, then play what is there.
        m_model.questions.draft() = { m_run,
                                      p_context.time,
                                      joints.position(0) };
        m_model.questions.publish();
        if (m_model.answers.take() && m_model.answers.get().run == m_run)
        {
            m_since = m_model.answers.get().stamp;
            m_plan = m_model.answers.get().targets;
            m_next = 0U;
        }
        if (p_context.time - *m_since > MAX_AGE)
        {
            return fail("model_too_slow", "no fresh answer of the model");
        }
        if (m_next < m_plan.size())
        {
            joints.moveTo(0, m_plan[m_next++]);
        }
        return Status::RUNNING;
    }

    // -------------------------------------------------------------------------
    void cancel(robotik::RobotContext& p_context) override
    {
        m_next = m_plan.size(); // The commands left are not played.
        p_context.robot.joints().moveTo(0,
                                        p_context.robot.joints().position(0));
    }

private:

    SlowModel& m_model;
    std::uint32_t m_run = 0U;
    std::optional<robotik::Seconds> m_since;
    std::array<double, 3> m_plan{};
    std::size_t m_next = m_plan.size();
};

// ****************************************************************************
//! One arm whose joint reaches its command at the next step.
// ****************************************************************************
class SlowModelTest: public ::testing::Test
{
protected:

    // -------------------------------------------------------------------------
    SlowModelTest()
        : robot(repoFile("tests/data/robots/simple_revolute_robot.urdf")),
          context{ { beliefs, {}, 0.01_s }, robot.robot() },
          skills(robot.resources())
    {
        robot.addActuator<robotik::JointGroup>("arm");
        robotik::require(robot.activate());
        robotik::SkillSpec spec;
        spec.name = "Follow";
        spec.resources = { robot.resources().require("arm") };
        follow = skills.add<FollowModelSkill>(std::move(spec), model);
    }

    // -------------------------------------------------------------------------
    void update(int p_times = 1)
    {
        for (int i = 0; i < p_times; ++i)
        {
            skills.update(context);
            robot.step(0.01_s);
            context.time = context.time + context.dt;
        }
    }

    // -------------------------------------------------------------------------
    [[nodiscard]] double target() const
    {
        return robot.robot().joints().target(0);
    }

    robotik::RobotRuntime robot;
    robotik::Beliefs beliefs;
    robotik::RobotContext context;
    robotik::SkillScheduler skills;
    SlowModel model;
    robotik::SkillId follow{};
};

// -----------------------------------------------------------------------------
TEST_F(SlowModelTest, PlaysTheCommandsWhileTheModelThinks)
{
    skills.request(follow);
    update();
    EXPECT_DOUBLE_EQ(target(), 0.0) << "nothing to play yet, nothing blocked";
    model.think();
    update();
    EXPECT_DOUBLE_EQ(target(), 0.1);
    update(2);
    EXPECT_DOUBLE_EQ(target(), 0.3);
    EXPECT_EQ(skills.state(follow), SkillState::Running);
}

// -----------------------------------------------------------------------------
TEST_F(SlowModelTest, AModelThatDoesNotAnswerFailsTheSkill)
{
    skills.request(follow);
    update(15);
    EXPECT_EQ(skills.state(follow), SkillState::Failed);
    EXPECT_EQ(skills.skill(follow).failure().code, "model_too_slow");
    EXPECT_EQ(skills.holder(robot.resources().find("arm")), robotik::NO_SKILL);
}

// -----------------------------------------------------------------------------
TEST_F(SlowModelTest, ALateAnswerNeverMovesTheRobot)
{
    skills.request(follow);
    update();
    skills.cancelAll();
    update();
    ASSERT_EQ(skills.state(follow), SkillState::Cancelled);

    // The answer of the cancelled run comes now: nobody plays it.
    double const still = target();
    model.think();
    update(3);
    EXPECT_DOUBLE_EQ(target(), still);

    // Nor does the next run: it waits for an answer to its own question.
    skills.request(follow);
    update();
    EXPECT_DOUBLE_EQ(target(), still);
    model.think();
    update();
    EXPECT_NE(target(), still);
}
