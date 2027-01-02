// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include <limits>

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "autonomy/BeliefQueries.hpp"
#include "runtime/Robot/RuntimeInternals.hpp"

using robotik::Access;
using robotik::SkillReason;
using robotik::SkillState;
using robotik::Status;

//! Runs for a fixed number of ticks, records cancellations. A countdown that
//! ends in failure says so with the code @c countdown_over.
class CountdownSkill final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    explicit CountdownSkill(int p_ticks, Status p_end = Status::SUCCESS)
        : m_ticks(p_ticks), m_end(p_end)
    {
    }

    // -----------------------------------------------------------------------------
    void reset() override
    {
        m_left = m_ticks;
        ++resets;
    }

    // -----------------------------------------------------------------------------
    Status tick(robotik::RobotContext&, robotik::Seconds) override
    {
        ++ticks;
        if (--m_left > 0)
        {
            return Status::RUNNING;
        }
        return m_end == Status::FAILURE
                   ? fail("countdown_over", "the countdown ended in failure")
                   : m_end;
    }

    // -----------------------------------------------------------------------------
    void cancel(robotik::RobotContext&) override
    {
        ++cancels;
    }

    int ticks = 0;
    int resets = 0;
    int cancels = 0;

private:

    int m_ticks;
    Status m_end;
    int m_left = 0;
};

//! Runs until cancelled, then needs @p p_ticks updates to be safe.
class SlowStopSkill final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    explicit SlowStopSkill(int p_ticks) : m_ticks(p_ticks) {}

    // -----------------------------------------------------------------------------
    Status tick(robotik::RobotContext&, robotik::Seconds) override
    {
        return Status::RUNNING;
    }

    // -----------------------------------------------------------------------------
    void cancel(robotik::RobotContext&) override
    {
        m_left = m_ticks;
    }

    // -----------------------------------------------------------------------------
    Status stopping(robotik::RobotContext&, robotik::Seconds) override
    {
        ++stops;
        return --m_left > 0 ? Status::RUNNING : Status::SUCCESS;
    }

    int stops = 0;

private:

    int m_ticks;
    int m_left = 0;
};

//! Fixture that drives a scheduler with countdown skills.
class SchedulerTest: public ::testing::Test
{
protected:

    // -----------------------------------------------------------------------------
    SchedulerTest()
        : robot(repoFile("tests/data/robots/simple_revolute_robot.urdf")),
          context{ { beliefs, {}, robotik::Seconds(0.01) }, robot.robot() },
          skills(robot.resources())
    {
        robot.resources().add("arm");
        robot.resources().add("gripper");
        robot.resources().add("camera");
    }

    // -----------------------------------------------------------------------------
    robotik::SkillSpec
    describe(std::string p_name,
             std::vector<robotik::ResourceRequirement> p_resources,
             robotik::Priority p_priority = 0)
    {
        robotik::SkillSpec description;
        description.name = std::move(p_name);
        description.resources = std::move(p_resources);
        description.priority = p_priority;
        return description;
    }

    // -----------------------------------------------------------------------------
    robotik::ResourceRequirement arm() const
    {
        return robot.robot().resources().require("arm");
    }

    // -----------------------------------------------------------------------------
    void update(int p_times = 1)
    {
        for (int i = 0; i < p_times; ++i)
        {
            skills.update(context);
            context.time = context.time + context.dt;
        }
    }

    robotik::RobotRuntime robot;
    robotik::Beliefs beliefs;
    robotik::RobotContext context;
    robotik::SkillScheduler skills;
};

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, RequestsASkillByItsName)
{
    auto const id = skills.add<CountdownSkill>(describe("Move", { arm() }), 3);
    robotik::RunId const run = skills.request("Move");
    EXPECT_EQ(run.skill, id);
    EXPECT_EQ(skills.state(id), SkillState::Waiting);
    EXPECT_EQ(skills.request("NoSuchSkill"), robotik::NO_RUN);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, ASkillHasOneNameWhateverItsSpaces)
{
    skills.add(describe("Take(?item, ?place)", {}),
               [](robotik::Args p_args) -> std::unique_ptr<robotik::Skill>
               {
                   return p_args[0] == "moon"
                              ? nullptr
                              : std::make_unique<CountdownSkill>(1);
               });
    EXPECT_TRUE(skills.canObtain("Take(tea, kitchen)"));
    EXPECT_FALSE(skills.canObtain("Take(moon, kitchen)")) << "nothing makes it";
    EXPECT_FALSE(skills.canObtain("Take(tea)"));
    EXPECT_EQ(skills.size(), 0U) << "a question makes no skill";

    robotik::SkillId const take = skills.obtain("Take(tea, kitchen)");
    ASSERT_NE(take, robotik::NO_SKILL);
    for (char const* const name : { "Take(tea,kitchen)",
                                    "Take( tea ,  kitchen )",
                                    "Take(tea, kitchen)" })
    {
        EXPECT_EQ(skills.obtain(name), take) << name;
        EXPECT_EQ(skills.find(name), take) << name;
        EXPECT_EQ(skills.request(name).skill, take) << name;
    }
    EXPECT_EQ(skills.size(), 1U);
    EXPECT_EQ(skills.name(take), "Take(tea, kitchen)");
    EXPECT_THROW(
        skills.add<CountdownSkill>(describe("Take(tea,kitchen)", {}), 1),
        std::invalid_argument);

    // The spaces inside an argument are its own.
    robotik::SkillCall const call =
        robotik::parseSkillCall("Say( good morning ,Bob)");
    EXPECT_EQ(call.args, (std::vector<std::string>{ "good morning", "Bob" }));
    EXPECT_EQ(robotik::toString(call), "Say(good morning, Bob)");
    EXPECT_EQ(robotik::toString(robotik::parseSkillCall("Home")), "Home");
    EXPECT_EQ(robotik::toString(robotik::parseSkillCall("Home()")), "Home");
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, RunsUntilSuccessAndReleases)
{
    auto const id = skills.add<CountdownSkill>(describe("Move", { arm() }), 3);
    EXPECT_EQ(skills.find("Move"), id);
    EXPECT_EQ(skills.state(id), SkillState::Idle);
    skills.request(id);
    EXPECT_EQ(skills.state(id), SkillState::Waiting);
    update();
    EXPECT_EQ(skills.state(id), SkillState::Running);
    EXPECT_EQ(skills.holder(arm().id), id);
    update(2);
    EXPECT_EQ(skills.state(id), SkillState::Succeeded);
    EXPECT_EQ(robot.resources().owner(arm().id), robotik::NO_OWNER);
    ASSERT_EQ(skills.trace().size(), 1U);
    EXPECT_EQ(skills.trace()[0].state, SkillState::Succeeded);
}

// -----------------------------------------------------------------------------
//! A robot in service runs for months: its scheduler keeps the last phases.
TEST_F(SchedulerTest, ALimitedTraceForgetsWhatEnded)
{
    robotik::SkillId const brief =
        skills.add(describe("Brief", { { robot.resources().require("arm") } }),
                   std::make_unique<CountdownSkill>(1));
    robotik::SkillId const endless = skills.add(
        describe("Endless", { { robot.resources().require("camera") } }),
        std::make_unique<SlowStopSkill>(1));
    skills.limitTrace(10U);
    std::size_t const memory = skills.trace().size();
    EXPECT_EQ(memory, 0U);
    skills.request(endless);
    for (int i = 0; i < 100; ++i)
    {
        robotik::RunId const run = skills.request(brief);
        skills.update(context);
        EXPECT_EQ(skills.state(run), SkillState::Succeeded);
        context.time += robotik::Seconds(0.01);
        ASSERT_LE(skills.trace().size(), 10U);
    }
    // The run that goes on is still there, once, since its start.
    auto const phases = skills.trace();
    auto const isEndless = [endless](robotik::SkillRun const& p_run)
    { return p_run.skill == endless && p_run.state == SkillState::Running; };
    EXPECT_EQ(std::ranges::count_if(phases, isEndless), 1);
    auto const kept = std::ranges::find_if(phases, isEndless);
    ASSERT_NE(kept, phases.end());
    EXPECT_LT(kept->start.value(), 0.02);
    EXPECT_GT(kept->end.value(), 0.9);

    // The others are the last ones, in the order of their start.
    double before = -1.0;
    for (robotik::SkillRun const& run : phases)
    {
        if (run.skill == brief)
        {
            EXPECT_GT(run.start.value(), before);
            EXPECT_GT(run.start.value(), 0.85);
            before = run.start.value();
        }
    }
    EXPECT_NEAR(before, 0.99, 1e-9);

    // Without a limit again: what is known stays, and the trace grows.
    std::size_t const known = phases.size();
    skills.limitTrace(0U);
    EXPECT_EQ(skills.trace().size(), known);
    for (int i = 0; i < 20; ++i)
    {
        skills.request(brief);
        skills.update(context);
        context.time += robotik::Seconds(0.01);
    }
    EXPECT_EQ(skills.trace().size(), known + 20U);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, BusyResourceMakesWait)
{
    auto const first = skills.add<CountdownSkill>(describe("A", { arm() }), 3);
    auto const second = skills.add<CountdownSkill>(describe("B", { arm() }), 1);
    skills.request(first);
    skills.request(second);
    update();
    EXPECT_EQ(skills.state(first), SkillState::Running);
    EXPECT_EQ(skills.state(second), SkillState::Waiting);
    EXPECT_EQ(skills.reason(second), SkillReason::Busy);
    EXPECT_EQ(skills.blocker(second), arm().id);
    update(3);
    EXPECT_EQ(skills.state(first), SkillState::Succeeded);
    EXPECT_EQ(skills.state(second), SkillState::Succeeded);
    bool waited = false;
    bool succeeded = false;
    for (robotik::SkillRun const& run : skills.trace())
    {
        if (run.skill != second)
        {
            continue;
        }
        waited = waited || run.state == SkillState::Waiting;
        succeeded = succeeded || run.state == SkillState::Succeeded;
    }
    EXPECT_TRUE(waited);
    EXPECT_TRUE(succeeded);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, SharedResourcesRunTogether)
{
    auto const camera = robot.resources().require("camera", Access::Shared);
    auto const a = skills.add<CountdownSkill>(describe("A", { camera }), 5);
    auto const b = skills.add<CountdownSkill>(describe("B", { camera }), 5);
    skills.request(a);
    skills.request(b);
    update();
    EXPECT_EQ(skills.state(a), SkillState::Running);
    EXPECT_EQ(skills.state(b), SkillState::Running);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, HigherPriorityPreempts)
{
    auto const low =
        skills.add<CountdownSkill>(describe("Low", { arm() }, 10), 100);
    auto const stop =
        skills.add<CountdownSkill>(describe("Stop", { arm() }, 900), 2);
    skills.request(low);
    update();
    skills.request(stop);
    update();
    // A preempted run is not over: it waits for the arm again.
    EXPECT_EQ(skills.state(low), SkillState::Waiting);
    EXPECT_EQ(skills.reason(low), SkillReason::Preempted);
    EXPECT_EQ(static_cast<CountdownSkill&>(skills.skill(low)).cancels, 1);
    EXPECT_EQ(skills.state(stop), SkillState::Running);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, PreemptedSkillResumes)
{
    auto const low =
        skills.add<CountdownSkill>(describe("Low", { arm() }, 10), 100);
    auto const stop =
        skills.add<CountdownSkill>(describe("Stop", { arm() }, 900), 2);
    robotik::RunId const run = skills.request(low);
    update();
    skills.request(stop);
    update(3); // preempted; Stop runs two ticks and gives the arm back
    EXPECT_EQ(skills.state(stop), SkillState::Succeeded);
    EXPECT_EQ(skills.state(run), SkillState::Running);
    EXPECT_EQ(static_cast<CountdownSkill&>(skills.skill(low)).resets, 2);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, PreemptedSkillThatMustNotWaitIsCancelled)
{
    auto description = describe("Low", { arm() }, 10);
    description.wait = false;
    auto const low = skills.add<CountdownSkill>(std::move(description), 100);
    auto const stop =
        skills.add<CountdownSkill>(describe("Stop", { arm() }, 900), 2);
    skills.request(low);
    update();
    skills.request(stop);
    update();
    EXPECT_EQ(skills.state(low), SkillState::Cancelled);
    EXPECT_EQ(skills.reason(low), SkillReason::Preempted);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, NonCancellableIsNotPreempted)
{
    auto description = describe("Critical", { arm() }, 0);
    description.cancellable = false;
    auto const critical = skills.add<CountdownSkill>(std::move(description), 3);
    auto const urgent =
        skills.add<CountdownSkill>(describe("Urgent", { arm() }, 50), 1);
    skills.request(critical);
    update();
    skills.request(urgent);
    update();
    EXPECT_EQ(skills.state(critical), SkillState::Running);
    EXPECT_EQ(skills.state(urgent), SkillState::Waiting);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, StopSparesTheSkillsThatMustGoOn)
{
    auto const wave = skills.add<SlowStopSkill>(describe("Wave", {}, 0), 3);
    auto description = describe("Balance", {}, 0);
    description.cancellable = false;
    auto const balance = skills.add<SlowStopSkill>(std::move(description), 3);
    skills.request(wave);
    robotik::RunId const run = skills.request(balance);
    update();
    EXPECT_FALSE(skills.isStopping());

    // The tree that asked for the balance is dropped by the same stop.
    skills.stopAll();
    skills.cancel(run);
    EXPECT_TRUE(skills.isStopping());
    update();
    EXPECT_EQ(skills.state(wave), SkillState::Stopping);
    EXPECT_EQ(skills.state(balance), SkillState::Running);
    while (skills.isStopping())
    {
        update();
    }
    EXPECT_EQ(skills.state(wave), SkillState::Cancelled);

    // Later, the one that asked for it may end it.
    skills.cancel(run);
    update();
    EXPECT_EQ(skills.state(balance), SkillState::Stopping);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, PreemptionIsAllOrNothing)
{
    // Wave holds the arm and may be preempted; Hold keeps the gripper and
    // may not. Grasp needs both: it must wait, and Wave must go on.
    auto const wave =
        skills.add<CountdownSkill>(describe("Wave", { arm() }, 0), 100);
    auto hold_description =
        describe("Hold", { robot.resources().require("gripper") }, 0);
    hold_description.cancellable = false;
    auto const hold =
        skills.add<CountdownSkill>(std::move(hold_description), 100);
    auto const grasp = skills.add<CountdownSkill>(
        describe("Grasp", { arm(), robot.resources().require("gripper") }, 50),
        1);
    skills.request(wave);
    skills.request(hold);
    update();
    skills.request(grasp);
    update();
    EXPECT_EQ(skills.state(wave), SkillState::Running);
    EXPECT_EQ(static_cast<CountdownSkill&>(skills.skill(wave)).cancels, 0);
    EXPECT_EQ(skills.state(hold), SkillState::Running);
    EXPECT_EQ(skills.state(grasp), SkillState::Waiting);
    EXPECT_EQ(skills.reason(grasp), SkillReason::Busy);
    EXPECT_EQ(skills.blocker(grasp), robot.resources().find("gripper"));
    EXPECT_EQ(skills.blocker(wave), robotik::NO_RESOURCE);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, LeaseOutsideTheSchedulerIsNotPreempted)
{
    // A reservation made by scenario logic is not owned by a skill.
    robotik::ResourceLease logic = robot.resources().acquire(
        { robot.resources().require("camera", robotik::Access::Shared) });
    ASSERT_TRUE(logic);
    auto const urgent = skills.add<CountdownSkill>(
        describe("Urgent", { robot.resources().require("camera") }, 900), 1);
    skills.request(urgent);
    update();
    EXPECT_EQ(skills.state(urgent), SkillState::Waiting);
    EXPECT_EQ(skills.reason(urgent), SkillReason::Busy);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, LostResourceAbortsTheRun)
{
    auto const id =
        skills.add<CountdownSkill>(describe("Move", { arm() }), 100);
    skills.request(id);
    update();
    robot.resources().fail("arm");
    update();
    EXPECT_EQ(skills.state(id), SkillState::Failed);
    EXPECT_EQ(skills.reason(id), SkillReason::ResourceLost);
    EXPECT_EQ(static_cast<CountdownSkill&>(skills.skill(id)).cancels, 1);

    skills.request(id);
    update();
    EXPECT_EQ(skills.state(id), SkillState::Failed);
    EXPECT_EQ(skills.reason(id), SkillReason::Unavailable);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, PreconditionWaitsOrFails)
{
    bool ready = false;
    auto waiting = describe("Waiting", {});
    waiting.preconditions.push_back(
        { "ready",
          [&ready](robotik::RobotContext const&) noexcept { return ready; } });
    auto failing = waiting;
    failing.name = "Failing";
    failing.wait = false;
    auto const a = skills.add<CountdownSkill>(std::move(waiting), 1);
    auto const b = skills.add<CountdownSkill>(std::move(failing), 1);
    skills.request(a);
    skills.request(b);
    update();
    EXPECT_EQ(skills.state(a), SkillState::Waiting);
    ASSERT_NE(skills.precondition(a), nullptr);
    EXPECT_EQ(skills.precondition(a)->text, "ready");
    EXPECT_EQ(skills.state(b), SkillState::Failed);
    ready = true;
    update();
    EXPECT_EQ(skills.state(a), SkillState::Succeeded);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, CancelIsCooperative)
{
    auto const id =
        skills.add<CountdownSkill>(describe("Move", { arm() }), 100);
    robotik::RunId const run = skills.request(id);
    update();
    skills.cancel(run);
    EXPECT_EQ(skills.state(id), SkillState::Running);
    update();
    EXPECT_EQ(skills.state(id), SkillState::Cancelled);
    EXPECT_EQ(skills.reason(id), SkillReason::Cancelled);
    EXPECT_EQ(robot.resources().owner(arm().id), robotik::NO_OWNER);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, ResourcesHeldWhileStopping)
{
    auto const slow =
        skills.add<SlowStopSkill>(describe("Slow", { arm() }, 0), 3);
    auto const next =
        skills.add<CountdownSkill>(describe("Next", { arm() }, 50), 100);
    skills.request(slow);
    update();
    skills.request(next);
    update(); // preempted: stopping 1/3, the arm stays held
    EXPECT_EQ(skills.state(slow), SkillState::Stopping);
    EXPECT_EQ(skills.holder(arm().id), slow);
    EXPECT_EQ(skills.state(next), SkillState::Waiting);
    EXPECT_EQ(skills.reason(next), SkillReason::Preempting);
    update(2); // stopping 2/3, then 3/3: safe, the arm goes to Next
    // Slow waits again for the arm, now held by Next.
    EXPECT_EQ(skills.state(slow), SkillState::Waiting);
    EXPECT_EQ(skills.reason(slow), SkillReason::Busy);
    EXPECT_EQ(skills.state(next), SkillState::Running);
    EXPECT_EQ(skills.holder(arm().id), next);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, StopTimeoutForcesTheEnd)
{
    auto description = describe("Slow", { arm() }, 0);
    description.stop_timeout = robotik::Seconds(0.025);
    auto const slow = skills.add<SlowStopSkill>(std::move(description), 1000);
    robotik::RunId const run = skills.request(slow);
    update();
    skills.cancel(run);
    update(3); // 0, 0.01 and 0.02 s of stopping
    EXPECT_EQ(skills.state(slow), SkillState::Stopping);
    update(); // 0.03 s > 0.025 s
    EXPECT_EQ(skills.state(slow), SkillState::Cancelled);
    EXPECT_TRUE(skills.trace().back().forced);
    EXPECT_EQ(robot.resources().owner(arm().id), robotik::NO_OWNER);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, UrgentSkillDoesNotWaitForStopping)
{
    auto const slow =
        skills.add<SlowStopSkill>(describe("Slow", { arm() }, 0), 100);
    auto stop_description = describe("Stop", { arm() }, 1000);
    stop_description.urgent = true;
    auto const stop =
        skills.add<CountdownSkill>(std::move(stop_description), 100);
    skills.request(slow);
    update();
    skills.request(stop);
    update();
    EXPECT_EQ(skills.state(slow), SkillState::Waiting);
    EXPECT_EQ(skills.reason(slow), SkillReason::Preempted);
    EXPECT_EQ(static_cast<SlowStopSkill&>(skills.skill(slow)).stops, 0);
    EXPECT_EQ(skills.state(stop), SkillState::Running);
}

// -----------------------------------------------------------------------------
//! "Stop" said by a person keeps the balance of a walking robot. The button
//! ends it too.
TEST_F(SchedulerTest, OnlyTheEmergencyEndsASkillThatMustGoOn)
{
    auto balance = describe("Balance", { arm() }, 999);
    balance.cancellable = false;
    auto const hold = skills.add<SlowStopSkill>(std::move(balance), 100);
    auto stop = describe("Stop", { arm() }, 1000);
    stop.urgent = true;
    auto const said = skills.add<SlowStopSkill>(std::move(stop), 1);
    auto button = describe("EmergencyStop", { arm() }, 2000);
    button.urgent = true;
    button.emergency = true;
    auto const pressed = skills.add<SlowStopSkill>(std::move(button), 1);

    skills.request(hold);
    update();
    skills.request(said);
    update(10);
    EXPECT_EQ(skills.state(hold), SkillState::Running);
    EXPECT_EQ(skills.reason(said), SkillReason::Busy);
    skills.request(pressed);
    update();
    EXPECT_EQ(skills.state(pressed), SkillState::Running) << "at the next step";
    EXPECT_NE(skills.state(hold), SkillState::Running);
}

// -----------------------------------------------------------------------------
//! A broken gripper must not refuse the stop of the arm.
TEST_F(SchedulerTest, AStopStartsAndGoesOnWithAFailedResource)
{
    auto const gripper = robot.resources().require("gripper");
    auto description = describe("Stop", { arm(), gripper }, 1000);
    description.urgent = true;
    auto const stop = skills.add<SlowStopSkill>(std::move(description), 1);
    auto const move =
        skills.add<SlowStopSkill>(describe("Move", { arm() }, 0), 1);
    skills.request(move);
    update();

    robot.resources().fail("gripper");
    skills.request(stop);
    update();
    EXPECT_EQ(skills.state(stop), SkillState::Running);
    EXPECT_NE(skills.state(move), SkillState::Running);
    robot.resources().fail("arm");
    update();
    EXPECT_EQ(skills.state(stop), SkillState::Running);
    // It holds them again when they work.
    robot.resources().restoreAll();
    skills.request(move);
    update(2);
    EXPECT_EQ(skills.state(move), SkillState::Waiting);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, APriorityHasANameAndStaysBelowTheStops)
{
    namespace priority = robotik::priority;
    EXPECT_EQ(robotik::describePriority(priority::TASK), "task");
    EXPECT_EQ(robotik::describePriority(priority::TASK + 5), "task + 5");
    EXPECT_EQ(robotik::describePriority(-3), "background - 3");
    EXPECT_EQ(robotik::SkillSpec{}.priority, priority::BACKGROUND);

    // A plugin that wants to be the first cannot refuse a stop.
    EXPECT_THAT(
        [this]
        {
            skills.add<CountdownSkill>(
                describe("Me first", { arm() }, priority::STOP), 1);
        },
        ThrowsMessage<std::invalid_argument>(HasSubstr("is for the stops")));
    EXPECT_THROW(skills.add(describe("First(?cup)", {}, 99999),
                            [](robotik::Args)
                            { return std::make_unique<CountdownSkill>(1); }),
                 std::invalid_argument);
    EXPECT_NO_THROW(skills.add<CountdownSkill>(
        describe("Now", { arm() }, priority::OPERATOR), 1));
}

// -----------------------------------------------------------------------------
//! The trace of a preemption says who, whom and what for.
TEST_F(SchedulerTest, TheTraceNamesTheTwoSkillsAndTheResource)
{
    auto const wave =
        skills.add<SlowStopSkill>(describe("Wave", { arm() }, 0), 3);
    auto const grasp =
        skills.add<CountdownSkill>(describe("Grasp", { arm() }, 100), 50);
    auto const point =
        skills.add<CountdownSkill>(describe("Point", { arm() }, 100), 50);
    auto const why = [this](robotik::SkillId p_id)
    {
        std::string last;
        for (robotik::SkillRun const& run : skills.trace())
        {
            last =
                run.skill == p_id ? robotik::describeReason(run, skills) : last;
        }
        return last;
    };
    skills.request(wave);
    update();
    skills.request(grasp);
    update();
    EXPECT_EQ(why(wave), "preempted: arm, by Grasp");
    EXPECT_EQ(why(grasp), "preempting: arm, held by Wave");
    update(5);
    ASSERT_EQ(skills.state(grasp), SkillState::Running);
    EXPECT_EQ(why(grasp), "");
    robotik::RunId const run = skills.request(point);
    update();
    EXPECT_EQ(why(point), "busy: arm, held by Grasp");
    // Cancelled: what it waited for is not why it ended.
    skills.cancel(run);
    update();
    EXPECT_EQ(why(point), "cancelled");
}

// -----------------------------------------------------------------------------
//! A skill made of steps holds everything, and its steps run in its name. A
//! step has no lease of its own: nobody can take the arm of the step and leave
//! the rest, and a second skill for the same step waits like any other.
TEST_F(SchedulerTest, ACompositeSkillIsPreemptedWholeOrNotAtAll)
{
    class Fetch final: public robotik::Skill
    {
    public:

        // ---------------------------------------------------------------------
        void reset() override
        {
            step.reset();
        }
        // ---------------------------------------------------------------------
        Status tick(robotik::RobotContext& p_context,
                    robotik::Seconds p_dt) override
        {
            writer = p_context.robot.resources().writer();
            return step.tick(p_context, p_dt);
        }
        // ---------------------------------------------------------------------
        void cancel(robotik::RobotContext& p_context) override
        {
            step.cancel(p_context);
        }

        CountdownSkill step{ 50 };
        robotik::OwnerId writer = robotik::NO_OWNER;
    };
    robotik::ResourceManager const& resources = robot.resources();
    auto const gripper = resources.require("gripper");
    auto const fetch =
        skills.add<Fetch>(describe("Fetch", { arm(), gripper }, 100));
    auto const& parent = static_cast<Fetch const&>(skills.skill(fetch));
    auto const sibling =
        skills.add<CountdownSkill>(describe("Move", { arm() }, 100), 2);
    auto const stronger =
        skills.add<CountdownSkill>(describe("Now", { gripper }, 200), 2);

    skills.request(fetch);
    skills.request(sibling);
    update(3);
    EXPECT_EQ(parent.writer, resources.owner(arm().id))
        << "the step commands as its parent";
    EXPECT_EQ(skills.reason(sibling), SkillReason::Busy);
    EXPECT_EQ(parent.step.cancels, 0);

    skills.request(stronger);
    update();
    EXPECT_EQ(parent.step.cancels, 1) << "the step stops with its parent";
    EXPECT_NE(skills.state(fetch), SkillState::Running);
    EXPECT_NE(skills.holder(arm().id), fetch) << "nothing is kept";
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, TwoRequestsAreTwoRuns)
{
    auto const id = skills.add<CountdownSkill>(describe("Move", { arm() }), 2);
    robotik::RunId const first = skills.request(id);
    robotik::RunId const second = skills.request(id);
    EXPECT_NE(first, second);
    EXPECT_EQ(skills.state(second), SkillState::Waiting);
    EXPECT_EQ(skills.reason(second), SkillReason::Queued);
    update(2); // admitted and ticked twice: the first one succeeds
    EXPECT_EQ(skills.state(first), SkillState::Succeeded);
    EXPECT_EQ(skills.state(second), SkillState::Waiting);
    EXPECT_EQ(skills.reason(second), SkillReason::None);
    update(2);
    EXPECT_EQ(skills.state(second), SkillState::Succeeded);
    EXPECT_EQ(skills.state(first), SkillState::Succeeded);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, CancellingOneTicketKeepsTheOther)
{
    auto const id =
        skills.add<CountdownSkill>(describe("Move", { arm() }), 100);
    robotik::RunId const first = skills.request(id);
    robotik::RunId const second = skills.request(id);
    update();
    // The second caller gives up: the run of the first one goes on.
    skills.cancel(second);
    EXPECT_EQ(skills.state(second), SkillState::Cancelled);
    update();
    EXPECT_EQ(skills.state(first), SkillState::Running);
    // The first caller gives up: only its run ends.
    robotik::RunId const third = skills.request(id);
    skills.cancel(first);
    EXPECT_EQ(skills.state(third), SkillState::Waiting);
    EXPECT_EQ(skills.reason(third), SkillReason::Queued);
    update(); // the cancel frees the arm: the third run starts at once
    EXPECT_EQ(skills.state(first), SkillState::Cancelled);
    EXPECT_EQ(skills.state(third), SkillState::Running);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, OldTicketIsUnknownAfterReset)
{
    auto const id = skills.add<CountdownSkill>(describe("Move", { arm() }), 1);
    robotik::RunId const old = skills.request(id);
    update(2);
    skills.reset();
    EXPECT_EQ(skills.state(old), SkillState::Idle);
    robotik::RunId const fresh = skills.request(id);
    EXPECT_NE(old, fresh);
    EXPECT_EQ(skills.state(old), SkillState::Idle);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, BehaviorTreeRequestsSkills)
{
    skills.add<CountdownSkill>(describe("First", { arm() }), 2);
    skills.add<CountdownSkill>(
        describe("Second", { arm() }), 2, Status::FAILURE);
    bt::NodeFactory factory;
    robotik::registerSkills(factory, skills);
    auto built = bt::Builder::fromText(factory, R"(
BehaviorTree:
  Sequence:
    children:
      - Action:
          name: First
      - Action:
          name: Second
)");
    ASSERT_TRUE(built) << built.getError();
    bt::Tree::Ptr tree = std::move(built.getValue());
    bt::Status status = bt::Status::RUNNING;
    for (int i = 0; i < 20 && status == bt::Status::RUNNING; ++i)
    {
        status = tree->tick();
        update();
    }
    EXPECT_EQ(status, bt::Status::FAILURE);
    EXPECT_EQ(skills.state(skills.find("First")), SkillState::Succeeded);
    EXPECT_EQ(skills.state(skills.find("Second")), SkillState::Failed);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, TreeNodeWritesWhyItsRunEnded)
{
    skills.add<CountdownSkill>(
        describe("Grasp", { arm() }), 2, Status::FAILURE);
    bt::NodeFactory factory;
    robotik::registerSkills(factory, skills);
    auto board = std::make_shared<bt::Blackboard>();
    auto built = bt::Builder::fromText(factory,
                                       R"(
BehaviorTree:
  Action:
    name: Grasp
)",
                                       board);
    ASSERT_TRUE(built) << built.getError();
    bt::Tree::Ptr tree = std::move(built.getValue());
    bt::Status status = bt::Status::RUNNING;
    for (int i = 0; i < 20 && status == bt::Status::RUNNING; ++i)
    {
        status = tree->tick();
        update();
    }
    EXPECT_EQ(status, bt::Status::FAILURE);
    EXPECT_EQ(board->get<std::string>("Grasp.state"), "FAILED");
    EXPECT_EQ(board->get<std::string>("Grasp.reason"), "failed");
    EXPECT_EQ(board->get<std::string>("Grasp.failure"), "countdown_over");
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, AConditionOnTheBeliefsStopsItsBranch)
{
    // A greeting that lasts long: it runs while the person comes, it is
    // cancelled as soon as the person stops.
    auto const greet =
        skills.add<CountdownSkill>(describe("Greet", { arm() }), 1000);
    bt::NodeFactory factory;
    robotik::registerSkills(factory, skills);
    std::vector<std::string> const texts{
        "(and (approaching ${person}) (not (memory greeted)))"
    };
    ASSERT_TRUE(robotik::registerConditions(
        factory,
        texts,
        robotik::beliefVocabulary(context),
        [this] { return robotik::beliefMetrics(context); }));
    auto board = std::make_shared<bt::Blackboard>();
    auto built = bt::Builder::fromText(factory,
                                       R"yaml(
BehaviorTree:
  ReactiveSequence:
    children:
      - Condition:
          name: "(and (approaching ${person}) (not (memory greeted)))"
      - Action:
          name: Greet
)yaml",
                                       board);
    ASSERT_TRUE(built) << built.getError();
    bt::Tree::Ptr tree = std::move(built.getValue());

    // No key "person" yet: the condition fails.
    EXPECT_EQ(tree->tick(), bt::Status::FAILURE);
    board->set("person", std::string("woman"));
    // Comes at 1 m/s from 4 m.
    double x = 4.0;
    for (int i = 0; i < 5; ++i)
    {
        beliefs.observePerson("woman", { x, 0.0, 0.0 }, 1.0F, context.time);
        EXPECT_EQ(tree->tick(),
                  i == 0 ? bt::Status::FAILURE : bt::Status::RUNNING)
            << "tick " << i;
        update();
        x -= 1.0 * context.dt.value();
    }
    EXPECT_EQ(skills.state(greet), SkillState::Running);
    // Stops: no speed toward the robot, the branch stops and cancels Greet.
    for (int i = 0; i < 3; ++i)
    {
        beliefs.observePerson("woman", { x, 0.0, 0.0 }, 1.0F, context.time);
        update();
    }
    EXPECT_EQ(tree->tick(), bt::Status::FAILURE);
    update(3);
    EXPECT_EQ(skills.state(greet), SkillState::Cancelled);
    // What the robot remembers stops it too.
    beliefs.remember("greeted", 1.0);
    EXPECT_EQ(beliefs.recall("greeted"), 1.0);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, AConditionWithATypoOrATruthQueryIsRefused)
{
    bt::NodeFactory factory;
    robotik::ConditionVocabulary const vocabulary =
        robotik::beliefVocabulary(context);
    auto metrics = [this] { return robotik::beliefMetrics(context); };
    std::vector<std::string> const typo{ "(aproaching woman)" };
    auto const refused =
        robotik::registerConditions(factory, typo, vocabulary, metrics);
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("aproaching"), std::string::npos)
        << refused.error();
    // The distance of the truth is not a belief.
    std::vector<std::string> const truth{ "(< (distance woman robot) 2)" };
    EXPECT_FALSE(
        robotik::registerConditions(factory, truth, vocabulary, metrics));
    std::vector<std::string> const good{ "(< (person_distance woman) 2)" };
    EXPECT_TRUE(
        robotik::registerConditions(factory, good, vocabulary, metrics));
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, EachRunKeepsWhatTheSkillSaidWhenItFailed)
{
    auto const id = skills.add<CountdownSkill>(
        describe("Grasp", { arm() }), 2, Status::FAILURE);
    robotik::RunId const first = skills.request(id);
    update(3);
    ASSERT_EQ(skills.state(first), SkillState::Failed);
    EXPECT_EQ(skills.failure(first).code, "countdown_over");
    EXPECT_EQ(skills.failure(first).why, "the countdown ended in failure");
    EXPECT_EQ(skills.trace().back().failure.code, "countdown_over");

    // The next run loses its resource: the skill said nothing, the reason
    // and the blocker say it. The first run keeps its own failure.
    robotik::RunId const second = skills.request(id);
    EXPECT_TRUE(skills.failure(second).code.empty());
    update();
    robot.resources().fail("arm");
    update();
    ASSERT_EQ(skills.state(second), SkillState::Failed);
    EXPECT_EQ(skills.reason(second), SkillReason::ResourceLost);
    EXPECT_TRUE(skills.failure(second).code.empty());
    EXPECT_TRUE(skills.trace().back().failure.code.empty());
    EXPECT_EQ(skills.failure(first).code, "countdown_over");
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, ACompositeSkillPassesOnTheFailureOfItsChild)
{
    //! Moves to a joint that the robot does not have, as a child.
    class Outer final: public robotik::Skill
    {
    public:

        // -----------------------------------------------------------------------------
        Status tick(robotik::RobotContext& p_context,
                    robotik::Seconds p_dt) override
        {
            Status const status = m_child.tick(p_context, p_dt);
            return status == Status::FAILURE ? fail(m_child.failure()) : status;
        }

    private:

        robotik::MoveJointSkill m_child{ "no_such_joint",
                                         robotik::Radians(0.0) };
    };
    auto const id = skills.add<Outer>(describe("Outer", {}));
    robotik::RunId const run = skills.request(id);
    update(2);
    ASSERT_EQ(skills.state(run), SkillState::Failed);
    EXPECT_EQ(skills.failure(run).code, "unknown_joint");
    EXPECT_EQ(skills.failure(run).why, "no joint no_such_joint");
}

//! Moves joint 0 at each tick, to check that writes follow the leases.
class PushJointSkill final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    Status tick(robotik::RobotContext& p_context, robotik::Seconds) override
    {
        p_context.robot.joints().moveTo(0, 0.3);
        return Status::RUNNING;
    }
};

//! A robot whose joints are guarded by the joint group "body".
class GuardedJoints: public ::testing::Test
{
protected:

    // -----------------------------------------------------------------------------
    GuardedJoints()
        : robot(repoFile("tests/data/robots/simple_revolute_robot.urdf")),
          context{ { beliefs, {}, robotik::Seconds(0.01) }, robot.robot() },
          skills(robot.resources())
    {
        robot.addActuator<robotik::JointGroup>("body");
    }

    // -----------------------------------------------------------------------------
    robotik::ResourceRequirement body() const
    {
        return robot.robot().resources().require("body");
    }

    robotik::RobotRuntime robot;
    robotik::Beliefs beliefs;
    robotik::RobotContext context;
    robotik::SkillScheduler skills;
};

// -----------------------------------------------------------------------------
TEST_F(GuardedJoints, FreeJointIsWritable)
{
    EXPECT_NO_THROW(robot.robot().joints().moveTo(0, 0.2));
}

// -----------------------------------------------------------------------------
TEST_F(GuardedJoints, SkillWritesUnderItsLease)
{
    robotik::SkillSpec description;
    description.name = "Push";
    description.resources = { body() };
    auto const push = skills.add<PushJointSkill>(std::move(description));
    skills.request(push);
    EXPECT_NO_THROW(skills.update(context));
    EXPECT_EQ(skills.state(push), SkillState::Running);
    EXPECT_DOUBLE_EQ(robot.robot().joints().target(0), 0.3);
}

// -----------------------------------------------------------------------------
TEST_F(GuardedJoints, WriteToHeldJointThrows)
{
    // The scenario logic writes after the scheduler: with a skill holding
    // the joints, the last writer would win. It is refused.
    robotik::SkillSpec description;
    description.name = "Push";
    description.resources = { body() };
    auto const push = skills.add<PushJointSkill>(std::move(description));
    skills.request(push);
    skills.update(context);
    EXPECT_THROW(robot.robot().joints().moveTo(0, 0.2), std::logic_error);
    EXPECT_THROW(robot.robot().joints().hold(), std::logic_error);
}

// -----------------------------------------------------------------------------
TEST_F(GuardedJoints, LogicLeaseBlocksSkill)
{
    robotik::ResourceLease logic = robot.resources().acquire({ body() });
    ASSERT_TRUE(logic);
    {
        robotik::WriterScope const mine(logic);
        EXPECT_NO_THROW(robot.robot().joints().moveTo(0, 0.2));
    }
    robotik::SkillSpec description;
    description.name = "Push";
    description.resources = { body() };
    auto const push = skills.add<PushJointSkill>(std::move(description));
    skills.request(push);
    skills.update(context);
    EXPECT_EQ(skills.state(push), SkillState::Waiting);
    EXPECT_EQ(skills.reason(push), SkillReason::Busy);
}

// -----------------------------------------------------------------------------
TEST_F(GuardedJoints, SafeStateIsWrittenWhoeverHoldsTheJoints)
{
    robotik::SkillSpec description;
    description.name = "Push";
    description.resources = { body() };
    auto const push = skills.add<PushJointSkill>(std::move(description));
    skills.request(push);
    skills.update(context);
    // The group fails: the robot puts it in its safe state at the next step.
    robot.resources().fail("body");
    EXPECT_NO_THROW(robot.step(robotik::Seconds(0.01)));
}

// -----------------------------------------------------------------------------
//! The robot of Reception: "body" holds every joint, "head" some of them.
TEST_F(GuardedJoints, AGroupInsideAnotherOneIsArbitrated)
{
    std::string const joint = robot.robot().joints().name(0);
    robot.addActuator<robotik::JointGroup>("head", std::vector{ joint });
    auto const add = [this](char const* p_name, char const* p_group, int p_rank)
    {
        robotik::SkillSpec description;
        description.name = p_name;
        description.resources = { robot.resources().require(p_group) };
        description.priority = p_rank;
        return skills.add<PushJointSkill>(std::move(description));
    };
    auto const look = add("LookAt", "head", 1);
    auto const wave = add("Wave", "body", 0);
    auto const home = add("Home", "body", 2);

    // The holder of the head moves its joint, though "body" was added first.
    skills.request(look);
    skills.request(wave);
    EXPECT_NO_THROW(skills.update(context));
    EXPECT_EQ(skills.state(look), SkillState::Running);
    EXPECT_EQ(skills.reason(wave), SkillReason::Busy);
    // A higher priority on the body takes the head too.
    skills.request(home);
    EXPECT_NO_THROW(skills.update(context));
    EXPECT_EQ(skills.state(home), SkillState::Running);
    EXPECT_EQ(skills.state(look), SkillState::Waiting);
}

// -----------------------------------------------------------------------------
TEST_F(GuardedJoints, AStopHoldsAgainTheMotorThatWorksAgain)
{
    robotik::SkillSpec description;
    description.name = "Stop";
    description.resources = { body() };
    description.urgent = true;
    skills.request(skills.add<robotik::StopSkill>(std::move(description)));
    skills.update(context);
    // A fault cuts the motor, as Motor::disable does.
    auto& joints = robot.robot().joints();
    {
        // What the runtime does for a failed actuator, whoever holds it.
        robotik::ResourceId const failed = body().id;
        robot.resources().fail(failed);
        robotik::RuntimeInternals::secure(robot);
        robot.resources().restore(failed);
    }
    skills.update(context);
    EXPECT_EQ(joints.mode(0), robotik::JointMode::Position);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, MoveJointWaitsForTheJointToSlowDown)
{
    std::string const joint = robot.robot().joints().name(0);
    robotik::MoveJointSkill settle(joint, robotik::Radians(0.5));
    robotik::MoveJointSkill pass(
        joint,
        robotik::Radians(0.5),
        robotik::Radians(1e-2),
        robotik::AngularVelocity(std::numeric_limits<double>::infinity()));
    settle.reset();
    pass.reset();
    robotik::RuntimeInternals::measureJoint(
        robot,
        robot.robot().joints().requireRevolute(0),
        robotik::Radians(0.5),
        robotik::AngularVelocity(1.0)); // on the target, still at 1 rad/s
    EXPECT_EQ(settle.tick(context, context.dt), Status::RUNNING);
    EXPECT_EQ(pass.tick(context, context.dt), Status::SUCCESS);
    robotik::RuntimeInternals::measureJoint(
        robot,
        robot.robot().joints().requireRevolute(0),
        robotik::Radians(0.5),
        robotik::AngularVelocity(0.01));
    EXPECT_EQ(settle.tick(context, context.dt), Status::SUCCESS);
}

// -----------------------------------------------------------------------------
TEST_F(SchedulerTest, AFailedSkillStopsTheHardwareBeforeItGivesItBack)
{
    // It drives, then finds that it is lost: the arm still moves.
    class Lost final: public robotik::Skill
    {
    public:

        // ---------------------------------------------------------------------
        Status tick(robotik::RobotContext&, robotik::Seconds) override
        {
            return fail("lost", "no target");
        }
        // ---------------------------------------------------------------------
        void cancel(robotik::RobotContext&) override
        {
            ++cancels;
        }
        // ---------------------------------------------------------------------
        Status stopping(robotik::RobotContext&, robotik::Seconds) override
        {
            return ++brakes < 3 ? Status::RUNNING : Status::SUCCESS;
        }

        int cancels = 0;
        int brakes = 0;
    };
    auto const id = skills.add<Lost>(describe("Drive", { arm() }));
    auto const& skill = static_cast<Lost const&>(skills.skill(id));
    skills.request(id);
    update();
    EXPECT_EQ(skills.state(id), SkillState::Stopping);
    EXPECT_EQ(skills.holder(arm().id), id) << "it still slows down";
    update(3);
    EXPECT_EQ(skill.cancels, 1);
    EXPECT_EQ(skill.brakes, 3);
    EXPECT_EQ(skills.state(id), SkillState::Failed);
    EXPECT_EQ(skills.reason(id), SkillReason::Failed);
    EXPECT_EQ(skill.failure().code, "lost");
    EXPECT_EQ(skills.holder(arm().id), robotik::NO_SKILL);
}

// -----------------------------------------------------------------------------
//! A skill learns its robot when it is added, one time for all its runs.
TEST(SkillPrepare, TheSchedulerCallsItOnceBeforeTheRuns)
{
    class Prepared final: public robotik::Skill
    {
    public:

        // -----------------------------------------------------------------------------
        void prepare(robotik::Robot const& p_robot) override
        {
            ++prepared;
            EXPECT_EQ(resets, 0) << "before any run";
            EXPECT_GT(p_robot.joints().countJoints(), 0U);
        }
        // -----------------------------------------------------------------------------
        void reset() override
        {
            ++resets;
        }
        // -----------------------------------------------------------------------------
        Status tick(robotik::RobotContext&, robotik::Seconds) override
        {
            return Status::SUCCESS;
        }

        int prepared = 0;
        int resets = 0;
    };

    robotik::RobotRuntime robot(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    robotik::SkillScheduler skills(robot.resources());
    skills.useRobots([&robot](std::string const&) { return &robot.robot(); });
    auto owned = std::make_unique<Prepared>();
    Prepared const& skill = *owned;
    robotik::SkillId const id =
        skills.add({ .name = "Prepared" }, std::move(owned));
    EXPECT_EQ(skill.prepared, 1);
    robotik::Beliefs beliefs;
    robotik::RobotContext context{ { beliefs }, robot.robot() };
    for (int run = 1; run <= 2; ++run)
    {
        skills.request(id);
        skills.update(context);
        EXPECT_EQ(skills.state(id), robotik::SkillState::Succeeded);
        EXPECT_EQ(skill.resets, run);
    }
    EXPECT_EQ(skill.prepared, 1);
}
