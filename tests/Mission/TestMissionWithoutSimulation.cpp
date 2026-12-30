// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A mission on real robots: a team with a driver, without physics, ECS
// world, story nor scenario. The skills run, the beliefs stay empty of
// truth, and a person talks to the robot through its microphone.

#include "RobotIK/Mission/Run.hpp"
#include "main.hpp"

#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"
#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace robotik::literals;

// ****************************************************************************
//! A driver without hardware: each joint reaches its target at once, as a
//! perfect servo. What a real driver measures, in a test.
// ****************************************************************************
class ServoDriver final: public robotik::RobotBackend
{
public:

    // -------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}

    // -------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}

    // -------------------------------------------------------------------------
    void write(robotik::RobotIo&, robotik::Seconds) noexcept override
    {
        ++writes;
    }

    // -------------------------------------------------------------------------
    void read(robotik::RobotIo& p_io) noexcept override
    {
        for (robotik::JointId id = 0; id < p_io.countJoints(); ++id)
        {
            if (!p_io.isPrismatic(id) &&
                p_io.mode(id) != robotik::JointMode::Disabled)
            {
                p_io.measureJoint(robotik::Revolute{ id },
                                  robotik::Radians(p_io.target(id)),
                                  robotik::AngularVelocity(0.0));
            }
        }
    }

    // -------------------------------------------------------------------------
    [[nodiscard]] Health health() const noexcept override
    {
        return link ? Health{} : Health{ false, "link lost" };
    }

    bool link = true; //!< A test cuts it.
    int writes = 0;   //!< Commands sent to the robot.
};

// ****************************************************************************
//! A skill that never ends and counts its ticks.
// ****************************************************************************
class CountTicks final: public robotik::Skill
{
public:

    // -------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext&, robotik::Seconds p_dt) override
    {
        ++ticks;
        last_dt = p_dt;
        return robotik::Status::RUNNING;
    }

    int ticks = 0;                //!< Ticks since the start.
    robotik::Seconds last_dt{};   //!< Time given to the last tick.
};

// -----------------------------------------------------------------------------
//! A team of one arm, with a driver and a joint group.
static robotik::RobotRuntime& addArm(robotik::RoboticCell& p_team)
{
    robotik::RobotRuntime& arm = p_team.addRobot(
        "arm", repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    arm.addActuator<robotik::JointGroup>("joints");
    return arm;
}

// -----------------------------------------------------------------------------
TEST(MissionWithoutSimulation, TwoJobsUseOneCellWithoutRewindingTheDriver)
{
    robotik::RoboticCell cell;
    auto driver = std::make_unique<ServoDriver>();
    ServoDriver const& servo = *driver;
    addArm(cell).connect(std::move(driver));
    cell.activate();

    for (int job = 0; job != 2; ++job)
    {
        auto const before = cell.time();
        int const writes = servo.writes;
        robotik::Mission mission(cell, {});
        mission.update(0.01_s);
        EXPECT_EQ(cell.time(), before);
        EXPECT_EQ(servo.writes, writes);

        ASSERT_EQ(cell.step(0.01_s), robotik::RobotRuntime::StepStatus::OK);
        mission.afterStep();
        mission.reset();
        EXPECT_EQ(cell.time(), before + 0.01_s);
        EXPECT_EQ(servo.writes, writes + 1);
    }
}

// -----------------------------------------------------------------------------
TEST(MissionWithoutSimulation, AnInstantActionOnlyRunsWhenScheduled)
{
    std::vector<std::string> visits;
    robotik::RoboticCell team;
    team.activate();
    robotik::Mission mission(team, {});
    auto& skills = mission.skills();
    skills.add({ .name = "Visit(?place)" },
               robotik::instantAction([&visits](robotik::Args p_args)
               {
                   visits.push_back(p_args[0]);
                   return p_args[0] != "closed";
               }));

    // Validation and binding must have no observable effect.
    EXPECT_TRUE(skills.canObtain("Visit(hall)"));
    auto const hall = skills.obtain("Visit(hall)");
    auto const closed = skills.obtain("Visit(closed)");
    ASSERT_NE(hall, robotik::NO_SKILL);
    ASSERT_NE(closed, robotik::NO_SKILL);
    EXPECT_TRUE(visits.empty());

    EXPECT_EQ(robotik::run(mission, hall, 1.0_s),
              robotik::SkillState::Succeeded);
    EXPECT_EQ(robotik::run(mission, closed, 1.0_s),
              robotik::SkillState::Failed);
    EXPECT_EQ(robotik::run(mission, hall, 1.0_s),
              robotik::SkillState::Succeeded);
    EXPECT_EQ(visits, (std::vector<std::string>{ "hall", "closed", "hall" }));
    EXPECT_THROW((void)robotik::instantAction({}), std::invalid_argument);
}

// -----------------------------------------------------------------------------
TEST(MissionWithoutSimulation, AnInstantActionSaysWhyItFailed)
{
    robotik::RoboticCell team;
    team.activate();
    robotik::Mission mission(team, {});
    auto const open = mission.skills().add(
        { .name = "Open" },
        robotik::instantAction(
            [](robotik::Args) -> robotik::Result<void>
            { return robotik::failure("the lock is jammed"); })({}));
    EXPECT_EQ(robotik::run(mission, open, 1.0_s), robotik::SkillState::Failed);
    EXPECT_EQ(mission.skills().trace().back().failure.why,
              "the lock is jammed");
}

// -----------------------------------------------------------------------------
TEST(MissionWithoutSimulation, ASkillRunsOnARobotWithoutPhysics)
{
    robotik::RoboticCell team;
    robotik::RobotRuntime& arm = addArm(team);
    arm.connect(std::make_unique<ServoDriver>());
    ASSERT_EQ(arm.physics(), nullptr) << "a driver is not a simulator";

    robotik::MissionSpec spec;
    spec.id = "bench";
    team.activate();
    robotik::Mission mission(team, spec);
    robotik::SkillId const raise =
        mission.skills().add<robotik::MoveJointSkill>(
            { .name = "Raise",
              .resources = { team.resources().require("joints") } },
            "revolute_joint",
            0.5_rad);
    mission.start();

    EXPECT_EQ(robotik::run(mission, raise, 5.0_s),
              robotik::SkillState::Succeeded);
    robotik::Revolute const joint =
        arm.robot().joints().requireRevolute("revolute_joint");
    EXPECT_NEAR(arm.robot().joints().position(joint).value(), 0.5, 0.02);
    EXPECT_EQ(mission.requireQuery("skill_succeeded", { "Raise" }), 1.0);
    // Home and Stop are there, as in a simulation.
    EXPECT_NE(mission.skills().find("Home"), robotik::NO_SKILL);
    EXPECT_NE(mission.skills().find("Stop"), robotik::NO_SKILL);
    // Nothing put the truth into the beliefs.
    EXPECT_TRUE(mission.beliefs().objects().empty());
    EXPECT_THROW((void)mission.requireQuery("inside", { "a", "b" }),
                 std::invalid_argument)
        << "the truth queries belong to the simulated cell";
}

// -----------------------------------------------------------------------------
TEST(MissionWithoutSimulation, TheRobotsMoveAtEachStepAndDecideAtTheirPeriod)
{
    for (double const period : { 0.0, 0.05 })
    {
        robotik::RoboticCell team;
        robotik::RobotRuntime& arm = addArm(team);
        auto driver = std::make_unique<ServoDriver>();
        ServoDriver const& servo = *driver;
        arm.connect(std::move(driver));
        robotik::MissionSpec spec;
        spec.id = "bench";
        spec.controller.decision_period = robotik::Seconds(period);
        team.activate();
        robotik::Mission mission(team, spec);
        auto skill = std::make_unique<CountTicks>();
        CountTicks const& counter = *skill;
        robotik::SkillId const id = mission.skills().add({ .name = "Count" }, std::move(skill));
        mission.start();
        mission.skills().request(id);
        int const writes_before = servo.writes;
        for (int i = 0; i < 100; ++i)
        {
            ASSERT_EQ(robotik::stepMission(mission, 0.01_s),
                      robotik::RobotRuntime::StepStatus::OK);
        }

        // The commands go to the robot at each step, whatever the period.
        EXPECT_EQ(servo.writes - writes_before, 100) << "period " << period;
        // So does the skill that makes them: only the choice of the skill
        // waits for the period.
        EXPECT_EQ(counter.ticks, 100) << "period " << period;
        EXPECT_NEAR(counter.last_dt.value(), 0.01, 1e-9);
    }

    // A negative period is a mistake in the code.
    robotik::RoboticCell team;
    addArm(team).connect(std::make_unique<ServoDriver>());
    robotik::MissionSpec spec;
    spec.controller.decision_period = robotik::Seconds(-0.1);
    EXPECT_THROW(robotik::Mission(team, spec), std::invalid_argument);
}

// -----------------------------------------------------------------------------
TEST(MissionWithoutSimulation, AStepSaysWhenARobotIsLost)
{
    robotik::RoboticCell team;
    robotik::RobotRuntime& arm = addArm(team);
    auto owned = std::make_unique<ServoDriver>();
    ServoDriver& driver = *owned;
    arm.connect(std::move(owned));
    robotik::MissionSpec spec;
    spec.id = "bench";
    team.activate();
    robotik::Mission mission(team, spec);

    EXPECT_EQ(robotik::stepMission(mission, 0.01_s),
              robotik::RobotRuntime::StepStatus::OK);
    driver.link = false;
    EXPECT_EQ(robotik::stepMission(mission, 0.01_s),
              robotik::RobotRuntime::StepStatus::UNHEALTHY);
    driver.link = true;
    EXPECT_EQ(robotik::stepMission(mission, 0.01_s),
              robotik::RobotRuntime::StepStatus::OK);
}

// ****************************************************************************
//! A camera driver that gives a grey picture at each capture.
// ****************************************************************************
class GreyPictures final: public robotik::FrameSource
{
public:

    // -------------------------------------------------------------------------
    bool capture(robotik::Camera const& p_camera, robotik::CameraFrame& p_frame) noexcept override
    {
        auto const& intrinsics = p_camera.intrinsics();
        p_frame.rgb.resize(intrinsics.width, intrinsics.height, robotik::PixelFormat::RGB8);
        return true;
    }
};

// ****************************************************************************
//! A detector that counts the pictures it gets.
// ****************************************************************************
class CountingDetector final: public robotik::CameraDetector
{
public:

    // -------------------------------------------------------------------------
    explicit CountingDetector(int& p_runs) : m_runs(p_runs) {}

    // -------------------------------------------------------------------------
    void detect(robotik::CameraFrame const&, robotik::Detections&) override
    {
        ++m_runs;
    }

private:

    int& m_runs;
};

// -----------------------------------------------------------------------------
TEST(MissionWithoutSimulation, TheDetectorsRunAfterTheStepOfTheRobots)
{
    robotik::RoboticCell team;
    robotik::RobotRuntime& arm = addArm(team);
    robotik::CameraDesc desc;
    desc.frequency = robotik::Frequency(100.0); // a picture at each step
    auto& camera = arm.addSensor<robotik::Camera>("camera", desc);
    GreyPictures pictures;
    camera.setSource(&pictures);
    arm.connect(std::make_unique<ServoDriver>());
    robotik::MissionSpec spec;
    spec.id = "bench";
    team.activate();
    robotik::Mission mission(team, spec);
    int runs = 0;
    mission.perception().add<CountingDetector>(runs);
    mission.start();

    // The step of the robots takes the picture but runs no detector: a
    // slow detector does not delay the motors.
    team.step(0.01_s);
    EXPECT_GT(camera.countSamples(), 0U);
    EXPECT_EQ(runs, 0);

    // Finish this same cycle without sending another command.
    mission.afterStep();
    EXPECT_EQ(runs, 1);
    EXPECT_EQ(mission.diagnostics().detection_camera, &camera);
}

// -----------------------------------------------------------------------------
TEST(MissionWithoutSimulation, APersonTalksThroughTheMicrophone)
{
    robotik::RoboticCell team;
    robotik::RobotRuntime& arm = addArm(team);
    robotik::Microphone& ear =
        arm.addSensor<robotik::Microphone>("ear", robotik::MicrophoneDesc{});
    arm.addActuator<robotik::Speaker>("voice");
    arm.connect(std::make_unique<ServoDriver>());

    robotik::MissionSpec spec;
    spec.id = "hall";
    spec.dialog = robotik::DialogSpec{};
    spec.dialog->script = { { .heard = "Go home", .call = "home" } };
    team.activate();
    robotik::Mission mission(team, spec);
    mission.start();
    EXPECT_EQ(mission.dialog().robot(), "arm");

    // A speech recognizer gives the words to the microphone (here, the
    // test); the dialog hears them and launches the skill Home.
    ear.hear(robotik::Microphone::Heard{ .time = team.time(),
                                         .speaker = "visitor",
                                         .id = "s1",
                                         .text = "Go home",
                                         .to = {},
                                         .tells = {},
                                         .asks = {} });
    auto* voice = arm.robot().actuators().findFirst<robotik::Speaker>();
    ASSERT_NE(voice, nullptr);
    std::vector<std::string> said;
    for (int i = 0; i < 200 && said.empty(); ++i)
    {
        robotik::stepMission(mission, 0.01_s);
        for (robotik::Speaker::Sentence const& sentence : voice->takeSaid())
        {
            said.push_back(sentence.text);
        }
    }
    ASSERT_FALSE(said.empty()) << "the robot answered nothing";
    for (int i = 0; i < 10; ++i)
    {
        robotik::stepMission(mission, 0.01_s);
    }
    EXPECT_EQ(mission.requireQuery("skill_started", { "Home" }), 1.0)
        << said.front();
}

// -----------------------------------------------------------------------------
//! A skill speaks: the answer of the dialog waits for its end. It does not
//! stop the mission, nor cut the words.
TEST(MissionWithoutSimulation, TheAnswerWaitsForTheSkillThatSpeaks)
{
    robotik::RoboticCell team;
    robotik::RobotRuntime& arm = addArm(team);
    robotik::Microphone& ear =
        arm.addSensor<robotik::Microphone>("ear", robotik::MicrophoneDesc{});
    auto& voice = arm.addActuator<robotik::Speaker>("voice");
    arm.connect(std::make_unique<ServoDriver>());

    robotik::MissionSpec spec;
    spec.id = "hall";
    spec.dialog = robotik::DialogSpec{};
    spec.dialog->script = { { .heard = "Go home", .call = "home" } };
    team.activate();
    robotik::Mission mission(team, spec);
    mission.start();
    auto speech = team.resources().acquire(
        { team.resources().require("voice") }, 7U);
    ASSERT_TRUE(speech);
    ear.hear(robotik::Microphone::Heard{ .time = team.time(),
                                         .speaker = "visitor",
                                         .id = "s1",
                                         .text = "Go home",
                                         .to = {},
                                         .tells = {},
                                         .asks = {} });
    for (int i = 0; i < 200; ++i)
    {
        ASSERT_NO_THROW(robotik::stepMission(mission, 0.01_s));
    }
    EXPECT_FALSE(voice.hasSaid());
    EXPECT_FALSE(mission.dialog().isIdle(mission));

    speech.release();
    robotik::stepMission(mission, 0.01_s);
    auto const said = voice.takeSaid();
    ASSERT_EQ(said.size(), 1U);
    EXPECT_EQ(said[0].id, "acknowledge");
    EXPECT_GT(said[0].time.value(), 1.9) << "when it is said, not decided";
}
