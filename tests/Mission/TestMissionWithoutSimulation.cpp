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
#include "RobotIK/Mission/MissionLogic.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace robotik::literals;

// ****************************************************************************
//! A driver without hardware: each joint reaches its target at once, as a
//! perfect servo. What a real driver measures, in a test.
// ****************************************************************************
class ServoDriver: public robotik::RobotBackend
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
        p_io.followPositionTargets();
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

    int ticks = 0;              //!< Ticks since the start.
    robotik::Seconds last_dt{}; //!< Time given to the last tick.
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
    robotik::require(cell.activate());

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
TEST(MissionWithoutSimulation, OnlyARealRobotGetsAPlannerThread)
{
    for (bool const real : { true, false })
    {
        robotik::RoboticCell cell;
        robotik::RobotRuntime& arm = addArm(cell);
        if (real)
        {
            arm.connect(std::make_unique<ServoDriver>());
        }
        robotik::require(cell.activate());
        robotik::Mission mission(cell, {});
        mission.start();
        EXPECT_EQ(mission.requireContext().planner != nullptr, real);
    }
}

// -----------------------------------------------------------------------------
TEST(MissionWithoutSimulation, AnInstantActionOnlyRunsWhenScheduled)
{
    std::vector<std::string> visits;
    robotik::RoboticCell team;
    robotik::require(team.activate());
    robotik::Mission mission(team, {});
    auto& skills = mission.skills();
    skills.add({ .name = "Visit(?place)" },
               robotik::instantAction(
                   [&visits](robotik::Args p_args)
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
    robotik::require(team.activate());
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
    robotik::require(team.activate());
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
        robotik::require(team.activate());
        robotik::Mission mission(team, spec);
        auto skill = std::make_unique<CountTicks>();
        CountTicks const& counter = *skill;
        robotik::SkillId const id =
            mission.skills().add({ .name = "Count" }, std::move(skill));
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
    robotik::require(team.activate());
    robotik::Mission mission(team, spec);

    EXPECT_EQ(robotik::stepMission(mission, 0.01_s),
              robotik::RobotRuntime::StepStatus::OK);
    driver.link = false;
    EXPECT_EQ(robotik::stepMission(mission, 0.01_s),
              robotik::RobotRuntime::StepStatus::UNHEALTHY);
    driver.link = true;
    EXPECT_EQ(robotik::stepMission(mission, 0.01_s),
              robotik::RobotRuntime::StepStatus::UNHEALTHY);
    ASSERT_EQ(team.describeFaults().size(), 1U);
    EXPECT_NE(team.describeFaults()[0].find("acknowledge"), std::string::npos);
    robotik::require(team.acknowledge());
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
    bool capture(robotik::Camera const& p_camera,
                 robotik::CameraFrame& p_frame) noexcept override
    {
        auto const& intrinsics = p_camera.intrinsics();
        p_frame.rgb.resize(
            intrinsics.width, intrinsics.height, robotik::PixelFormat::RGB8);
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
    robotik::require(team.activate());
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

// ****************************************************************************
//! A camera whose pictures come late: each one shows an earlier instant.
// ****************************************************************************
class LatePictures final: public robotik::FrameSource
{
public:

    // -------------------------------------------------------------------------
    bool capture(robotik::Camera const& p_camera,
                 robotik::CameraFrame& p_frame) noexcept override
    {
        // The one asked at the previous capture, with what was true then.
        robotik::CameraFrame const asked = std::exchange(m_asked, p_frame);
        if (!std::exchange(m_ready, true))
        {
            return false;
        }
        p_frame.stamp = asked.stamp;
        p_frame.pose = asked.pose;
        p_frame.base = asked.base;
        auto const& intrinsics = p_camera.intrinsics();
        p_frame.rgb.resize(
            intrinsics.width, intrinsics.height, robotik::PixelFormat::RGB8);
        return true;
    }

private:

    robotik::CameraFrame m_asked;
    bool m_ready = false;
};

// ****************************************************************************
//! Sees one object at a fixed point of the optical frame.
// ****************************************************************************
class SeesOne final: public robotik::CameraDetector
{
public:

    // -------------------------------------------------------------------------
    SeesOne(std::string p_label, robotik::Vector3 p_at)
        : m_label(std::move(p_label)), m_at(p_at)
    {
    }

    // -------------------------------------------------------------------------
    void detect(robotik::CameraFrame const&,
                robotik::Detections& p_detections) override
    {
        robotik::Detection seen;
        seen.label = m_label;
        seen.confidence = 1.0F;
        seen.position = m_at;
        p_detections.items.push_back(seen);
    }

private:

    std::string m_label;
    robotik::Vector3 m_at;
};

// -----------------------------------------------------------------------------
TEST(MissionWithoutSimulation, EachCameraHasItsDetectorsAndItsOwnTime)
{
    robotik::RoboticCell cell;
    robotik::RobotRuntime& arm = addArm(cell);
    robotik::CameraDesc desc;
    desc.frequency = robotik::Frequency(100.0); // a picture at each step
    auto& fast = arm.addSensor<robotik::Camera>("fast", desc);
    auto& late = arm.addSensor<robotik::Camera>("late", desc);
    GreyPictures now;
    LatePictures before;
    fast.setSource(&now);
    late.setSource(&before);
    arm.connect(std::make_unique<ServoDriver>());
    robotik::require(cell.activate());

    robotik::MissionSpec spec;
    spec.perception.frame = robotik::BeliefFrame::World;
    robotik::Mission mission(cell, spec);
    mission.perception().add<SeesOne>("cup", robotik::Vector3(0.0, 0.0, 0.1));
    mission.perception("arm.late")
        .add<SeesOne>("bowl", robotik::Vector3(0.0, 0.0, 0.1));
    mission.start();
    mission.beliefs().add("cup", {}, {});
    mission.beliefs().add("bowl", {}, {});
    EXPECT_EQ(mission.findDetections(fast), nullptr) << "no picture yet";

    // The robot moves by 1 cm between two pictures.
    robotik::BaseState base;
    for (int i = 1; i <= 3; ++i)
    {
        base.pose.position.x = 0.01 * i;
        arm.measureBase(base);
        ASSERT_EQ(robotik::stepMission(mission, 0.01_s),
                  robotik::RobotRuntime::StepStatus::OK);
    }

    // What each camera saw, whatever the last one was.
    robotik::Detections const* const seen_now = mission.findDetections(fast);
    robotik::Detections const* const seen_late = mission.findDetections(late);
    ASSERT_NE(seen_now, nullptr);
    ASSERT_NE(seen_late, nullptr);
    EXPECT_EQ(seen_now->items.at(0).label, "cup");
    EXPECT_EQ(seen_late->items.at(0).label, "bowl");
    EXPECT_EQ(seen_late->camera_name, "late");
    EXPECT_NEAR((seen_now->stamp - seen_late->stamp).value(), 0.01, 1e-9);

    // The late picture is placed where the robot was, not where it is.
    EXPECT_NEAR(mission.beliefs().find("cup")->position.x, 0.03, 1e-9);
    EXPECT_NEAR(mission.beliefs().find("bowl")->position.x, 0.02, 1e-9);
}

// -----------------------------------------------------------------------------
TEST(MissionWithoutSimulation, DetectorsOfAnUnknownCameraStopTheStart)
{
    robotik::RoboticCell cell;
    addArm(cell).connect(std::make_unique<ServoDriver>());
    robotik::require(cell.activate());
    robotik::Mission mission(cell, {});
    int runs = 0;
    mission.perception("arm.nose").add<CountingDetector>(runs);
    EXPECT_THROW(mission.start(), std::invalid_argument);
}

// ****************************************************************************
//! A control law that ends when the joint is at its place.
// ****************************************************************************
class RaiseLogic final: public robotik::MissionLogic
{
public:

    // -------------------------------------------------------------------------
    void setup(robotik::Mission&) override
    {
        ++setups;
    }

    // -------------------------------------------------------------------------
    void reset(robotik::Seed) override
    {
        ++resets;
    }

    // -------------------------------------------------------------------------
    void act(robotik::RobotContext& p_context, robotik::Seconds) override
    {
        p_context.robot.joints().moveTo(0, 0.4);
    }

    // -------------------------------------------------------------------------
    [[nodiscard]] robotik::Status
    status(robotik::RobotContext const& p_context) const override
    {
        return p_context.robot.joints().position(0) > 0.3
                   ? robotik::Status::SUCCESS
                   : robotik::Status::RUNNING;
    }

    int setups = 0;
    int resets = 0;
};

// -----------------------------------------------------------------------------
TEST(MissionWithoutSimulation, TheLogicOfAProgramRunsOnTheRobots)
{
    robotik::RoboticCell cell;
    addArm(cell).connect(std::make_unique<ServoDriver>());
    robotik::require(cell.activate());
    robotik::Mission mission(cell, {});
    RaiseLogic logic;
    mission.useLogic(logic);
    EXPECT_EQ(logic.setups, 1);
    EXPECT_THROW(mission.useLogic(logic), std::logic_error) << "one logic";
    EXPECT_EQ(robotik::run(mission, 1.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(logic.resets, 1);
    EXPECT_NEAR(cell.robot().joints().position(0), 0.4, 1e-9);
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
    robotik::require(team.activate());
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
    robotik::require(team.activate());
    robotik::Mission mission(team, spec);
    mission.start();
    auto speech =
        team.resources().acquire({ team.resources().require("voice") });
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

// ****************************************************************************
//! A driver whose clock is blocked: the link repeats its last stamp.
// ****************************************************************************
class FrozenDriver final: public ServoDriver
{
public:

    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<robotik::Seconds> time() const noexcept override
    {
        return 0.0_s;
    }
};

// -----------------------------------------------------------------------------
TEST(MissionWithoutSimulation, ALoopDoesNotWaitForAStoppedClock)
{
    robotik::RoboticCell cell;
    addArm(cell).connect(std::make_unique<FrozenDriver>());
    robotik::require(cell.activate());
    robotik::Mission mission(cell, {});
    EXPECT_THROW(robotik::run(mission, 1.0_s), std::runtime_error);
}

// -----------------------------------------------------------------------------
TEST(RunClock, CountsOverTheResetsAndSeesAStoppedClock)
{
    robotik::RunClock clock(5.0_s);
    clock.read(7.0_s);
    clock.read(1.0_s); // a new episode, one second ago
    EXPECT_DOUBLE_EQ(clock.elapsed().value(), 3.0);
    for (std::size_t i = 0; i < robotik::RunClock::MAX_STILL_STEPS; ++i)
    {
        EXPECT_FALSE(clock.isStopped());
        clock.read(1.0_s);
    }
    EXPECT_TRUE(clock.isStopped());
}
