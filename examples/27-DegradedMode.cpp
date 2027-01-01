// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 27-DegradedMode.cpp
//! A robot that welcomes people still does it without its voice, its eye or its
//! arm.
//!
//! In lesson 14 the whole arm failed and the work stopped. A robot has several
//! devices, and one that fails must not stop the others. The program then does
//! another thing, which it can still do:
//!
//! | Fault | Who sees it | What the robot does |
//! |-------|-------------|---------------------|
//! | The camera gives no new picture | The age of the last one | It looks in front of it and asks the person to come there |
//! | The loudspeaker is silent | The program that speaks | It greets with a large gesture |
//! | A motor of the arm is too hot | The driver | It lets its arm rest, and says so |
//!
//! The driver, the pictures and the loudspeaker are simulated in this file.
// ****************************************************************************

#include "robots/Greeter.hpp"

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/Run.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include "Lesson.hpp"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using namespace robotik::literals;

// ****************************************************************************
//! The motors: each joint goes to its target at 1.5 rad/s at most. The one of
//! the shoulder can be too hot.
// ****************************************************************************
class Motors final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    //! Heats the motor of the shoulder, or lets it cool.
    void heat(bool p_hot)
    {
        m_hot = p_hot;
    }

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo& p_io) override
    {
        m_shoulder = p_io.requireRevolute("shoulder");
    }

    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}

    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo&, robotik::Seconds p_dt) noexcept override
    {
        m_dt = p_dt.value();
    }

    // -----------------------------------------------------------------------------
    // The fault is said for one motor. `health` would say that the whole robot is
    // lost, and its voice and its neck would stop too.
    void read(robotik::RobotIo& p_io) noexcept override
    {
        for (robotik::JointId id = 0; id < p_io.countJoints(); ++id)
        {
            double const angle = p_io.position(id);
            double step = 0.0;
            if (robotik::isPositionMode(p_io.mode(id)))
            {
                double const most = 1.5 * m_dt;
                step = std::clamp(p_io.target(id) - angle, -most, most);
            }
            p_io.measureJoint(id, angle + step, m_dt > 0.0 ? step / m_dt : 0.0);
        }
        p_io.measureFault(m_shoulder.id(), m_hot ? "too hot" : "");
    }

private:

    robotik::Revolute m_shoulder; //!< Joint of the motor that heats.
    double m_dt = 0.0;            //!< Duration of the period (s).
    bool m_hot = false;           //!< True while the motor is too hot.
};

// ****************************************************************************
//! The camera driver. It gives a grey picture, or none when it is frozen.
// ****************************************************************************
class Pictures final: public robotik::FrameSource
{
public:

    // -----------------------------------------------------------------------------
    //! Stops the pictures, or starts them again.
    void freeze(bool p_frozen)
    {
        m_frozen = p_frozen;
    }

    // -----------------------------------------------------------------------------
    // False says that there is no new picture: the camera keeps the last one, with
    // its time. Never give an old picture as a new one.
    bool capture(robotik::Camera const&,
                 robotik::CameraFrame& p_frame) noexcept override
    {
        if (!m_frozen)
        {
            p_frame.rgb.resize(p_frame.intrinsics.width,
                               p_frame.intrinsics.height,
                               robotik::PixelFormat::RGB8);
        }
        return !m_frozen;
    }

private:

    bool m_frozen = false;
};

// ****************************************************************************
//! Says a sentence, and ends with its last word.
// ****************************************************************************
class Say final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_voice Loudspeaker. It must live longer than the skill.
    //! @param p_text The words.
    Say(robotik::Speaker& p_voice, std::string p_text)
        : m_voice(p_voice), m_text(std::move(p_text))
    {
    }

    // -----------------------------------------------------------------------------
    //! Before each run.
    void reset() override
    {
        m_started = false;
    }

    // -----------------------------------------------------------------------------
    //! One step: start to speak, then wait for the end.
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds) override
    {
        if (!m_started)
        {
            m_started = true;
            m_voice.say("sentence", m_text, "", p_context.time);
        }
        return m_voice.isSpeaking(p_context.time) ? robotik::Status::RUNNING
                                                  : robotik::Status::SUCCESS;
    }

    // -----------------------------------------------------------------------------
    //! The words stop at once.
    void cancel(robotik::RobotContext& p_context) override
    {
        m_voice.disable(p_context.robot);
    }

private:

    robotik::Speaker& m_voice;
    std::string m_text;
    bool m_started = false; //!< True after the first step of a run.
};

// ****************************************************************************
//! What the robot can do. Each skill needs one device only: this is why a fault
//! of a device stops one skill, and not the others.
// ****************************************************************************
struct Abilities
{
    robotik::SkillId look;   //!< Head: to the person.
    robotik::SkillId front;  //!< Head: in front of the robot.
    robotik::SkillId hello;  //!< Voice: the usual words.
    robotik::SkillId invite; //!< Voice: when the robot does not see.
    robotik::SkillId excuse; //!< Voice: when the arm does not work.
    robotik::SkillId wave;   //!< Arm: a small gesture.
    robotik::SkillId salute; //!< Arm: a large gesture, without words.
    robotik::SkillId lower;  //!< Arm: down.
};

// -----------------------------------------------------------------------------
//! Adds a sentence to the mission.
static robotik::SkillId addSentence(robotik::Mission& p_mission,
                                    robots::greeter::View const& p_greeter,
                                    std::string p_name,
                                    std::string p_text)
{
    robotik::SkillSpec spec;
    spec.name = std::move(p_name);
    // The skills that move joints reserve their device by themselves. This one is
    // ours: say what it needs.
    spec.resources = { p_greeter.robot().resources().require("voice") };
    return p_mission.skills().add<Say>(
        std::move(spec), p_greeter.voice(), std::move(p_text));
}

// -----------------------------------------------------------------------------
//! Adds all the skills. The resources of the robot are those of its world file:
//! `gaze` has the neck, `arm` has the shoulder and the elbow.
static Abilities prepare(robotik::Mission& p_mission,
                         robots::greeter::View const& p_greeter)
{
    robotik::SkillScheduler& skills = p_mission.skills();
    Abilities can{};
    can.look = skills.add<robotik::MoveJointSkill>(
        { .name = "Look" }, p_greeter.neck(), 0.5_rad);
    can.front = skills.add<robotik::MoveJointSkill>(
        { .name = "LookInFront" }, p_greeter.neck(), 0.0_rad);
    can.hello = addSentence(p_mission, p_greeter, "Hello", "Hello, welcome.");
    can.invite = addSentence(p_mission,
                             p_greeter,
                             "Invite",
                             "Hello. I do not see you. Please come here.");
    can.excuse = addSentence(
        p_mission, p_greeter, "Excuse", "Hello, welcome. My arm is at rest.");
    can.wave = skills.add<robotik::MoveJointSkill>(
        { .name = "Wave" }, p_greeter.elbow(), -0.8_rad);
    robotik::JointPosture large;
    large.set("shoulder", -1.2_rad);
    large.set("elbow", -0.8_rad);
    can.salute =
        skills.add<robotik::MoveJointsSkill>({ .name = "Salute" }, large);
    robotik::JointPosture down;
    down.set("shoulder", 0.0_rad);
    down.set("elbow", 0.0_rad);
    can.lower =
        skills.add<robotik::MoveJointsSkill>({ .name = "LowerArm" }, down);
    return can;
}

// -----------------------------------------------------------------------------
//! Chooses how to welcome a person with the devices that work now. This is the
//! degraded mode: no state to enter nor to leave, only this question, asked
//! before each welcome. When the device works again, the answer changes back.
static std::vector<robotik::SkillId>
choose(robotik::RoboticCell const& p_cell,
       robots::greeter::View const& p_greeter,
       Abilities const& p_can)
{
    // The camera does not say that it is broken. Its pictures only become old:
    // it gives 15 per second, so 0.3 s is more than four pictures missing.
    bool const sees =
        robotik::isFresh(p_greeter.eye().frame(), p_cell.time(), 0.3_s);
    robotik::ResourceManager const& devices = p_greeter.robot().resources();
    bool const speaks = devices.isAvailable("voice");
    bool const moves = devices.isAvailable("arm");

    std::vector<robotik::SkillId> chosen;
    chosen.push_back(sees ? p_can.look : p_can.front);
    if (speaks)
    {
        // One sentence at a time. The person must come first: without this, the
        // robot speaks to nobody.
        chosen.push_back(!sees   ? p_can.invite
                         : moves ? p_can.hello
                                 : p_can.excuse);
    }
    if (moves)
    {
        chosen.push_back(speaks ? p_can.wave : p_can.salute);
    }
    return chosen;
}

// -----------------------------------------------------------------------------
//! @return True when a run is over, well or not.
static bool isOver(robotik::SkillState p_state)
{
    return p_state == robotik::SkillState::Succeeded ||
           p_state == robotik::SkillState::Failed ||
           p_state == robotik::SkillState::Cancelled;
}

// -----------------------------------------------------------------------------
//! Prints the words of the robot. A program that speaks reads them here.
static void speak(robotik::Speaker& p_voice)
{
    for (robotik::Speaker::Sentence const& sentence : p_voice.takeSaid())
    {
        std::cout << "  \"" << sentence.text << "\"\n";
    }
}

// -----------------------------------------------------------------------------
//! Runs skills together until the last one ends, 10 s at most.
//! @param p_heat_at Period when the motor of the shoulder becomes too hot, or -1.
//! @return How each one ended, in the order of @p p_skills.
static std::vector<robotik::SkillState>
play(robotik::Mission& p_mission,
     robots::greeter::View const& p_greeter,
     std::vector<robotik::SkillId> const& p_skills,
     Motors& p_motors,
     int p_heat_at = -1)
{
    robotik::SkillScheduler& skills = p_mission.skills();
    std::vector<robotik::RunId> runs;
    for (robotik::SkillId const skill : p_skills)
    {
        runs.push_back(skills.request(skill));
    }
    for (int period = 0; period < 1000; ++period)
    {
        if (period == p_heat_at)
        {
            p_motors.heat(true);
        }
        robotik::stepMission(p_mission, 0.01_s);
        speak(p_greeter.voice());
        if (std::ranges::all_of(runs,
                                [&skills](robotik::RunId p_run)
                                { return isOver(skills.state(p_run)); }))
        {
            break;
        }
    }
    std::vector<robotik::SkillState> ends;
    for (robotik::RunId const run : runs)
    {
        ends.push_back(skills.state(run));
        std::cout << "  " << robotik::toString(ends.back()) << '\n';
    }
    return ends;
}

// -----------------------------------------------------------------------------
//! Welcomes a person with what works now.
//! @param p_expected The skills that this lesson expects.
//! @return True when the robot chose them, and all succeeded.
static bool welcome(char const* p_when,
                    robotik::Mission& p_mission,
                    robots::greeter::View const& p_greeter,
                    Abilities const& p_can,
                    Motors& p_motors,
                    std::vector<robotik::SkillId> const& p_expected)
{
    std::cout << p_when << '\n';
    std::vector<robotik::SkillId> const chosen =
        choose(p_mission.cell(), p_greeter, p_can);
    std::vector<robotik::SkillState> const ends =
        play(p_mission, p_greeter, chosen, p_motors);
    bool const done = std::ranges::all_of(
        ends,
        [](robotik::SkillState p_end)
        { return p_end == robotik::SkillState::Succeeded; });
    // The arm goes down before the next person, if it can.
    if (p_greeter.robot().resources().isAvailable("arm"))
    {
        robotik::run(p_mission, p_can.lower, 10.0_s);
    }
    return done && chosen == p_expected;
}

// -----------------------------------------------------------------------------
//! Lets the time pass without work.
static void wait(robotik::Mission& p_mission, int p_periods)
{
    for (int period = 0; period < p_periods; ++period)
    {
        robotik::stepMission(p_mission, 0.01_s);
    }
}

// -----------------------------------------------------------------------------
static int example()
{
    // Step 1: the robot, its drivers and its skills.
    Pictures pictures; // before the cell: the camera keeps a pointer to it
    robotik::RoboticCell cell;
    std::unique_ptr<Motors> driver = std::make_unique<Motors>();
    Motors& motors = *driver;
    robots::greeter::View const greeter =
        robotik::require(robots::greeter::create(cell, std::move(driver)));
    greeter.hold();
    for (robotik::Camera& camera : cell.requireRuntime(robots::greeter::ID)
                                       .sensors()
                                       .each<robotik::Camera>())
    {
        camera.setSource(&pictures);
    }
    robotik::require(cell.activate());
    robotik::Mission mission(cell, {});
    Abilities const can = prepare(mission, greeter);
    mission.start();
    wait(mission, 20); // the first picture

    // Step 2: all works. The three devices work at the same time.
    bool right = welcome("All works",
                         mission,
                         greeter,
                         can,
                         motors,
                         { can.look, can.hello, can.wave });

    // Step 3: the motor of the shoulder becomes too hot in the middle of a
    // welcome. The gesture fails; the head and the voice finish.
    std::cout << "The arm stops during a welcome\n";
    right = robotik::run(mission, can.front, 10.0_s) ==
                robotik::SkillState::Succeeded &&
            right;
    std::vector<robotik::SkillState> const ends =
        play(mission, greeter, { can.look, can.hello, can.wave }, motors, 10);
    for (std::string const& fault : cell.describeFaults())
    {
        std::cout << "  " << fault << '\n';
    }
    right = right && ends[0] == robotik::SkillState::Succeeded &&
            ends[1] == robotik::SkillState::Succeeded &&
            ends[2] == robotik::SkillState::Failed;

    // Step 4: the next person. The program knows that the arm does not work, and
    // does not try it.
    right = welcome("The arm is too hot",
                    mission,
                    greeter,
                    can,
                    motors,
                    { can.look, can.excuse }) &&
            right;
    motors.heat(false);
    wait(mission, 10);

    // Step 5: the program that speaks does not answer. The runtime cannot know it:
    // your program says it, with the name of the resource.
    cell.resources().fail("voice");
    right = welcome("The voice is broken",
                    mission,
                    greeter,
                    can,
                    motors,
                    { can.look, can.salute }) &&
            right;
    cell.resources().restore("voice");

    // Step 6: the camera gives no new picture.
    pictures.freeze(true);
    wait(mission, 50);
    right = welcome("The camera is frozen",
                    mission,
                    greeter,
                    can,
                    motors,
                    { can.front, can.invite, can.wave }) &&
            right;
    pictures.freeze(false);
    wait(mission, 20);

    // Step 7: all is repaired. The first choice is back, without a line for it.
    right = welcome("All works again",
                    mission,
                    greeter,
                    can,
                    motors,
                    { can.look, can.hello, can.wave }) &&
            right;
    return right ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
