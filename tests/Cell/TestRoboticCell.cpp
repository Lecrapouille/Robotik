// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/RoboticCell.hpp"
#include "RobotIK/Hal/PhysicsWorld.hpp"
#include "RobotIK/Robot/Actuators.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

using namespace robotik::literals;

//! What the fake drivers did, in order.
using Log = std::vector<std::string>;

//! A driver without hardware that writes in a log what it is asked.
class LoggedDriver: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    LoggedDriver(Log& p_log, std::string p_name)
        : m_log(p_log), m_name(std::move(p_name))
    {
    }
    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo&, robotik::Seconds) noexcept override
    {
        m_log.push_back("write " + m_name);
    }
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo&) noexcept override
    {
        m_log.push_back("read " + m_name);
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] bool isSimulated() const noexcept override
    {
        return true;
    }

protected:

    Log& m_log;
    std::string m_name;
};

//! The driver of the first robot is also the physics the robots share.
class LoggedWorld final: public LoggedDriver, public robotik::PhysicsWorld
{
public:

    using LoggedDriver::LoggedDriver;

    // -----------------------------------------------------------------------------
    void advance(robotik::Seconds p_dt) noexcept override
    {
        m_log.emplace_back("advance");
        m_time += p_dt.value();
    }
    // -----------------------------------------------------------------------------
    [[nodiscard]] std::optional<robotik::Seconds> time() const noexcept override
    {
        return robotik::Seconds(m_time);
    }
    // -----------------------------------------------------------------------------
    [[nodiscard]] std::optional<robotik::Length>
    raycast(robotik::Vector3 const&,
            robotik::Vector3 const&,
            robotik::Length) const noexcept override
    {
        return std::nullopt;
    }
    // -----------------------------------------------------------------------------
    [[nodiscard]] std::optional<robotik::Wrench>
    wrench(std::string const&) const noexcept override
    {
        return std::nullopt;
    }
    // -----------------------------------------------------------------------------
    [[nodiscard]] std::optional<robotik::Pose>
    bodyPose(std::string const&) const noexcept override
    {
        return std::nullopt;
    }
    // -----------------------------------------------------------------------------
    [[nodiscard]] std::vector<robotik::Contact> contactList() const override
    {
        return {};
    }
    // -----------------------------------------------------------------------------
    [[nodiscard]] int contacts() const noexcept override
    {
        return 0;
    }
    // -----------------------------------------------------------------------------
    bool weld(std::string const&, bool) override
    {
        return false;
    }
    // -----------------------------------------------------------------------------
    bool placeBody(std::string const&, robotik::Pose const&) override
    {
        return false;
    }

private:

    double m_time = 0.0;
};

// ----------------------------------------------------------------------------
TEST(RoboticCell, AllCommandsGoOutThenThePhysicsMovesOnceThenAllMeasuresComeIn)
{
    std::filesystem::path const urdf =
        repoFile("tests/data/robots/simple_revolute_robot.urdf");
    Log log;
    robotik::RoboticCell team;
    robotik::RobotRuntime& left = team.addRobot("left", urdf);
    robotik::RobotRuntime& right = team.addRobot("right", urdf);
    left.connect(std::make_unique<LoggedWorld>(log, "left"));
    right.connect(std::make_unique<LoggedDriver>(log, "right"));
    robotik::require(team.activate());
    EXPECT_NE(team.physics(), nullptr) << "the first robot hosts it";

    log.clear();
    team.step(0.01_s);
    EXPECT_EQ(log,
              (Log{ "write left",
                    "write right",
                    "advance",
                    "read left",
                    "read right" }));

    // One clock: the time of the shared physics.
    team.step(0.01_s);
    EXPECT_NEAR(team.time().value(), 0.02, 1e-12);
    team.reset();
    EXPECT_DOUBLE_EQ(team.time().value(), 0.0);
}

// ----------------------------------------------------------------------------
TEST(RoboticCell, NamesItsRobotsAndRefusesMistakes)
{
    std::filesystem::path const urdf =
        repoFile("tests/data/robots/simple_revolute_robot.urdf");
    robotik::RoboticCell team;
    EXPECT_EQ(team.devices().robot().id(), "cell");
    EXPECT_EQ(team.physics(), nullptr) << "nothing connected";

    robotik::RobotRuntime& left = team.addRobot("left", urdf);
    left.addActuator<robotik::JointGroup>("arm");
    EXPECT_EQ(&team.robot(), &left.robot()) << "one robot: no name needed";
    (void)team.addRobot("right", urdf);
    EXPECT_THROW((void)team.addRobot("right", urdf), std::invalid_argument);
    EXPECT_THROW((void)team.robot(), std::logic_error) << "two robots";
    EXPECT_EQ(team.findRobot("nobody"), nullptr);
    EXPECT_THROW((void)team.requireRuntime("nobody"), std::invalid_argument);
    EXPECT_EQ(team.robots().size(), 2U);
    EXPECT_TRUE(team.resources().isAvailable("left.arm"));

    robotik::require(team.activate());
    EXPECT_THROW((void)team.addRobot("late", urdf), std::logic_error);
    EXPECT_EQ(left.stage(), robotik::RobotRuntime::Stage::ACTIVE);

    double const nan = std::numeric_limits<double>::quiet_NaN();
    // A bad period is a status in the robot library, and nothing moves.
    using Status = robotik::RobotRuntime::StepStatus;
    EXPECT_EQ(team.step(0.0_s), Status::INVALID_PERIOD);
    EXPECT_EQ(team.step(robotik::Seconds(nan)), Status::INVALID_PERIOD);
    EXPECT_EQ(team.time().value(), 0.0);
    // No backend: the clocks of the robots move by dt.
    EXPECT_EQ(team.step(0.01_s), Status::OK);
    EXPECT_NEAR(team.time().value(), 0.01, 1e-12);
}

// ----------------------------------------------------------------------------
TEST(RoboticCell, ARobotOfACellDoesNotStepAlone)
{
    robotik::RoboticCell team;
    robotik::RobotRuntime& arm = team.addRobot(
        "arm", repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    robotik::require(team.activate());
    EXPECT_EQ(arm.step(0.01_s), robotik::RobotRuntime::StepStatus::IN_CELL);
    EXPECT_EQ(team.time().value(), 0.0);
}

// ----------------------------------------------------------------------------
TEST(RoboticCell, TheSharedPhysicsGivesTheTimeWhateverTheOrder)
{
    std::filesystem::path const urdf =
        repoFile("tests/data/robots/simple_revolute_robot.urdf");
    Log log;
    robotik::RoboticCell team;
    team.addRobot("driver", urdf)
        .connect(std::make_unique<LoggedDriver>(log, "driver"));
    auto world = std::make_unique<LoggedWorld>(log, "world");
    LoggedWorld const& physics = *world;
    team.addRobot("world", urdf).connect(std::move(world));
    robotik::require(team.activate());
    EXPECT_EQ(team.physics(), &physics);
    log.clear();
    team.step(0.01_s);
    EXPECT_EQ(std::ranges::count(log, "advance"), 1);
}

// ----------------------------------------------------------------------------
TEST(RoboticCell, TwoPhysicsInOneCellAreRefused)
{
    // Only the first one moved before, without a word.
    std::filesystem::path const urdf =
        repoFile("tests/data/robots/simple_revolute_robot.urdf");
    Log log;
    robotik::RoboticCell team;
    team.addRobot("left", urdf)
        .connect(std::make_unique<LoggedWorld>(log, "left"));
    team.addRobot("right", urdf)
        .connect(std::make_unique<LoggedWorld>(log, "right"));
    auto const started = team.activate();
    ASSERT_FALSE(started);
    EXPECT_THAT(started.error(), ::testing::HasSubstr("'right'"));
    EXPECT_FALSE(team.isActive());
}
