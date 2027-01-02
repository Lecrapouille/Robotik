// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// Who may command an actuator: the same rules for each kind.

#include "main.hpp"

#include "RobotIK/Robot/RobotSetup.hpp"
#include "runtime/Robot/RuntimeInternals.hpp"

#include <functional>
#include <map>

using namespace robotik::literals;
using robotik::ActuatorDesc;

// ****************************************************************************
//! A robot with one actuator of each kind, and a command for each.
// ****************************************************************************
class ActuatorRights: public ::testing::Test
{
protected:

    // -------------------------------------------------------------------------
    ActuatorRights()
    {
        auto const layout =
            robotik::require(robotik::WheelLayout::differential(0.1_m, 0.4_m));
        std::vector<std::string> const wheels{ "left_wheel_joint",
                                               "right_wheel_joint" };
        robotik::RobotSetup setup;
        setup.actuators = {
            { "body", ActuatorDesc::JointGroup{} },
            { "motor", ActuatorDesc::Motor{ "left_wheel_joint" } },
            { "cup", ActuatorDesc::Vacuum{} },
            { "voice", ActuatorDesc::Speaker{} },
            { "drive", ActuatorDesc::MobileBase{ layout, wheels } },
        };
        robotik::require(robotik::configure(runtime, setup));
    }

    // -------------------------------------------------------------------------
    template <class T>
    T& device(char const* p_name)
    {
        return runtime.robot().requireActuator<T>(p_name);
    }

    robotik::RobotRuntime runtime{ repoFile(
        "tests/data/robots/simple_diff_drive_robot.urdf") };
    robotik::ResourceManager& resources = runtime.resources();

    //! A kind of actuator that is not here fails the test CoversEachKind.
    std::map<std::string, std::function<void()>> commands{
        { "body",
          [this]
          {
              auto const& body = device<robotik::JointGroup>("body");
              runtime.robot().joints().hold(body.joints().front());
          } },
        { "motor",
          [this] { device<robotik::Motor>("motor").axis().moveTo(0.1_rad); } },
        { "cup",
          [this] { device<robotik::VacuumGripper>("cup").setSuction(true); } },
        { "voice",
          [this]
          { device<robotik::Speaker>("voice").say("a", "Hi", "", 0_s); } },
        { "drive",
          [this]
          {
              (void)device<robotik::MobileBase>("drive").drive(
                  { 0.1_mps, 0.0_mps, 0.0_rad_per_s });
          } },
    };
};

// -----------------------------------------------------------------------------
TEST_F(ActuatorRights, CoversEachKind)
{
    EXPECT_EQ(commands.size(),
              std::variant_size_v<decltype(ActuatorDesc::kind)>);
    EXPECT_EQ(commands.size(), runtime.robot().actuators().countDevices());
}

// -----------------------------------------------------------------------------
TEST_F(ActuatorRights, ASkillCommandsOnlyWhatItHoldsAlone)
{
    for (auto const& [name, command] : commands)
    {
        SCOPED_TRACE(name);
        robotik::ResourceRequirement const alone = resources.require(name);
        {
            // Free, and not declared: the bug would show only on the day when
            // another skill holds it.
            auto const nothing = resources.acquire({});
            robotik::WriterScope const skill(nothing);
            EXPECT_THAT(command,
                        ThrowsMessage<std::logic_error>(
                            AllOf(HasSubstr("the running skill does not hold"),
                                  HasSubstr("." + name + "'"),
                                  HasSubstr("SkillSpec::resources"))));
            auto const lease = resources.acquire({ alone });
            ASSERT_TRUE(lease);
            EXPECT_THAT(command,
                        ThrowsMessage<std::logic_error>(HasSubstr(
                            "is held by another lease, so the running skill")));
        }
        {
            // Shared: several skills read it, none commands it.
            auto const lease =
                resources.acquire({ { alone.id, robotik::Access::Shared } });
            ASSERT_TRUE(lease);
            robotik::WriterScope const skill(lease);
            EXPECT_THROW(command(), std::logic_error);
        }
        auto const lease = resources.acquire({ alone });
        ASSERT_TRUE(lease);
        robotik::WriterScope const skill(lease);
        EXPECT_NO_THROW(command());
    }
}

// -----------------------------------------------------------------------------
TEST_F(ActuatorRights, ARefusedLeaseGivesNoRight)
{
    robotik::ResourceLease const refused;
    EXPECT_THROW(robotik::WriterScope{ refused }, std::logic_error);
}

// -----------------------------------------------------------------------------
TEST_F(ActuatorRights, TheCodeOutsideTheSkillsCommandsWhatNobodyHolds)
{
    for (auto const& [name, command] : commands)
    {
        SCOPED_TRACE(name);
        robotik::ResourceRequirement const alone = resources.require(name);
        auto const& device = *runtime.robot().actuators().find(name);
        EXPECT_NO_THROW(command());
        EXPECT_TRUE(device.isFree());
        {
            auto const lease = resources.acquire({ alone });
            EXPECT_THROW(command(), std::logic_error);
            EXPECT_FALSE(device.isFree());
            // Except the robot itself, to make it safe.
            resources.fail(alone.id, robotik::FaultCause::INJECTED);
            EXPECT_NO_THROW(robotik::RuntimeInternals::secure(runtime));
            resources.restore(alone.id, robotik::FaultCause::INJECTED);
        }
        // A program that keeps the device for itself commands it with its
        // lease; the rest of the program does not.
        auto const lease = resources.acquire({ alone });
        EXPECT_THROW(command(), std::logic_error);
        robotik::WriterScope const mine(lease);
        EXPECT_NO_THROW(command());
    }
}

// -----------------------------------------------------------------------------
TEST_F(ActuatorRights, ARefusedSentenceIsNotSaid)
{
    auto& voice = device<robotik::Speaker>("voice");
    auto const lease = resources.acquire({ resources.require("voice") });
    EXPECT_THROW(commands["voice"](), std::logic_error);
    EXPECT_FALSE(voice.hasSaid());
    EXPECT_FALSE(voice.isSpeaking(0.0_s));
}
