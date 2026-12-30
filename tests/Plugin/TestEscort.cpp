// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Escort.hpp"
#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"
#include "main.hpp"

using namespace robotik::literals;

namespace
{

//! A platform with the same runtime interface as the reception robot.
class ReceptionEscort: public ::testing::Test
{
    //! Set while the platform opens, so declared before it.
    reception::PlanarBase* m_base = nullptr;

protected:

    std::unique_ptr<robotik::RobotScene> platform =
        robotik::require(robotik::RobotScene::open(
            repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf")
                .string(),
            { .tool = {},
              .home = {},
              .physics = std::nullopt,
              .backend = [this](std::filesystem::path const&,
                                robotik::ToolMount const&)
              { return std::make_unique<reception::PlanarBackend>(*m_base); },
              .devices =
                  [this](robotik::RobotRuntime& p_robot)
              {
                  m_base =
                      &p_robot.addActuator<reception::PlanarBase>("navigation");
              } }));
    reception::PlanarBase& base = *m_base;
    robotik::Beliefs beliefs;
    reception::Visit visit{ "track_7", "A" };
    reception::EscortSkill::Settings settings;
    robotik::RobotContext context{ { beliefs, 0.0_s, 0.1_s },
                                   platform->robot() };

    // -----------------------------------------------------------------------------
    void SetUp() override
    {
        robotik::Pose target;
        target.position = { 3.0, 0.0, 0.0 };
        settings.routes["A"] = { target };
        settings.return_path = { robotik::Pose{} };
    }

    // -----------------------------------------------------------------------------
    //! An exact fresh observation in the current robot base frame.
    void see(robotik::Length p_distance)
    {
        beliefs.clear();
        beliefs.observePerson(
            "track_7", { p_distance.value(), 0.0, 0.0 }, 1.0F, context.time);
    }
};

// -----------------------------------------------------------------------------
TEST_F(ReceptionEscort, ASkillDrivesTheBaseThatItHoldsOnly)
{
    robotik::ResourceManager& resources = platform->runtime().resources();
    {
        auto const nothing = resources.acquire({}, 1U);
        robotik::WriterScope const skill(nothing);
        EXPECT_THROW(base.drive(0.1_mps, 0.0_mps), std::logic_error);
        EXPECT_EQ(base.velocity().x.value(), 0.0);
    }
    auto const lease =
        resources.acquire({ resources.require("navigation") }, 1U);
    robotik::WriterScope const skill(lease);
    EXPECT_NO_THROW(base.drive(0.1_mps, 0.0_mps));
}

// -----------------------------------------------------------------------------
TEST_F(ReceptionEscort, StopsForADistantVisitorAndResumesWithHysteresis)
{
    reception::EscortSkill guide(base, visit, settings, false);
    see(1.0_m);
    EXPECT_EQ(guide.tick(context, 0.1_s), robotik::Status::RUNNING);
    EXPECT_GT(base.velocity().x.value(), 0.0);
    see(2.3_m);
    guide.tick(context, 0.1_s);
    EXPECT_TRUE(guide.isWaiting());
    EXPECT_EQ(base.velocity().x.value(), 0.0);
    see(1.9_m);
    guide.tick(context, 0.1_s);
    EXPECT_EQ(base.velocity().x.value(), 0.0);
    see(1.6_m);
    guide.tick(context, 0.1_s);
    EXPECT_FALSE(guide.isWaiting());
    EXPECT_GT(base.velocity().x.value(), 0.0);
    guide.cancel(context);
    EXPECT_EQ(base.velocity().x.value(), 0.0);
    EXPECT_EQ(base.velocity().y.value(), 0.0);
}

// -----------------------------------------------------------------------------
TEST_F(ReceptionEscort, CannotReplaceALostVisitorWithAnotherPerson)
{
    reception::EscortSkill guide(base, visit, settings, false);
    see(1.0_m);
    guide.tick(context, 0.1_s);
    context.time = 1.0_s;
    // The old track remains, but its last observation is stale.
    beliefs.observePerson("other", { 1.0, 0.0, 0.0 }, 1.0F, context.time);
    // Even a changed visit cannot replace the person captured at skill start.
    visit.person = "other";
    EXPECT_EQ(guide.tick(context, 0.1_s), robotik::Status::RUNNING);
    EXPECT_EQ(base.velocity().x.value(), 0.0);
    context.time = 5.1_s;
    EXPECT_EQ(guide.tick(context, 0.1_s), robotik::Status::FAILURE);
    EXPECT_EQ(guide.failure().code, "visitor_lost");
    EXPECT_EQ(base.velocity().x.value(), 0.0);
}

// -----------------------------------------------------------------------------
TEST_F(ReceptionEscort, ReachingTheRoomWithoutTheVisitorIsNotSuccess)
{
    settings.routes["A"] = { robotik::Pose{} };
    reception::EscortSkill guide(base, visit, settings, false);
    see(1.6_m);
    EXPECT_EQ(guide.tick(context, 0.1_s), robotik::Status::RUNNING);
    EXPECT_EQ(base.velocity().x.value(), 0.0);
    see(1.0_m);
    EXPECT_EQ(guide.tick(context, 0.1_s), robotik::Status::SUCCESS);
}

// -----------------------------------------------------------------------------
TEST_F(ReceptionEscort, ResetClearsThePlatformCommandAndPose)
{
    base.drive(robotik::LinearVelocity(0.6), robotik::LinearVelocity(0.0));
    platform->runtime().step(1.0_s);
    EXPECT_GT(platform->robot().base().pose.position.x, 0.5);
    platform->runtime().reset();
    platform->runtime().step(1.0_s);
    EXPECT_EQ(base.velocity().x.value(), 0.0);
    EXPECT_NEAR(platform->robot().base().pose.position.x, 0.0, 1e-10);
}

// -----------------------------------------------------------------------------
TEST_F(ReceptionEscort, ReturnSkipsTheDeskAndStopsAtTheNextPoint)
{
    robotik::Pose target;
    target.position = { 0.03, -0.04, 0.0 };
    settings.tolerance = 0.001_m;
    settings.return_path.push_back(target);
    reception::EscortSkill back(base, visit, settings, true);
    EXPECT_EQ(back.tick(context, 0.1_s), robotik::Status::RUNNING);
    platform->runtime().step(0.1_s);
    auto const& position = platform->robot().base().pose.position;
    EXPECT_NEAR(position.x, 0.03, 1e-10);
    EXPECT_NEAR(position.y, -0.04, 1e-10);
    EXPECT_EQ(back.tick(context, 0.1_s), robotik::Status::SUCCESS);
    EXPECT_EQ(base.velocity().x.value(), 0.0);
    EXPECT_EQ(base.velocity().y.value(), 0.0);
}

// -----------------------------------------------------------------------------
TEST(ReceptionPlatform, OnlyPositionCommandsMoveTheIdealJoints)
{
    using robotik::JointMode;
    using robotik::JointType;
    std::string const names[] = { "arm", "slide", "wheel", "idle", "force" };
    JointType const types[] = { JointType::Revolute, JointType::Prismatic,
                                JointType::Continuous, JointType::Revolute,
                                JointType::Prismatic };
    JointMode const modes[] = { JointMode::Position, JointMode::Track,
                                JointMode::Velocity, JointMode::Disabled,
                                JointMode::Effort };
    double const targets[] = { 0.5, 0.1, 3.0, 4.0, 5.0 };
    double positions[] = { 0.0, 0.0, 0.2, 0.3, 0.4 };
    double velocities[] = { 1.0, 1.0, 1.0, 1.0, 1.0 };
    robotik::BaseState state{};
    robotik::RobotIo io({ names, types, modes, targets, {}, positions,
                          velocities, {}, {} },
                        state, nullptr, nullptr);
    io.followPositionTargets();
    EXPECT_EQ(positions[0], 0.5);
    EXPECT_EQ(positions[1], 0.1);
    EXPECT_EQ(positions[2], 0.2);
    EXPECT_EQ(positions[3], 0.3);
    EXPECT_EQ(positions[4], 0.4);
    for (double const speed : velocities)
    {
        EXPECT_EQ(speed, 0.0);
    }
}

// -----------------------------------------------------------------------------
TEST(ReceptionEscortSettings, RejectsInvalidRoutesAndLimits)
{
    auto const config = robotik::require(robotik::ConfigNode::parse(R"(
routes: {A: [[0, 1.8, 0], [2, 6, 0]]}
return_path: [[0, 0, 0]]
)"));
    auto const settings = robotik::require(reception::readEscortSettings(config));
    auto const& route = settings.routes.at("A");
    ASSERT_EQ(route.size(), 2U);
    EXPECT_DOUBLE_EQ(route.front().position.y, 1.8);
    EXPECT_DOUBLE_EQ(route.back().position.x, 2.0);
    for (auto const& [key, text] :
         std::vector<std::pair<std::string, std::string>>{
             { "speed", "-1" },
             { "lost_timeout", "0" },
             { "fresh_for", "wrong" },
             { "resume_distance", "3" },
             { "routes.A", "[]" },
             { "routes.A", "[[1, 2]]" },
             { "routes.A", "[[1, wrong, 3]]" },
             { "routes.A", "[[1, 2, 3, 4]]" },
             { "routes.A", "[null]" },
             { "return_path", "[]" },
             { "typo", "1" } })
    {
        SCOPED_TRACE(key);
        auto invalid = config;
        robotik::require(invalid.set(
            key, robotik::require(robotik::ConfigNode::parse(text))));
        EXPECT_FALSE(reception::readEscortSettings(invalid));
    }
}

} // namespace
