// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The C++ that robotik-gen writes during the build, against the robot that the
// simulation reads from the same world file.

#include "main.hpp"
#include "robots/MecanumBase.hpp"
#include "robots/TestArm.hpp"
#include "robots/TestCart.hpp"

#include "RobotIK/Robot/RobotTeam.hpp"
#include "RobotIK/Simulation/Cell/RobotSource.hpp"
#include "RobotIK/Simulation/Cell/StandaloneCell.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <array>
#include <string>
#include <vector>

static constexpr char const* MECANUM =
    "demos/LineFollower/worlds/grid_mecanum.world.yaml";
static constexpr char const* GENERATED =
    "tests/data/worlds/generated.world.yaml";

// -----------------------------------------------------------------------------
static robotik::CellDesc world(char const* p_file)
{
    return robotik::loadWorld(repoFile(p_file), testAssets()).take();
}

// ****************************************************************************
//! The same robot, read from the YAML and set up by the generated C++.
// ****************************************************************************
class Twins
{
public:

    // -----------------------------------------------------------------------------
    Twins(char const* p_file,
          std::string const& p_id,
          char const* p_urdf,
          robotik::Result<void> (*p_configure)(robotik::RobotRuntime&))
        : m_cell(robotik::require(
              robotik::StandaloneCell::open(alone(p_file, p_id))))
    {
        robotik::RobotRuntime& robot =
            m_team.addRobot(p_id, robotik::Urdf{ p_urdf });
        robotik::require(p_configure(robot));
        compiled = &robot.robot();
        read = &m_cell.cell().requireRobot(p_id);
    }

    robotik::Robot* read = nullptr;
    robotik::Robot* compiled = nullptr;

private:

    // -----------------------------------------------------------------------------
    //! The world with this robot only: the default physics takes no arm beside
    //! a mobile base.
    static robotik::CellDesc alone(char const* p_file, std::string const& p_id)
    {
        robotik::CellDesc one = world(p_file);
        std::erase_if(one.entities,
                      [&p_id](robotik::EntityDesc const& p_entity)
                      { return p_entity.id != p_id; });
        return one;
    }

    robotik::StandaloneCell m_cell;
    robotik::RobotTeam m_team;
};

// -----------------------------------------------------------------------------
//! The joints and the actuators are the same, to the last bit.
static void expectSame(Twins& p_twins)
{
    robotik::JointSet const& read = p_twins.read->getJoints();
    robotik::JointSet const& compiled = p_twins.compiled->getJoints();
    ASSERT_EQ(read.countJoints(), compiled.countJoints());
    for (robotik::JointId id = 0; id < read.countJoints(); ++id)
    {
        SCOPED_TRACE(read.getName(id));
        EXPECT_EQ(read.getName(id), compiled.getName(id));
        EXPECT_EQ(read.getHome(id), compiled.getHome(id));
        if (!read.isPrismatic(id))
        {
            auto const left = read.getLimits(robotik::Revolute{ id });
            auto const right = compiled.getLimits(robotik::Revolute{ id });
            EXPECT_EQ(left.acceleration.value(), right.acceleration.value());
            EXPECT_EQ(left.jerk.value(), right.jerk.value());
        }
    }
    // The links are at the same place, and there are as many.
    robotik::Kinematics const& left = p_twins.read->getKinematics();
    robotik::Kinematics const& right = p_twins.compiled->getKinematics();
    std::vector<std::string> const links = left.getLinkFrames();
    EXPECT_EQ(links, right.getLinkFrames());
    EXPECT_EQ(p_twins.read->getTool(), p_twins.compiled->getTool());
    for (std::string const& link : links)
    {
        SCOPED_TRACE(link);
        robotik::Pose const a = left.requireFramePose(link);
        robotik::Pose const b = right.requireFramePose(link);
        EXPECT_EQ(robotik::norm(a.position - b.position), 0.0);
        EXPECT_EQ(a.rotation.w, b.rotation.w);
        EXPECT_EQ(a.rotation.x, b.rotation.x);
        EXPECT_EQ(a.rotation.y, b.rotation.y);
        EXPECT_EQ(a.rotation.z, b.rotation.z);
    }
    auto const& devices = p_twins.read->getActuators();
    auto const& others = p_twins.compiled->getActuators();
    ASSERT_EQ(devices.countDevices(), others.countDevices());
    for (std::size_t i = 0U; i < devices.countDevices(); ++i)
    {
        EXPECT_EQ(devices[i].getName(), others[i].getName());
        EXPECT_EQ(typeid(devices[i]), typeid(others[i]));
        if (auto const* const group =
                dynamic_cast<robotik::JointGroup const*>(&devices[i]))
        {
            EXPECT_THAT(
                dynamic_cast<robotik::JointGroup const&>(others[i]).getJoints(),
                ElementsAreArray(group->getJoints()));
        }
    }
}

// -----------------------------------------------------------------------------
//! The same commands give the same wheel speeds, and the same odometry.
static void expectSameWheels(Twins& p_twins)
{
    auto& read = p_twins.read->requireActuator<robotik::MobileBase>("drive");
    auto& compiled =
        p_twins.compiled->requireActuator<robotik::MobileBase>("drive");
    std::size_t const count = read.getLayout().countWheels();
    ASSERT_EQ(count, compiled.getLayout().countWheels());
    for (double const forward : { -2.0, 0.0, 0.31 })
    {
        for (double const side : { -0.17, 0.0, 1.3 })
        {
            for (double const turn : { -3.0, 0.0, 0.123 })
            {
                robotik::PlanarVelocity const wanted{
                    robotik::LinearVelocity(forward),
                    robotik::LinearVelocity(side),
                    robotik::AngularVelocity(turn)
                };
                std::vector<robotik::AngularVelocity> left(count);
                std::vector<robotik::AngularVelocity> right(count);
                read.getLayout().toWheelSpeeds(read.drive(wanted), left);
                compiled.getLayout().toWheelSpeeds(compiled.drive(wanted),
                                                   right);
                for (std::size_t i = 0U; i < count; ++i)
                {
                    EXPECT_EQ(left[i].value(), right[i].value());
                }
            }
        }
    }
}

// -----------------------------------------------------------------------------
TEST(RobotSource, AMecanumBaseIsTheSameCompiledOrRead)
{
    Twins twins(MECANUM, "base", robots::base::URDF, robots::base::configure);
    expectSame(twins);
    expectSameWheels(twins);
}

// -----------------------------------------------------------------------------
TEST(RobotSource, AReversedWheelAndTheLimitsToo)
{
    Twins twins(
        GENERATED, "cart-2", robots::cart_2::URDF, robots::cart_2::configure);
    expectSame(twins);
    expectSameWheels(twins);
    EXPECT_EQ(twins.compiled->requireActuator<robotik::MobileBase>("drive")
                  .getLimits()
                  .wheel.value(),
              6.5);
}

// -----------------------------------------------------------------------------
TEST(RobotSource, AnArmWithItsPostureItsLimitsAndItsDevices)
{
    Twins twins(GENERATED, "arm", robots::arm::URDF, robots::arm::configure);
    expectSame(twins);
    EXPECT_EQ(twins.compiled->getResources().findAll("arm.hand").size(), 2U);
    EXPECT_EQ(twins.read->getResources().findAll("arm.hand").size(), 2U);
    robotik::JointSet const& joints = twins.compiled->getJoints();
    EXPECT_EQ(joints.getHome(joints.requireRevolute("joint3")).value(),
              1.2345678901234567);
    EXPECT_EQ(joints.getLimits(joints.requireRevolute("joint1")).jerk.value(),
              50.0);
}

// -----------------------------------------------------------------------------
TEST(RobotSource, SaysWhatIsMissing)
{
    robotik::CellDesc const both = world(GENERATED);
    auto const source = robotik::writeRobotSource(both, "arm", "x").take();
    EXPECT_EQ(source.left_out,
              (std::vector<std::string>{ "sensor wrist_camera" }));
    EXPECT_NE(source.text.find("Not in this file, add it yourself: "
                               "sensor wrist_camera."),
              std::string::npos);
    EXPECT_EQ(source.text.find("<visual"), std::string::npos);
    EXPECT_NE(source.text.find("<inertial"), std::string::npos);
    // A group that needs the tool, which is not in the text.
    robotik::CellDesc more = world(GENERATED);
    more.entities.front().groups.push_back({ "far", { "arm", "drill" } });
    EXPECT_THAT(robotik::writeRobotSource(more, "arm", "x").take().left_out,
                Contains("group far"));
    // The same text each time: make does not build again for nothing.
    EXPECT_EQ(source.text,
              robotik::writeRobotSource(both, "arm", "x").take().text);

    EXPECT_EQ(robotik::writeRobotSource(both, "", "x").error(),
              "which robot: arm or cart-2?");
    EXPECT_EQ(robotik::writeRobotSource(both, "leg", "x").error(),
              "no robot 'leg': arm or cart-2?");
    EXPECT_TRUE(robotik::writeRobotSource(world(MECANUM), "", "x"));
    EXPECT_EQ(robotik::writeRobotSource({}, "", "x").error(),
              "the world has no robot");
}

// -----------------------------------------------------------------------------
TEST(RobotSource, SaysWhichFilesItComesFrom)
{
    // A robot file of the plugin, outside the asset packs, which itself uses a
    // robot of a pack.
    auto const source =
        robotik::writeRobotSource(
            world("demos/DualArm/worlds/conveyor_cell.world.yaml"), "left", "x")
            .take();
    std::vector<std::string> names;
    for (std::filesystem::path const& file : source.files)
    {
        EXPECT_TRUE(std::filesystem::exists(file)) << file;
        names.push_back(file.filename().string());
    }
    ASSERT_GE(names.size(), 2U);
    EXPECT_EQ(names.front(), "arm.robot.yaml");
    EXPECT_TRUE(names.back().ends_with(".urdf")) << names.back();

    EXPECT_EQ(robotik::writeMakeRule("gen/A.hpp", { "a b.yaml", "c$#.urdf" }),
              "gen/A.hpp: \\\n  a\\ b.yaml \\\n  c$$\\#.urdf\n"
              "\na\\ b.yaml:\n\nc$$\\#.urdf:\n");
}

// -----------------------------------------------------------------------------
TEST(RobotSource, RefusesANamespaceThatDoesNotCompile)
{
    robotik::CellDesc cell = world(GENERATED);
    auto const error = [&cell](char const* p_robot, char const* p_namespace)
    {
        auto const source =
            robotik::writeRobotSource(cell, p_robot, "x", p_namespace);
        return source ? "" : source.error();
    };
    EXPECT_EQ(error("cart-2", "class"),
              "namespace 'class': a word of C++, give another one");
    EXPECT_EQ(error("cart-2", "my cart"),
              "namespace 'my cart': letters, digits and _ only, and no digit "
              "first");
    EXPECT_NE(robotik::writeRobotSource(cell, "arm", "x", "left_arm")
                  .take()
                  .text.find("namespace robots::left_arm\n"),
              std::string::npos);
    cell.entities.front().id = "class";
    EXPECT_EQ(error("class", ""),
              "namespace 'class': a word of C++, give another one");
    // Two ids, one C++ name.
    cell.entities.front().id = "cart_2";
    EXPECT_EQ(error("cart-2", ""),
              "namespace 'cart_2': robots 'cart-2' and 'cart_2' would share "
              "it, give another one");
    EXPECT_EQ(error("cart-2", "second_cart"), "");
}
