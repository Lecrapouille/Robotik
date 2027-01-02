// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The C++ that robotik-gen writes during the build, against the robot that the
// simulation reads from the same world file.

#include "generated/cells/TestCarrier.hpp"
#include "generated/cells/TestPair.hpp"
#include "generated/robots/MecanumBase.hpp"
#include "generated/robots/TestArm.hpp"
#include "generated/robots/TestCart.hpp"
#include "generated/robots/TestPicker.hpp"
#include "main.hpp"

#include "RobotIK/Robot/RoboticCell.hpp"
#include "RobotIK/Simulation/Cell/RobotSource.hpp"
#include "RobotIK/Simulation/Cell/SimulatedCell.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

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
              robotik::SimulatedCell::open(alone(p_file, p_id))))
    {
        robotik::RobotRuntime& robot =
            m_team.addRobot(p_id, robotik::Urdf{ p_urdf });
        robotik::require(p_configure(robot));
        compiled = &robot.robot();
        read = &m_cell->requireRobot(p_id);
    }

    robotik::Robot* read = nullptr;
    robotik::Robot* compiled = nullptr;

private:

    // -----------------------------------------------------------------------------
    //! The world with this robot and its tool only: the default physics takes no arm beside
    //! a mobile base.
    static robotik::CellDesc alone(char const* p_file, std::string const& p_id)
    {
        robotik::CellDesc one = world(p_file);
        std::erase_if(one.entities,
                      [&p_id](robotik::EntityDesc const& p_entity)
                      {
                          bool const held = p_entity.attach &&
                                            p_entity.attach->parent == p_id;
                          return p_entity.id != p_id && !held;
                      });
        return one;
    }

    std::unique_ptr<robotik::SimulatedCell> m_cell;
    robotik::RoboticCell m_team;
};

// -----------------------------------------------------------------------------
//! The joints and the actuators are the same, to the last bit.
static void expectSame(Twins& p_twins)
{
    robotik::JointSet const& read = p_twins.read->joints();
    robotik::JointSet const& compiled = p_twins.compiled->joints();
    ASSERT_EQ(read.countJoints(), compiled.countJoints());
    for (robotik::JointId id = 0; id < read.countJoints(); ++id)
    {
        SCOPED_TRACE(read.name(id));
        EXPECT_EQ(read.name(id), compiled.name(id));
        EXPECT_EQ(read.home(id), compiled.home(id));
        if (!read.isPrismatic(id))
        {
            auto const left = read.limits(read.requireRevolute(id));
            auto const right = compiled.limits(compiled.requireRevolute(id));
            EXPECT_EQ(left.acceleration.value(), right.acceleration.value());
            EXPECT_EQ(left.jerk.value(), right.jerk.value());
        }
    }
    // The links are at the same place, and there are as many.
    robotik::Kinematics const& left = p_twins.read->kinematics();
    robotik::Kinematics const& right = p_twins.compiled->kinematics();
    std::vector<std::string> const links = left.linkFrames();
    EXPECT_EQ(links, right.linkFrames());
    EXPECT_EQ(p_twins.read->tool(), p_twins.compiled->tool());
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
    auto const& devices = p_twins.read->actuators();
    auto const& others = p_twins.compiled->actuators();
    ASSERT_EQ(devices.countDevices(), others.countDevices());
    for (std::size_t i = 0U; i < devices.countDevices(); ++i)
    {
        EXPECT_EQ(devices[i].name(), others[i].name());
        EXPECT_EQ(typeid(devices[i]), typeid(others[i]));
        if (auto const* const group =
                dynamic_cast<robotik::JointGroup const*>(&devices[i]))
        {
            EXPECT_THAT(
                dynamic_cast<robotik::JointGroup const&>(others[i]).joints(),
                ElementsAreArray(group->joints()));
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
    std::size_t const count = read.layout().countWheels();
    ASSERT_EQ(count, compiled.layout().countWheels());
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
                read.layout().toWheelSpeeds(read.drive(wanted), left);
                compiled.layout().toWheelSpeeds(compiled.drive(wanted), right);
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
                  .limits()
                  .wheel.value(),
              6.5);
}

// -----------------------------------------------------------------------------
TEST(RobotSource, AnArmWithItsPostureItsLimitsAndItsDevices)
{
    Twins twins(GENERATED, "arm", robots::arm::URDF, robots::arm::configure);
    expectSame(twins);
    EXPECT_EQ(twins.compiled->resources().findAll("arm.hand").size(), 2U);
    EXPECT_EQ(twins.read->resources().findAll("arm.hand").size(), 2U);
    robotik::JointSet const& joints = twins.compiled->joints();
    EXPECT_EQ(joints.home(joints.requireRevolute("joint3")).value(),
              1.2345678901234567);
    EXPECT_EQ(joints.limits(joints.requireRevolute("joint1")).jerk.value(),
              50.0);
}

// -----------------------------------------------------------------------------
//! The generated handles name the joints of the compiled robot and of the
//! simulated one; they refuse a robot with other joints.
TEST(RobotSource, TheJointsHaveTypedHandles)
{
    Twins arm(GENERATED, "arm", robots::arm::URDF, robots::arm::configure);
    Twins cart(
        GENERATED, "cart-2", robots::cart_2::URDF, robots::cart_2::configure);
    for (robotik::Robot const* robot : { arm.read, arm.compiled })
    {
        robotik::Result<robots::arm::Joints> const axes =
            robots::arm::bind(robot->joints());
        ASSERT_TRUE(axes) << axes.error();
        EXPECT_EQ(robot->joints().name(axes.value().joint1), "joint1");
        EXPECT_EQ(robot->joints().name(axes.value().joint6), "joint6");
    }
    robotik::Result<robots::arm::Joints> const wrong =
        robots::arm::bind(cart.compiled->joints());
    ASSERT_FALSE(wrong);
    EXPECT_NE(wrong.error().find("'joint1' (missing)"), std::string::npos);

    robotik::CellDesc const desc = world(GENERATED);
    auto const source = robotik::writeRobotSource(desc, "arm", "x").take();
    EXPECT_NE(source.text.find("    robotik::Revolute joint3;\n"),
              std::string::npos);
    EXPECT_NE(source.text.find("setup.home.set(\"joint3\", "
                               "robotik::Radians(1.2345678901234567));"),
              std::string::npos);
}

// -----------------------------------------------------------------------------
//! A wrong unit does not compile.
template <class Joint, class Unit>
concept Accepts =
    requires(Joint p_joint, Unit p_goal) { p_joint.moveTo(p_goal); };
static_assert(Accepts<robotik::Axis<robotik::Radians>, robotik::Radians>);
static_assert(Accepts<robotik::Axis<robotik::Radians>,
                      decltype(::units::literals::operator""_deg(20.0L))>);
static_assert(!Accepts<robotik::Axis<robotik::Radians>, robotik::Length>);
static_assert(!Accepts<robotik::Axis<robotik::Length>, robotik::Radians>);
static_assert(!Accepts<robotik::Axis<robotik::Length>, double>);
// Two words: an axis is made at each call.
static_assert(sizeof(robotik::Axis<robotik::Radians>) <= 2U * sizeof(void*));

// -----------------------------------------------------------------------------
//! The same program names the parts of the compiled robot and of the simulated
//! one.
TEST(RobotSource, AViewNamesTheJointsAndTheActuators)
{
    using namespace robotik::literals;
    Twins twins(GENERATED, "arm", robots::arm::URDF, robots::arm::configure);
    for (robotik::Robot* robot : { twins.read, twins.compiled })
    {
        robots::arm::View const arm =
            robotik::require(robots::arm::view(*robot));
        arm.joint3().moveTo(0.25_rad);
        EXPECT_EQ(robot->joints().target(arm.joint3().handle().id()), 0.25);
        EXPECT_EQ(arm.shoulder().name(), "joint2") << "aliases";
        EXPECT_EQ(arm.forearm().name(), "joint4");
        EXPECT_EQ(arm.shoulder().position(),
                  robot->joints().position(arm.shoulder().handle()));
        EXPECT_EQ(&arm.cup(),
                  robot->findActuator<robotik::VacuumGripper>("cup"));
        EXPECT_EQ(&arm.arm(), robot->findActuator<robotik::JointGroup>("arm"));
        EXPECT_EQ(arm.wrist().name(), "wrist");
        EXPECT_EQ(&arm.robot(), robot);
    }
}

// -----------------------------------------------------------------------------
//! One call opens the robot with the posture and the devices of its world file.
TEST(RobotSource, SimulateOpensTheGeneratedRobot)
{
    using namespace robotik::literals;
    auto const [scene, arm] =
        robotik::require(robotik::simulate<robots::arm::View>());
    EXPECT_EQ(&arm.robot(), &scene->robot());
    EXPECT_NEAR(arm.shoulder().position().value(), 0.1, 1e-6) << "its home";
    EXPECT_EQ(arm.wrist().name(), "wrist");
    EXPECT_EQ(arm.wrist_camera().name(), "wrist_camera");
    arm.shoulder().moveTo(0.3_rad);
    robotik::require(scene->run(3.0_s));
    EXPECT_TRUE(arm.shoulder().hasReached(0.02_rad));

    // Other options: no physics, and a sensor that is not in the world file.
    robotik::RobotScene::Setup options;
    options.physics = std::nullopt;
    options.devices = [](robotik::RobotRuntime& p_robot)
    {
        robotik::ImuDesc desc;
        desc.parent = "link6";
        p_robot.addSensor<robotik::Imu>("extra", desc);
    };
    auto const [bench, still] =
        robotik::require(robotik::simulate<robots::arm::View>(options));
    EXPECT_NE(bench->robot().findSensor<robotik::Imu>("extra"), nullptr);
    robotik::Radians const before = still.joint2().position();
    still.joint2().moveTo(before + 0.3_rad);
    robotik::require(bench->run(1.0_s));
    EXPECT_EQ(still.joint2().position(), before) << "no physics";

    // The tool of this robot is another entity: say it, do not forget it.
    EXPECT_FALSE(robotik::simulate<robots::picker::View>());
}

// -----------------------------------------------------------------------------
//! One call opens every robot of a world, its objects and its physics.
TEST(CellSource, SimulateOpensTheGeneratedCell)
{
    using namespace robotik::literals;
    // The world file is read from the folder where robotik-gen ran.
    std::filesystem::path const before = std::filesystem::current_path();
    std::filesystem::current_path(repoFile("demos").parent_path());
    // No view draws the picture of the camera of this cell.
    robotik::MissionSpec blind;
    blind.perception.fidelity = robotik::PerceptionFidelity::Truth;
    auto opened = robotik::simulate<cells::pair::View>(blind);
    std::filesystem::current_path(before);
    ASSERT_TRUE(opened) << opened.error();
    auto const& [simulation, pair] = opened.value();
    robotik::SimulatedCell& cell = simulation->cell();
    EXPECT_EQ(&pair.left.robot(), &cell.requireRobot("left"));
    EXPECT_EQ(&pair.right_2.robot(), &cell.requireRobot("right-2"));
    EXPECT_NEAR(
        cell.requirePose(cells::pair::objects::cube).position.x, 1.0, 1e-6);
    double const still = pair.right_2.joint2().position().value();
    pair.left.shoulder().moveTo(0.3_rad);
    (void)simulation->run(3.0_s);
    EXPECT_NEAR(pair.left.joint2().position().value(), 0.3, 0.02);
    EXPECT_NEAR(pair.right_2.joint2().position().value(), still, 0.02);
}

// ****************************************************************************
//! A driver without hardware: each joint is where it is told to be.
// ****************************************************************************
class StillDriver final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo&, robotik::Seconds) noexcept override {}
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& p_io) noexcept override
    {
        p_io.followPositionTargets();
    }
};

// -----------------------------------------------------------------------------
//! The same header makes the cell of real robots.
TEST(CellSource, CreateMakesARealCellAtItsPlaces)
{
    robotik::RoboticCell cell;
    EXPECT_FALSE(cells::pair::create(cell, {})) << "no driver";
    EXPECT_TRUE(cell.robots().empty());
    cells::pair::Drivers drivers;
    drivers.left = std::make_unique<StillDriver>();
    drivers.right_2 = std::make_unique<StillDriver>();
    cells::pair::View const pair =
        robotik::require(cells::pair::create(cell, std::move(drivers)));
    EXPECT_EQ(pair.right_2.robot().id(), "right-2");
    EXPECT_NE(cell.devices().robot().findSensor<robotik::Camera>("top_camera"),
              nullptr);
    robotik::require(cell.activate());
    EXPECT_EQ(cell.step(robotik::Seconds(0.01)),
              robotik::RobotRuntime::StepStatus::OK);
    EXPECT_NEAR(
        cell.requireRuntime("left").trueBase().pose.position.y, 0.6, 1e-12);

    // A robot on a robot.
    robotik::RoboticCell mobile;
    cells::carrier::Drivers two;
    two.base = std::make_unique<StillDriver>();
    two.arm = std::make_unique<StillDriver>();
    (void)robotik::require(cells::carrier::create(mobile, std::move(two)));
    robotik::require(mobile.activate());
    EXPECT_NEAR(
        mobile.requireRuntime("arm").trueBase().pose.position.z, 0.22, 1e-12);
}

// -----------------------------------------------------------------------------
TEST(CellSource, RefusesTwoPartsWithOneName)
{
    robotik::CellDesc pair = world("tests/data/worlds/pair.world.yaml");
    EXPECT_TRUE(robotik::writeCellSource(pair, "pair.world.yaml"));
    pair.entities[1].id = "left";
    EXPECT_FALSE(robotik::writeCellSource(pair, "pair.world.yaml"));
    pair.entities[1].id = "view";
    EXPECT_FALSE(robotik::writeCellSource(pair, "pair.world.yaml"));
    pair.entities.clear();
    EXPECT_FALSE(robotik::writeCellSource(pair, "pair.world.yaml"));
}

// -----------------------------------------------------------------------------
TEST(RobotSource, AViewRefusesAnotherRobot)
{
    // The right joints, and no actuator yet.
    robotik::RoboticCell cell;
    robotik::RobotRuntime& bare =
        cell.addRobot("arm", robotik::Urdf{ robots::arm::URDF });
    auto const refused = robots::arm::view(bare.robot());
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("robot 'arm' has no actuator 'arm'"),
              std::string::npos)
        << refused.error();
    EXPECT_NE(refused.error().find("sensor 'wrist_camera': call configure"),
              std::string::npos)
        << "all that is missing: " << refused.error();
    EXPECT_FALSE(robots::cart_2::view(bare.robot())) << "other joints";
}

// -----------------------------------------------------------------------------
TEST(RobotSource, CreateMakesTwoRobotsOfOneKind)
{
    using namespace robotik::literals;
    // ************************************************************************
    //! A base whose wheels turn at the speed asked.
    // ************************************************************************
    class Wheels final: public robotik::RobotBackend
    {
    public:

        // -------------------------------------------------------------------------
        void attach(robotik::RobotIo&) override {}
        // -------------------------------------------------------------------------
        void reset(robotik::RobotIo&) override {}
        // -------------------------------------------------------------------------
        void write(robotik::RobotIo&, robotik::Seconds) noexcept override {}
        // -------------------------------------------------------------------------
        void read(robotik::RobotIo& p_io) noexcept override
        {
            for (robotik::JointId id = 0; id < p_io.countJoints(); ++id)
            {
                bool const turns =
                    p_io.mode(id) == robotik::JointMode::Velocity;
                p_io.measureJoint(id, 0.0, turns ? p_io.target(id) : 0.0);
            }
        }
    };
    robotik::RoboticCell cell;
    robots::cart_2::View const first = robotik::require(
        robots::cart_2::create(cell, std::make_unique<Wheels>(), "first"));
    robots::cart_2::View const second = robotik::require(
        robots::cart_2::create(cell, std::make_unique<Wheels>(), "second"));
    EXPECT_EQ(first.robot().id(), "first");
    // A refusal leaves the cell as it was: the same name is still free.
    EXPECT_FALSE(robots::cart_2::create(cell, nullptr, "third"));
    EXPECT_EQ(cell.robots().size(), 2U);
    robotik::require(cell.activate());
    (void)second.drive().drive({ 0.2_mps, 0.0_mps, 0.0_rad_per_s });
    EXPECT_EQ(cell.step(0.01_s), robotik::RobotRuntime::StepStatus::OK);
    EXPECT_NEAR(second.left_wheel_joint().velocity().value(), 2.0, 1e-9);
    EXPECT_EQ(first.left_wheel_joint().velocity().value(), 0.0);
}

// -----------------------------------------------------------------------------
TEST(RobotSource, AnAliasIsAFreeNameOfAJoint)
{
    auto const error = [](char const* p_alias)
    {
        robotik::CellDesc cell = world(GENERATED);
        cell.entities.front().aliases = { { p_alias, "joint1" } };
        auto const source = robotik::writeRobotSource(cell, "arm", "x");
        return source ? "" : source.error();
    };
    EXPECT_EQ(error("waist"), "");
    EXPECT_EQ(error("joint2"),
              "aliases.joint2: a part of the robot has this name already");
    EXPECT_EQ(error("cup"),
              "aliases.cup: a part of the robot has this name already");
    EXPECT_EQ(error("my-waist"),
              "aliases.my-waist: not a name for C++ (letters, digits and _)");
    EXPECT_EQ(error("class"),
              "aliases.class: not a name for C++ (letters, digits and _)");

    // A joint that does not exist is found when the world is read.
    auto const unknown = robotik::readWorld(robotik::ConfigNode::parse(R"(
id: cell
entities:
  - id: robot
    use: robotik.robots.generic.arm6.arm_6axis
    aliases: { shoulder: joint9 }
)")
                                                .take(),
                                            ".",
                                            testAssets());
    ASSERT_FALSE(unknown);
    EXPECT_NE(unknown.error().find("no moving joint 'joint9'"),
              std::string::npos)
        << unknown.error();
}

// -----------------------------------------------------------------------------
//! The tool is in the model of the program: its joints, its tip, its devices.
TEST(RobotSource, ARobotWithItsToolItsSensorsAndItsMotors)
{
    Twins twins(
        GENERATED, "picker", robots::picker::URDF, robots::picker::configure);
    robotik::JointSet const& read = twins.read->joints();
    robotik::JointSet const& compiled = twins.compiled->joints();
    ASSERT_EQ(read.countJoints(), 8U);
    ASSERT_EQ(compiled.countJoints(), 8U);
    for (robotik::JointId id = 0; id < 8U; ++id)
    {
        EXPECT_EQ(read.name(id), compiled.name(id));
        EXPECT_EQ(read.isPrismatic(id), compiled.isPrismatic(id));
    }
    // The tip of the tool is at the same place.
    EXPECT_EQ(twins.read->tool(), "tcp");
    EXPECT_EQ(twins.compiled->tool(), "tcp");
    robotik::Pose const a = twins.read->requireFramePose("tcp");
    robotik::Pose const b = twins.compiled->requireFramePose("tcp");
    EXPECT_LT(robotik::norm(a.position - b.position), 1e-12);

    robotik::ImuDesc const& left =
        twins.read->requireSensor<robotik::Imu>("imu").config();
    robotik::ImuDesc const& right =
        twins.compiled->requireSensor<robotik::Imu>("imu").config();
    EXPECT_EQ(right.parent, "link3");
    EXPECT_EQ(left.parent, right.parent);
    EXPECT_EQ(left.mount.position.z, right.mount.position.z);
    EXPECT_EQ(left.frequency.value(), right.frequency.value());
    EXPECT_EQ(left.latency.value(), right.latency.value());
    EXPECT_EQ(left.accelerometer.bias.value(),
              right.accelerometer.bias.value());
    EXPECT_EQ(left.accelerometer.max.value(), right.accelerometer.max.value());
    EXPECT_EQ(left.gyroscope.sigma.value(), right.gyroscope.sigma.value());
    EXPECT_EQ(left.gyroscope.max.value(), right.gyroscope.max.value());
    robotik::RangeScannerDesc const& scan =
        twins.compiled->requireSensor<robotik::RangeScanner>("lidar").config();
    EXPECT_EQ(scan.beams, 90U);
    EXPECT_EQ(scan.field_of_view.value(),
              twins.read->requireSensor<robotik::RangeScanner>("lidar")
                  .config()
                  .field_of_view.value());

    robotik::HardwareProfile const profile = robots::picker::hardware();
    ASSERT_EQ(profile.motors.size(), 2U);
    EXPECT_EQ(profile.motors[1].joint, "joint2");
    EXPECT_EQ(profile.motors[1].id, 2);
    EXPECT_TRUE(profile.motors[1].reversed);
    EXPECT_EQ(profile.revision, "B");
    EXPECT_TRUE(profile.needs_serial);
    EXPECT_TRUE(profile.needs_calibration);
    EXPECT_TRUE(profile.needs_motors);
}

// -----------------------------------------------------------------------------
TEST(RobotSource, AViewHasThePostureTheSensorsAndTheLinks)
{
    using namespace robotik::literals;
    Twins twins(
        GENERATED, "picker", robots::picker::URDF, robots::picker::configure);
    for (robotik::Robot* robot : { twins.read, twins.compiled })
    {
        robots::picker::View const picker =
            robotik::require(robots::picker::view(*robot));
        EXPECT_EQ(&picker.imu(), robot->findSensor<robotik::Imu>("imu"));
        EXPECT_EQ(&picker.gripper(),
                  robot->findActuator<robotik::JointGroup>("gripper"));
        EXPECT_EQ(picker.link3().pose().position.z,
                  robot->requireFramePose("link3").position.z);
        EXPECT_EQ(picker.tool().pose().position.x,
                  picker.tcp().pose().position.x);

        robots::picker::Posture goal = picker.home();
        EXPECT_EQ(goal.joint2.value(), 0.3);
        goal.joint2 = 0.5_rad;
        goal.gripper_finger_left_joint = 0.01_m;
        EXPECT_LT(
            robotik::distance(
                picker.poseAt(picker.tool(), goal).position,
                robot->requireFramePose(robot->tool(), goal.named()).position)
                .value(),
            1e-12);
        // The way back: a posture that puts the tool there.
        robotik::Pose const there = picker.poseAt(picker.tool(), goal);
        auto const found = picker.postureAt(
            picker.tool(), there, picker.posture(), robotik::IkGoal::Position);
        ASSERT_TRUE(found);
        EXPECT_TRUE(
            robotik::isNear(picker.poseAt(picker.tool(), *found).position,
                            there.position,
                            0.001_m));
        EXPECT_FALSE(picker.postureAt(
            picker.tool(), { { 9.0, 0.0, 0.0 }, there.rotation }, goal));
        picker.moveTo(goal);
        EXPECT_EQ(robot->joints().target(1U), 0.5);
        EXPECT_EQ(robot->joints().target(6U), 0.01);
        EXPECT_FALSE(picker.hasReached());
        picker.hold();
        EXPECT_EQ(robot->joints().target(1U), picker.posture().joint2.value());
        picker.release();
        EXPECT_EQ(robot->joints().mode(1U), robotik::JointMode::Disabled);
    }
}

// -----------------------------------------------------------------------------
TEST(RobotSource, AWrongHardwareIsFoundWhenTheWorldIsRead)
{
    auto const error = [](std::string const& p_hardware)
    {
        auto const read = robotik::readWorld(robotik::ConfigNode::parse(R"(
id: cell
entities:
  - id: robot
    use: robotik.robots.generic.arm6.arm_6axis
    hardware: )" + p_hardware + "\n")
                                                 .take(),
                                             ".",
                                             testAssets());
        return read ? "" : read.error();
    };
    EXPECT_EQ(error("{ motors: { joint1: { id: 1 } } }"), "");
    EXPECT_THAT(error("{ motors: { elbow: { id: 1 } } }"),
                HasSubstr("motors.elbow: the model has no such moving joint"));
    EXPECT_THAT(error("{ motors: { joint1: { ratio: 2.0 } } }"),
                HasSubstr("give its number on the bus"));
    EXPECT_THAT(error("{ motors: { joint1: { id: 1, gear: 2.0 } } }"),
                HasSubstr("gear"));
    EXPECT_THAT(error("{ require: [luck] }"),
                HasSubstr("'luck' is not serial, calibration nor motors"));
}

// -----------------------------------------------------------------------------
TEST(RobotSource, SaysWhatIsMissing)
{
    robotik::CellDesc const both = world(GENERATED);
    auto const source = robotik::writeRobotSource(both, "arm", "x").take();
    EXPECT_TRUE(source.left_out.empty());
    EXPECT_EQ(source.text.find("Not in this file"), std::string::npos);
    // A tool held by another link than its first one.
    robotik::CellDesc turned = world(GENERATED);
    turned.entities.back().attach->frame = "tcp";
    auto const without =
        robotik::writeRobotSource(turned, "picker", "x").take();
    EXPECT_EQ(without.left_out, (std::vector<std::string>{ "tool fingers" }));
    EXPECT_NE(without.text.find("Not in this file, add it yourself: "
                                "tool fingers."),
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
              "which robot: arm, cart-2 or picker?");
    EXPECT_EQ(robotik::writeRobotSource(both, "leg", "x").error(),
              "no robot 'leg': arm, cart-2 or picker?");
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
