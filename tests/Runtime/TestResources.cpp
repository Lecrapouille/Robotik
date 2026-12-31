// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Faults/Faults.hpp"
#include "RobotIK/Robot/Resources.hpp"

using robotik::Access;
using robotik::ResourceManager;

// -----------------------------------------------------------------------------
TEST(ResourceManager, ExclusiveLeaseBlocksOthers)
{
    ResourceManager resources;
    auto const arm = resources.add("arm");
    EXPECT_EQ(resources.add("arm"), arm);
    EXPECT_EQ(resources.find("arm"), arm);

    robotik::ResourceLease lease =
        resources.acquire({ resources.require("arm") });
    ASSERT_TRUE(lease);
    EXPECT_EQ(resources.owner(arm), 1U);

    robotik::Conflict const conflict =
        resources.findConflict(std::vector{ resources.require("arm") });
    ASSERT_TRUE(conflict);
    EXPECT_EQ(conflict.resource, arm);
    EXPECT_EQ(conflict.owner, 1U);
    EXPECT_FALSE(resources.acquire({ resources.require("arm") }));

    lease.release();
    EXPECT_EQ(resources.owner(arm), robotik::NO_OWNER);
    EXPECT_TRUE(resources.acquire({ resources.require("arm") }));
}

// -----------------------------------------------------------------------------
TEST(ResourceManager, SharedLeasesCoexist)
{
    ResourceManager resources;
    auto const camera = resources.add("camera");
    auto a = resources.acquire({ resources.require("camera", Access::Shared) });
    auto b = resources.acquire({ resources.require("camera", Access::Shared) });
    EXPECT_TRUE(a);
    EXPECT_TRUE(b);
    EXPECT_EQ(resources.countUsers(camera), 2U);
    EXPECT_FALSE(resources.acquire({ resources.require("camera") }));
    {
        robotik::ResourceLease moved = std::move(a);
        EXPECT_FALSE(a);
    }
    EXPECT_EQ(resources.countUsers(camera), 1U);
}

// -----------------------------------------------------------------------------
TEST(ResourceManager, InvalidIdIsAConflict)
{
    ResourceManager resources;
    auto const arm = resources.add("arm");
    for (robotik::ResourceId const id :
         { robotik::NO_RESOURCE, static_cast<robotik::ResourceId>(arm + 1U) })
    {
        std::vector<robotik::ResourceRequirement> const needs{ { id } };
        robotik::Conflict const conflict = resources.findConflict(needs);
        EXPECT_TRUE(conflict);
        EXPECT_TRUE(conflict.invalid);
        EXPECT_FALSE(resources.acquire(needs));
    }
    EXPECT_EQ(resources.owner(arm), robotik::NO_OWNER);
}

// -----------------------------------------------------------------------------
TEST(ResourceManager, DuplicatedRequirementIsMerged)
{
    ResourceManager resources;
    auto const camera = resources.add("camera");
    auto const arm = resources.add("arm");
    std::vector<robotik::ResourceRequirement> const needs{
        { arm }, { camera, Access::Shared }, { camera }, { arm }
    };
    std::vector<robotik::ResourceRequirement> const merged =
        robotik::normalize(needs);
    ASSERT_EQ(merged.size(), 2U);
    EXPECT_EQ(merged[0].id, camera);
    EXPECT_EQ(merged[0].access, Access::Exclusive);
    EXPECT_EQ(merged[1].id, arm);

    robotik::ResourceLease lease = resources.acquire(needs);
    ASSERT_TRUE(lease);
    EXPECT_EQ(lease.resources().size(), 2U);
    EXPECT_EQ(resources.owner(camera), 1U);
    EXPECT_EQ(resources.countUsers(camera), 0U);
    lease.release();
    EXPECT_EQ(resources.owner(camera), robotik::NO_OWNER);
    EXPECT_EQ(resources.owner(arm), robotik::NO_OWNER);
}

// -----------------------------------------------------------------------------
TEST(ResourceManager, FailedResourceIsUnavailable)
{
    ResourceManager resources;
    resources.add("gripper");
    resources.fail("gripper");
    EXPECT_FALSE(resources.isAvailable("gripper"));
    robotik::Conflict const conflict =
        resources.findConflict(std::vector{ resources.require("gripper") });
    EXPECT_TRUE(conflict.unavailable);
    EXPECT_FALSE(resources.acquire({ resources.require("gripper") }));
    resources.restoreAll();
    EXPECT_TRUE(resources.isAvailable("gripper"));
    EXPECT_THROW((void)resources.require("unknown"), std::invalid_argument);
}

// ****************************************************************************
//! A body whose joints are also those of a head and of an arm.
// ****************************************************************************
class Overlap: public ::testing::Test
{
protected:

    // -------------------------------------------------------------------------
    Overlap()
    {
        resources.overlap(body.id, head.id);
        resources.overlap(arm.id, body.id);
        resources.overlap(body.id, arm.id); // Said twice: once.
    }

    ResourceManager resources;
    robotik::ResourceRequirement body{ resources.add("body") };
    robotik::ResourceRequirement head{ resources.add("head") };
    robotik::ResourceRequirement arm{ resources.add("arm") };
};

// -----------------------------------------------------------------------------
TEST_F(Overlap, APartAndItsWholeAreNotHeldTogether)
{
    EXPECT_EQ(resources.overlaps(body.id).size(), 2U);
    {
        auto const lease = resources.acquire({ head });
        ASSERT_TRUE(lease);
        EXPECT_FALSE(resources.acquire({ body }));
        // The conflict names the part that blocks, and who holds it.
        auto const conflict = resources.findConflict(std::vector{ body });
        EXPECT_EQ(conflict.resource, head.id);
        EXPECT_EQ(conflict.owner, 1U);
        // Two parts of one whole do not block each other.
        EXPECT_TRUE(resources.acquire({ arm }));
    }
    {
        auto const lease = resources.acquire({ body });
        EXPECT_FALSE(resources.acquire({ head }));
    }
    // One skill may ask for both, and shared leases go together.
    EXPECT_TRUE(resources.acquire({ body, head, arm }));
    auto const seen = resources.acquire({ { head.id, Access::Shared } });
    EXPECT_TRUE(resources.acquire({ { body.id, Access::Shared } }));
    EXPECT_FALSE(resources.acquire({ body }));
}

// -----------------------------------------------------------------------------
TEST_F(Overlap, ABrokenPartBreaksTheWholeAndNotTheOtherParts)
{
    resources.fail("head");
    EXPECT_FALSE(resources.isAvailable("head"));
    EXPECT_FALSE(resources.isAvailable("body"));
    EXPECT_TRUE(resources.isAvailable("arm"));
    // Only the head goes to its safe state: the arm keeps its motors.
    EXPECT_TRUE(resources.hasFailed(head.id));
    EXPECT_FALSE(resources.hasFailed(body.id));
    EXPECT_FALSE(resources.acquire({ body }));
    EXPECT_TRUE(
        resources.acquire(std::vector{ body }, robotik::Faults::Accept));
    resources.restore("head");
    EXPECT_TRUE(resources.isAvailable("body"));

    resources.fail("body");
    EXPECT_FALSE(resources.isAvailable("head"));
    EXPECT_FALSE(resources.isAvailable("arm"));
}

// -----------------------------------------------------------------------------
TEST(ResourceManager, AGroupIsAShortWayToWriteItsMembers)
{
    ResourceManager resources;
    auto const left = resources.add("robot.left_arm");
    auto const right = resources.add("robot.right_arm");
    auto const voice = resources.add("robot.voice");
    robotik::require(resources.addGroup(
        { "robot.arms", { "robot.left_arm", "robot.right_arm" } }));
    // A group in a group, by its short name.
    robotik::require(resources.addGroup({ "robot.show", { "arms", "voice" } }));

    EXPECT_THAT(resources.findAll("arms"), ElementsAre(left, right));
    EXPECT_THAT(resources.findAll("robot.show"),
                ElementsAre(left, right, voice));
    EXPECT_THAT(resources.findAll("voice"), ElementsAre(voice));
    // Not a resource of its own: it cannot be held beside its members.
    EXPECT_EQ(resources.countResources(), 3U);
    EXPECT_THROW((void)resources.require("arms"), std::invalid_argument);

    auto const lease =
        resources.acquire(resources.requireAll({ "arms", "left_arm" }));
    ASSERT_TRUE(lease);
    EXPECT_EQ(lease.resources().size(), 2U);
    EXPECT_EQ(resources.owner(right), 1U);
    EXPECT_EQ(resources.owner(voice), robotik::NO_OWNER);
    // A fault may name it too.
    resources.fail("arms");
    EXPECT_FALSE(resources.isAvailable(left));
    EXPECT_FALSE(resources.isAvailable(right));
    resources.restore("arms");
    EXPECT_TRUE(resources.isAvailable(right));

    EXPECT_FALSE(resources.addGroup({ "robot.arms", { "voice" } }));
    EXPECT_FALSE(resources.addGroup({ "robot.voice", { "arms" } }));
    EXPECT_FALSE(resources.addGroup({ "empty", {} }));
    EXPECT_THAT(resources.addGroup({ "legs", { "left_leg" } }).error(),
                HasSubstr("no resource 'left_leg'"));
    EXPECT_THROW((void)resources.requireAll({ "voice", "legs" }),
                 std::invalid_argument);
}

// -----------------------------------------------------------------------------
TEST(FaultInjector, AnUnknownNameIsRefused)
{
    ResourceManager resources;
    resources.add("left.camera");
    resources.add("left.arm");
    auto const check = [&resources](char const* p_name)
    {
        robotik::Seconds const at(1.0);
        auto const planned =
            robotik::FaultInjector({ { at, p_name, true } }, {})
                .check(resources);
        auto const random =
            robotik::FaultInjector({}, { { p_name, robotik::Frequency(0.1) } })
                .check(resources);
        EXPECT_EQ(static_cast<bool>(planned), static_cast<bool>(random));
        return planned ? std::string() : planned.error();
    };
    EXPECT_EQ(check("camera"), "");
    EXPECT_EQ(check("left.camera"), "");
    EXPECT_EQ(check("camerra"),
              "faults: no resource 'camerra' (did you mean 'camera'?)");
    EXPECT_EQ(check("teapot"), "faults: no resource 'teapot'");
    resources.add("right.camera");
    EXPECT_THAT(check("camera"), HasSubstr("several robots have one"));
    EXPECT_THROW(resources.fail("camerra"), std::invalid_argument);
    EXPECT_THROW(resources.restore("camerra"), std::invalid_argument);
}

// -----------------------------------------------------------------------------
TEST(FaultInjector, ScheduledAndRandomFaultsAreReplayable)
{
    auto run = [](robotik::Seed p_seed)
    {
        ResourceManager resources;
        resources.add("camera");
        resources.add("gripper");
        robotik::FaultInjector faults(
            { { robotik::Seconds(0.5), "camera", true },
              { robotik::Seconds(1.0), "camera", false } },
            { { "gripper", robotik::Frequency(0.5) } });
        faults.reset(p_seed);
        std::vector<int> history;
        robotik::Seconds const dt(0.01);
        for (int i = 1; i <= 300; ++i)
        {
            faults.update(resources, robotik::Seconds(i * 0.01), dt);
            history.push_back((resources.isAvailable("camera") ? 1 : 0) +
                              (resources.isAvailable("gripper") ? 2 : 0));
        }
        return history;
    };
    std::vector<int> const first = run(robotik::Seed{ 3 });
    EXPECT_EQ(first, run(robotik::Seed{ 3 }));
    EXPECT_EQ(first[10] & 1, 1);
    EXPECT_EQ(first[60] & 1, 0);
    EXPECT_EQ(first[150] & 1, 1);
    EXPECT_EQ(first.back() & 2, 0) << "rate 0.5/s over 3 s should fail";
}

// -----------------------------------------------------------------------------
TEST(ResourceManager, TwoLeasesAreNeverTakenForOneAnother)
{
    // The caller gave the number of the holder before: two holders with the
    // same number commanded the robot of each other.
    ResourceManager resources;
    auto const left = resources.add("left.arm");
    auto const right = resources.add("right.arm");
    auto const mine = resources.acquire({ resources.require("left.arm") });
    auto const yours = resources.acquire({ resources.require("right.arm") });
    EXPECT_NE(mine.owner(), yours.owner());
    {
        robotik::WriterScope const scope(mine);
        EXPECT_TRUE(resources.mayWrite(std::vector{ left }));
        EXPECT_FALSE(resources.mayWrite(std::vector{ right }));
    }
    EXPECT_FALSE(resources.mayWrite(std::vector{ left }))
        << "a command without the lease";
}
