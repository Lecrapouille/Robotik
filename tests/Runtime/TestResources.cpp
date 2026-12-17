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
        resources.acquire({ resources.require("arm") }, 1U);
    ASSERT_TRUE(lease);
    EXPECT_EQ(resources.getOwner(arm), 1U);

    robotik::Conflict const conflict =
        resources.findConflict(std::vector{ resources.require("arm") });
    ASSERT_TRUE(conflict);
    EXPECT_EQ(conflict.resource, arm);
    EXPECT_EQ(conflict.owner, 1U);
    EXPECT_FALSE(resources.acquire({ resources.require("arm") }, 2U));

    lease.release();
    EXPECT_EQ(resources.getOwner(arm), robotik::NO_OWNER);
    EXPECT_TRUE(resources.acquire({ resources.require("arm") }, 2U));
}

// -----------------------------------------------------------------------------
TEST(ResourceManager, SharedLeasesCoexist)
{
    ResourceManager resources;
    auto const camera = resources.add("camera");
    auto a =
        resources.acquire({ resources.require("camera", Access::Shared) }, 1U);
    auto b =
        resources.acquire({ resources.require("camera", Access::Shared) }, 2U);
    EXPECT_TRUE(a);
    EXPECT_TRUE(b);
    EXPECT_EQ(resources.countUsers(camera), 2U);
    EXPECT_FALSE(resources.acquire({ resources.require("camera") }, 3U));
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
        EXPECT_FALSE(resources.acquire(needs, 1U));
    }
    EXPECT_EQ(resources.getOwner(arm), robotik::NO_OWNER);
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

    robotik::ResourceLease lease = resources.acquire(needs, 1U);
    ASSERT_TRUE(lease);
    EXPECT_EQ(lease.getResources().size(), 2U);
    EXPECT_EQ(resources.getOwner(camera), 1U);
    EXPECT_EQ(resources.countUsers(camera), 0U);
    lease.release();
    EXPECT_EQ(resources.getOwner(camera), robotik::NO_OWNER);
    EXPECT_EQ(resources.getOwner(arm), robotik::NO_OWNER);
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
