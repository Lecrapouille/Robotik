// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Resources.hpp
//! Tracks which robot devices are available and which skills may use them.
//!
//! A failure is an unavailable resource: there is no fault code per skill.
//! A skill that needs a failed resource cannot start; the
//! @ref robotik::SkillScheduler stops the running ones. Each resource is a
//! small @ref robotik::ResourceId, found once from its name, that indexes
//! one array per quantity.
//!
//! @par Contract
//! - Promises: a resource is held by one skill at most; a failure is seen by
//!   every skill that needs the resource, at the next scheduling.
//! - Expects: names found once (@c require), then the ids used.
//! - Errors: an unknown name throws @c std::invalid_argument; an unknown id
//!   in a requirement is a conflict (nothing is acquired).
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Raise.hpp"
#include "RobotIK/Common/Result.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <array>
#include <cstdint>
#include <initializer_list>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

//! Index of a resource in its @ref ResourceManager.
using ResourceId = std::uint16_t;
//! No resource (e.g. not found, no conflict).
inline constexpr ResourceId NO_RESOURCE = 0xFFFFU;

//! The number of a reservation. The manager gives it and never gives it twice,
//! so two holders cannot be taken for one another. To know which skill holds a
//! resource, ask @c SkillScheduler::holder.
using OwnerId = std::uint64_t;
//! No reservation.
inline constexpr OwnerId NO_OWNER = 0U;

//! Why a resource is unavailable. Several causes may hold at once, and each
//! ends on its own: the resource works again only when none is left, so the
//! end of one fault never hides another one.
enum class FaultCause : std::uint8_t
{
    INJECTED = 1U << 0U, //!< A fault of the scenario, the operator or a test.
    LINK = 1U << 1U,     //!< The backend lost the link to the robot.
    MOTOR = 1U << 2U,    //!< A motor of this actuator is in fault.
};

// ****************************************************************************
//! Access mode of a reservation.
// ****************************************************************************
enum class Access : std::uint8_t
{
    Shared,    //!< Several holders at once (a camera stream).
    Exclusive, //!< One holder (an arm, a gripper).
};

// ****************************************************************************
//! What a failed resource means for a request.
// ****************************************************************************
enum class Faults : std::uint8_t
{
    Refuse, //!< The request is refused.
    Accept, //!< The request takes it anyway: a stop must hold what still works.
};

// ****************************************************************************
//! One resource a skill needs, with its access mode.
//!
//! Build it with @ref ResourceManager::require, which checks the name.
//!
//! @code
//! robotik::ResourceRequirement const arm = resources.require("arm");
//! robotik::ResourceRequirement const eye =
//!     resources.require("camera", robotik::Access::Shared);
//! @endcode
// ****************************************************************************
struct ResourceRequirement
{
    //! Resource needed.
    ResourceId id = NO_RESOURCE;
    //! Alone or shared with other holders.
    Access access = Access::Exclusive;
};

// ****************************************************************************
//! Why a set of requirements cannot be acquired now.
//!
//! @code
//! if (robotik::Conflict const c = resources.findConflict(needs))
//!     std::cout << resources.name(c.resource)
//!               << (c.unavailable ? " failed" : " is busy") << '\n';
//! @endcode
// ****************************************************************************
struct Conflict
{
    //! First blocking resource, @ref NO_RESOURCE when there is no conflict.
    ResourceId resource = NO_RESOURCE;
    //! Exclusive holder of that resource, or @ref NO_OWNER.
    OwnerId owner = NO_OWNER;
    //! True when the resource failed rather than being busy.
    bool unavailable = false;
    //! True when the requirement names no known resource (for example
    //! @ref NO_RESOURCE). Then @ref resource may be @ref NO_RESOURCE too.
    bool invalid = false;

    //! @return True when there is a conflict.
    [[nodiscard]] explicit operator bool() const
    {
        return resource != NO_RESOURCE || invalid;
    }
};

// ****************************************************************************
//! A name for several resources, as data: @c both_arms for @c left_arm and
//! @c right_arm.
//!
//! In a world file: @c groups: @c { both_arms: [left_arm, right_arm] }.
// ****************************************************************************
struct ResourceGroup
{
    //! Its name, which no resource has.
    std::string name{};
    //! Its resources, or groups declared before it.
    std::vector<std::string> members{};
};

// ----------------------------------------------------------------------------
//! Sorts requirements by id and merges the duplicates: a resource asked
//! twice is kept once, and exclusive access wins over shared access.
//! @param p_requirements Requirements, maybe with duplicates.
//! @return One requirement per resource, sorted by id.
// ----------------------------------------------------------------------------
[[nodiscard]] std::vector<ResourceRequirement>
normalize(std::span<ResourceRequirement const> p_requirements);

class ResourceManager;

// ----------------------------------------------------------------------------
//! Names the resource of a device: @c left.camera is the camera of the robot
//! @c left. Two robots may then both have a device @c camera.
//! @param p_robot Id of the robot carrying the device; empty for a robot
//!   built without id (a test), whose resources keep the device name.
//! @param p_device Name of the device on its robot.
//! @return @c <robot>.<device>, or @p_device alone.
// ----------------------------------------------------------------------------
[[nodiscard]] inline std::string resourceName(std::string_view p_robot,
                                              std::string_view p_device)
{
    return p_robot.empty()
               ? std::string(p_device)
               : std::string(p_robot) + "." + std::string(p_device);
}

// ****************************************************************************
//! Reserves devices and releases them automatically when this object is
//! destroyed.
//!
//! A skill that ends early must release its reserved arm, including after an
//! exception or cancellation. Move this object to keep the reservation. It
//! cannot be copied, which prevents two owners from releasing the same
//! reservation.
//!
//! @code
//! {
//!     robotik::ResourceLease lease =
//!         resources.acquire({ resources.require("arm") });
//!     if (!lease)
//!         return; // busy or failed
//!     // ... use the arm
//! } // the arm is free again
//! @endcode
// ****************************************************************************
class ResourceLease: private compages::NotCopiable
{
    // The manager creates and clears the reservation.
    friend class ResourceManager;
    // Finds the manager whose writer changes.
    friend class WriterScope;

public:

    //! Maximum number of resources held by one reservation.
    static constexpr std::size_t CAPACITY = 16U;

    //! An empty reservation that holds no resources.
    ResourceLease() = default;
    //! Takes the reservation of @p_other, which becomes empty.
    ResourceLease(ResourceLease&& p_other) noexcept;
    //! Releases the current reservation, then takes the one of @p_other.
    ResourceLease& operator=(ResourceLease&& p_other) noexcept;
    //! Releases the resources.
    ~ResourceLease();

    // -------------------------------------------------------------------------
    //! Release the reserved resources now. This object then holds nothing.
    // -------------------------------------------------------------------------
    void release();

    // -------------------------------------------------------------------------
    //! @return True when resources are reserved. An empty object means the
    //! reservation was refused; see @ref ResourceManager::acquire.
    // -------------------------------------------------------------------------
    [[nodiscard]] explicit operator bool() const
    {
        return m_manager != nullptr;
    }

    // -------------------------------------------------------------------------
    //! @return The number of this reservation (@ref ResourceManager::owner).
    // -------------------------------------------------------------------------
    [[nodiscard]] OwnerId owner() const
    {
        return m_owner;
    }

    // -------------------------------------------------------------------------
    //! @return The resources held, with their access mode, sorted by id.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<ResourceRequirement const> resources() const
    {
        return { m_items.data(), m_count };
    }

private:

    //! The manager that made this reservation, or null for an empty
    //! reservation.
    ResourceManager* m_manager = nullptr;
    //! Its number, given by the manager.
    OwnerId m_owner = NO_OWNER;
    //! Resources held (the first @ref m_count).
    std::array<ResourceRequirement, CAPACITY> m_items{};
    //! Number of resources held.
    std::uint8_t m_count = 0;
};

// ****************************************************************************
//! The resources of the robots, who holds them, and which ones failed.
//!
//! A resource is a part that two skills must not use at once in conflicting
//! ways: one arm, one gripper, a zone of the table. Exclusive access has
//! one holder; shared access (a camera stream) has many. A resource also has
//! a health: a fault makes it unavailable, and the scheduler stops the
//! skills that hold it.
//!
//! Sensors and actuators declare themselves under the name of their robot
//! and their own (@c left.arm, see @ref resourceName and @ref DeviceSet); a
//! scenario logic may add more (a table, a shared zone). The manager only
//! answers and records; it never stops a skill itself (the
//! @ref SkillScheduler does). With several robots, one manager holds the
//! resources of the whole world: two robots may both have an @c arm.
//!
//! Two resources may overlap (@ref overlap): the group @c body holds the joints
//! of the group @c head. A lease on one is then a conflict for the other, and
//! a fault of one makes the other unavailable. This is not transitive: @c head
//! and @c left_arm both overlap @c body, and two skills may hold them together.
//!
//! A group (@ref addGroup) is a short way to write several names. It is not a
//! resource: a skill that asks for @c both_arms holds the two arms, and
//! conflicts with a skill that holds one of them.
//!
//! @code
//! robotik::ResourceManager resources;
//! resources.add("arm");
//! resources.add("camera");
//! auto lease = resources.acquire({ resources.require("arm"),
//!     resources.require("camera", robotik::Access::Shared) });
//! resources.fail("camera"); // fault injection or real failure
//! @endcode
// ****************************************************************************
class ResourceManager
{
    // One object releases reserved devices; the other marks which caller is
    // sending commands; the third opens the scope of the safe states.
    friend class ResourceLease;
    friend class WriterScope;
    friend class SafetyScope;

public:

    // -------------------------------------------------------------------------
    //! Reserve all requested resources together, or reserve none. Merge
    //! duplicate requests first; see @ref normalize.
    //! @param p_requirements Resources wanted (at most
    //!   @ref ResourceLease::CAPACITY different ones).
    //! @param p_faults Whether a failed resource is a reason to refuse.
    //! @return The lease; an empty lease on conflict (ask
    //!   @ref findConflict why).
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceLease
    acquire(std::span<ResourceRequirement const> p_requirements,
            Faults p_faults = Faults::Refuse);

    // -------------------------------------------------------------------------
    //! @copydoc acquire(std::span<ResourceRequirement const>, Faults)
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceLease
    acquire(std::initializer_list<ResourceRequirement> p_requirements,
            Faults p_faults = Faults::Refuse)
    {
        return acquire(std::span<ResourceRequirement const>(
                           p_requirements.begin(), p_requirements.size()),
                       p_faults);
    }

    // -------------------------------------------------------------------------
    //! Builds a requirement on a known resource.
    //! @param p_name Resource name.
    //! @param p_access Alone or shared.
    //! @return The requirement.
    //! @throws std::invalid_argument for an unknown name.
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceRequirement
    require(std::string_view p_name, Access p_access = Access::Exclusive) const
    {
        ResourceId const id = find(p_name);
        if (id == NO_RESOURCE)
        {
            raise<std::invalid_argument>(describeUnknown(p_name));
        }
        return { id, p_access };
    }

    // -------------------------------------------------------------------------
    //! Builds the requirements on several resources, or on the members of a
    //! group.
    //! @code
    //! spec.resources = resources.requireAll({ "both_arms", "voice" });
    //! @endcode
    //! @param p_names Names of resources and of groups.
    //! @param p_access Alone or shared, for all of them.
    //! @return One requirement per resource; an arm named twice is there twice,
    //!   which changes nothing (@ref normalize).
    //! @throws std::invalid_argument for an unknown name.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<ResourceRequirement>
    requireAll(std::initializer_list<std::string_view> p_names,
               Access p_access = Access::Exclusive) const
    {
        std::vector<ResourceRequirement> all;
        for (std::string_view const name : p_names)
        {
            std::vector<ResourceId> const ids = findAll(name);
            if (ids.empty())
            {
                raise<std::invalid_argument>(describeUnknown(name));
            }
            for (ResourceId const id : ids)
            {
                all.push_back({ id, p_access });
            }
        }
        return all;
    }

    // -------------------------------------------------------------------------
    //! Tells why requirements cannot be acquired now, without acquiring
    //! them: the scheduler shows it while a skill waits.
    //! @param p_requirements Resources wanted.
    //! @param p_faults Whether a failed resource is a reason.
    //! @return The first reason; an empty conflict when all are free. Its
    //!   resource is the one that blocks: @c head for a request of @c body,
    //!   when a skill holds the head.
    // -------------------------------------------------------------------------
    [[nodiscard]] Conflict
    findConflict(std::span<ResourceRequirement const> p_requirements,
                 Faults p_faults = Faults::Refuse) const;

    // -------------------------------------------------------------------------
    //! Checks that the current @ref writer may command a part of the robot.
    //! An actuator calls it before each command (@ref Actuator::checkWriter).
    //!
    //! | Writer | May command |
    //! |--------|-------------|
    //! | The holder of a lease, in its @ref WriterScope (a skill) | what it holds alone, nothing else: a free resource that it did not declare is refused too |
    //! | The code in no scope | what nobody holds |
    //! | The robot, for a safe state | everything |
    //!
    //! Why a skill may not use a free resource: the same command would fail on
    //! the day when another skill holds it. The mistake is thus found at the
    //! first test, whatever runs beside.
    //! @param p_ids The resources that this part belongs to: a joint may be in
    //!   the group @c head and in the group @c body, and the holder of either
    //!   may command it. Empty: nothing guards the part, no check.
    //! @param p_what What is written, for the message ("joint1").
    //! @throws std::logic_error when the writer has no right: a command that
    //!   bypasses the scheduler is a mistake in the code.
    // -------------------------------------------------------------------------
    void checkWrite(std::span<ResourceId const> p_ids,
                    std::string_view p_what) const
    {
        if (!mayWrite(p_ids))
        {
            raise<std::logic_error>(describeRefusal(p_ids, p_what));
        }
    }

    // -------------------------------------------------------------------------
    //! @return False when @ref checkWrite would throw.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool
    mayWrite(std::span<ResourceId const> p_ids) const noexcept;

    // -------------------------------------------------------------------------
    //! Says that two resources share a part of the robot. The actuators call it
    //! when they find that they move the same joint; a scenario logic may call
    //! it for two zones of a table. At setup, not in the cycle.
    //! @param p_a A resource.
    //! @param p_b Another one. Twice the same pair changes nothing.
    // -------------------------------------------------------------------------
    void overlap(ResourceId p_a, ResourceId p_b);

    // -------------------------------------------------------------------------
    //! Marks a resource failed: the skills that need it stop or cannot
    //! start, and its device goes to its safe state.
    //! @param p_id Resource.
    //! @param p_cause Why: a fault of another cause stays when this one ends.
    // -------------------------------------------------------------------------
    void fail(ResourceId p_id, FaultCause p_cause = FaultCause::INJECTED);

    // -------------------------------------------------------------------------
    //! Ends the fault of @p_cause on a resource. It works again when no
    //! fault of another cause holds (@ref isAvailable).
    //! @param p_id Resource.
    //! @param p_cause The cause that ends.
    // -------------------------------------------------------------------------
    void restore(ResourceId p_id, FaultCause p_cause = FaultCause::INJECTED);

    // -------------------------------------------------------------------------
    //! Same, by name; the name of a group fails its members.
    //! @throws std::invalid_argument for an unknown name: a fault that touches
    //!   nothing would make a test pass for nothing.
    // -------------------------------------------------------------------------
    void fail(std::string_view p_name,
              FaultCause p_cause = FaultCause::INJECTED)
    {
        for (ResourceRequirement const& one : requireAll({ p_name }))
        {
            fail(one.id, p_cause);
        }
    }

    // -------------------------------------------------------------------------
    //! Same, by name; the name of a group restores its members.
    //! @throws std::invalid_argument for an unknown name.
    // -------------------------------------------------------------------------
    void restore(std::string_view p_name,
                 FaultCause p_cause = FaultCause::INJECTED)
    {
        for (ResourceRequirement const& one : requireAll({ p_name }))
        {
            restore(one.id, p_cause);
        }
    }

    // -------------------------------------------------------------------------
    //! Ends the faults of @p_cause on every resource (a reset of the
    //! scenario). A lost link stays failed: the backend says when it is
    //! back.
    // -------------------------------------------------------------------------
    void restoreAll(FaultCause p_cause = FaultCause::INJECTED);

    // -------------------------------------------------------------------------
    //! Declares a resource.
    //! @param p_name Resource name, unique in the world: a device is named
    //!   after its robot (@ref resourceName).
    //! @return Its id; the existing id for a known name.
    //! @throws std::length_error when the manager is full (@ref NO_RESOURCE
    //!   resources).
    // -------------------------------------------------------------------------
    ResourceId add(std::string p_name)
    {
        ResourceId const id = insert(std::move(p_name));
        if (id == NO_RESOURCE)
        {
            raise<std::length_error>("Too many resources");
        }
        return id;
    }

    // -------------------------------------------------------------------------
    //! Finds a resource whose name may be missing (a name read in a file).
    //! A short name without a dot (@c camera) finds @c left.camera when no
    //! other resource ends with @c .camera: a scenario with one robot does
    //! not repeat its id.
    //! @param p_name Resource name, full (@c left.camera) or short.
    //! @return Its id, or @ref NO_RESOURCE when none or several match.
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceId find(std::string_view p_name) const;

    // -------------------------------------------------------------------------
    //! Finds a resource or the members of a group, full or short name.
    //! @param p_name Name read in a file.
    //! @return The resource alone, the members of the group, or nothing when no
    //!   name matches or when several do.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<ResourceId>
    findAll(std::string_view p_name) const;

    // -------------------------------------------------------------------------
    //! Names several resources together. At setup, after them.
    //! @param p_group The name, and names of resources or of earlier groups.
    //! @return Nothing, or why not: a member that does not exist, no member, or
    //!   a name that a resource or another group has.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> addGroup(ResourceGroup const& p_group);

    // -------------------------------------------------------------------------
    //! @return False when resource @p_id failed or is unknown, or when a
    //!   resource that overlaps it failed (@ref overlap): a skill that needs it
    //!   cannot start.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isAvailable(ResourceId p_id) const;

    // -------------------------------------------------------------------------
    //! @return True when resource @p_id itself failed: its device goes to its
    //!   safe state. The devices that overlap it do not: a broken head does not
    //!   release the arms.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasFailed(ResourceId p_id) const
    {
        return p_id < m_failed.size() && m_failed[p_id] != 0U;
    }

    // -------------------------------------------------------------------------
    //! @return False when resource @p_name failed or is unknown.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isAvailable(std::string_view p_name) const
    {
        return isAvailable(find(p_name));
    }

    // -------------------------------------------------------------------------
    //! @return True when resource @p_id has a fault of @p_cause.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasFault(ResourceId p_id, FaultCause p_cause) const
    {
        return p_id < m_failed.size() &&
               (m_failed[p_id] & static_cast<std::uint8_t>(p_cause)) != 0U;
    }

    // -------------------------------------------------------------------------
    //! @return The skill that holds @p_id alone, or @ref NO_OWNER.
    // -------------------------------------------------------------------------
    [[nodiscard]] OwnerId owner(ResourceId p_id) const
    {
        return m_owners[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The resources that share a part with @p_id (@ref overlap),
    //!   without itself.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<ResourceId const> overlaps(ResourceId p_id) const
    {
        return m_overlaps[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return How many skills share @p_id now.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint16_t countUsers(ResourceId p_id) const
    {
        return m_users[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The reservation that sends the commands now, or @ref NO_OWNER
    //!   outside every @ref WriterScope.
    // -------------------------------------------------------------------------
    [[nodiscard]] OwnerId writer() const
    {
        return m_writer;
    }

    // -------------------------------------------------------------------------
    //! @return The name of resource @p_id, for messages.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& name(ResourceId p_id) const
    {
        return m_names[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The number of resources: the ids go from 0 to this number
    //!   minus one.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t countResources() const
    {
        return m_names.size();
    }

private:

    // -------------------------------------------------------------------------
    //! Release the resources of @p_lease. The reservation object calls this
    //! method.
    // -------------------------------------------------------------------------
    void release(ResourceLease& p_lease);

    // -------------------------------------------------------------------------
    //! @return The message of @ref checkWrite: who holds what, and who wrote.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string describeRefusal(std::span<ResourceId const> p_ids,
                                              std::string_view p_what) const;

    // -------------------------------------------------------------------------
    //! @return Who holds resource @p_id itself against @p_access, or an empty
    //!   conflict.
    // -------------------------------------------------------------------------
    [[nodiscard]] Conflict findHolder(ResourceId p_id, Access p_access) const;

    // -------------------------------------------------------------------------
    //! @return The message of @ref require for an unknown name, with the
    //!   full names that end with it.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string describeUnknown(std::string_view p_name) const;

    // -------------------------------------------------------------------------
    //! Declares a resource (see @ref add).
    //! @return Its id, the existing id for a known name, or
    //!   @ref NO_RESOURCE when the manager is full.
    // -------------------------------------------------------------------------
    ResourceId insert(std::string p_name);

private:

    //! A group, its members found.
    struct Members
    {
        std::string name;            //!< Name of the group.
        std::vector<ResourceId> ids; //!< Its resources.
    };

    //! Resource names.
    std::vector<std::string> m_names;
    //! Names for several resources.
    std::vector<Members> m_groups;
    //! The causes of the faults of each resource (@ref FaultCause bits);
    //! 0 when it works.
    std::vector<std::uint8_t> m_failed;
    //! Exclusive holder of each resource.
    std::vector<OwnerId> m_owners;
    //! The other resources that share a part with each one.
    std::vector<std::vector<ResourceId>> m_overlaps;
    //! Number of shared holders of each resource.
    std::vector<std::uint16_t> m_users;
    //! Who sends the commands now (see @ref WriterScope).
    OwnerId m_writer = NO_OWNER;
    //! The number of the last reservation.
    OwnerId m_last_owner = NO_OWNER;
    //! The writer of the safe states (@ref SafetyScope): above every number
    //! that a reservation can have.
    static constexpr OwnerId SAFETY = ~OwnerId{ 0U };
};

// ****************************************************************************
//! Says who sends the commands during a scope, then restores the previous
//! writer.
//!
//! The rights come from one place, the reservation: a scope is made from a
//! @ref ResourceLease, so nobody commands in the name of somebody else. The
//! scheduler opens one around each call of a skill, with the lease of its run:
//! the actuators then refuse a command to a resource that this lease does not
//! hold alone (@ref ResourceManager::checkWrite).
//!
//! Three writers, and no other:
//! - the holder of a lease: this class;
//! - the robot itself, for a safe state: @ref SafetyScope, private to
//!   @ref RobotRuntime;
//! - everything else (a teach pendant, the logic of a mission, a test): no
//!   scope is open, and only what nobody holds may move. Such code reserves an
//!   arm to keep it for itself, then opens a scope with its lease as below.
//!
//! @code
//! auto const lease = resources.acquire({ resources.require("arm") });
//! {
//!     robotik::WriterScope const scope(lease);
//!     arm.command(targets); // checked against this lease
//! }
//! @endcode
// ****************************************************************************
class WriterScope: private compages::NotCopiable
{
public:

    // -------------------------------------------------------------------------
    //! @param p_lease What the writer holds. It must be valid and outlive the
    //!   scope; it may hold no resource (a skill that commands none).
    //! @throws std::logic_error for a lease that was refused or released.
    // -------------------------------------------------------------------------
    explicit WriterScope(ResourceLease const& p_lease)
        : WriterScope(managerOf(p_lease), p_lease.owner())
    {
    }

    // -------------------------------------------------------------------------
    //! Restores the previous writer.
    // -------------------------------------------------------------------------
    ~WriterScope()
    {
        m_resources.m_writer = m_previous;
    }

private:

    // A safe state has no lease: it is written whoever holds the actuator.
    friend class SafetyScope;

    //! Opens the scope of a writer.
    WriterScope(ResourceManager& p_resources, OwnerId p_writer)
        : m_resources(p_resources), m_previous(p_resources.m_writer)
    {
        p_resources.m_writer = p_writer;
    }

    //! The manager of a valid lease.
    [[nodiscard]] static ResourceManager&
    managerOf(ResourceLease const& p_lease)
    {
        if (!p_lease)
        {
            raise<std::logic_error>("WriterScope: the lease holds nothing, so "
                                    "it gives no right to command");
        }
        return *p_lease.m_manager;
    }

    //! Manager whose writer is set.
    ResourceManager& m_resources;
    //! Writer before the scope.
    OwnerId m_previous;
};

// ****************************************************************************
//! The right to put any actuator in its safe state, whoever holds it. Only the
//! robot opens one (a failed device, a stop of the drives).
// ****************************************************************************
class SafetyScope: private compages::NotCopiable
{
    // The robot alone makes itself safe: a skill or a program asks for it with
    // RobotRuntime::deactivate, or with a fault.
    friend class RobotRuntime;

    explicit SafetyScope(ResourceManager& p_resources)
        : m_scope(p_resources, ResourceManager::SAFETY)
    {
    }

    //! The scope that may command everything.
    WriterScope m_scope;
};

} // namespace robotik
