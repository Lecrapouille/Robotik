// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Resources.hpp"

#include <algorithm>
#include <cstddef>
#include <functional>
#include <stdexcept>
#include <string>

namespace robotik
{

// -----------------------------------------------------------------------------
ResourceLease::ResourceLease(ResourceLease&& p_other) noexcept
    : m_manager(p_other.m_manager),
      m_owner(p_other.m_owner),
      m_items(p_other.m_items),
      m_count(p_other.m_count)
{
    p_other.m_manager = nullptr;
    p_other.m_count = 0;
}

// -----------------------------------------------------------------------------
ResourceLease& ResourceLease::operator=(ResourceLease&& p_other) noexcept
{
    if (this != &p_other)
    {
        release();
        m_manager = p_other.m_manager;
        m_owner = p_other.m_owner;
        m_items = p_other.m_items;
        m_count = p_other.m_count;
        p_other.m_manager = nullptr;
        p_other.m_count = 0;
    }
    return *this;
}

// -----------------------------------------------------------------------------
ResourceLease::~ResourceLease()
{
    release();
}

// -----------------------------------------------------------------------------
void ResourceLease::release()
{
    if (m_manager != nullptr)
    {
        m_manager->release(*this);
        m_manager = nullptr;
        m_count = 0;
    }
}

// -----------------------------------------------------------------------------
std::vector<ResourceRequirement>
normalize(std::span<ResourceRequirement const> p_requirements)
{
    std::vector<ResourceRequirement> merged(p_requirements.begin(),
                                            p_requirements.end());
    std::ranges::sort(merged,
                      [](ResourceRequirement const& p_a,
                         ResourceRequirement const& p_b) noexcept
                      { return p_a.id < p_b.id; });
    std::size_t kept = 0U;
    for (std::size_t i = 0U; i < merged.size(); ++i)
    {
        if (kept > 0U && merged[kept - 1U].id == merged[i].id)
        {
            if (merged[i].access == Access::Exclusive)
            {
                merged[kept - 1U].access = Access::Exclusive;
            }
            continue;
        }
        merged[kept++] = merged[i];
    }
    merged.resize(kept);
    return merged;
}

// -----------------------------------------------------------------------------
ResourceId ResourceManager::insert(std::string p_name)
{
    // The full name only: a short name would find the device of another
    // robot.
    auto const known = std::ranges::find(m_names, p_name);
    if (known != m_names.end())
    {
        return static_cast<ResourceId>(known - m_names.begin());
    }
    if (m_names.size() >= NO_RESOURCE)
    {
        return NO_RESOURCE;
    }
    m_names.push_back(std::move(p_name));
    m_failed.push_back(0U);
    m_owners.push_back(NO_OWNER);
    m_overlaps.emplace_back();
    m_users.push_back(0U);
    return static_cast<ResourceId>(m_names.size() - 1U);
}

// -----------------------------------------------------------------------------
//! The place of a full name, else of the only name that ends with a short one.
//! @param p_name_of Gives the name of an item.
//! @return The number of items when no name matches, or when several do.
template <class Items, class NameOf>
static std::size_t
placeOf(Items const& p_items, std::string_view p_name, NameOf p_name_of)
{
    std::size_t const none = p_items.size();
    std::size_t found = none;
    for (std::size_t i = 0; i < none; ++i)
    {
        std::string_view const name = std::invoke(p_name_of, p_items[i]);
        if (name == p_name)
        {
            return i;
        }
    }
    if (p_name.empty() || p_name.find('.') != std::string_view::npos)
    {
        return none;
    }
    // A short name: the device of the only robot that has one.
    for (std::size_t i = 0; i < none; ++i)
    {
        std::string_view const name = std::invoke(p_name_of, p_items[i]);
        if (name.size() > p_name.size() && name.ends_with(p_name) &&
            name[name.size() - p_name.size() - 1U] == '.')
        {
            if (found != none)
            {
                return none;
            }
            found = i;
        }
    }
    return found;
}

// -----------------------------------------------------------------------------
ResourceId ResourceManager::find(std::string_view p_name) const
{
    std::size_t const place = placeOf(m_names, p_name, std::identity{});
    return place < m_names.size() ? static_cast<ResourceId>(place)
                                  : NO_RESOURCE;
}

// -----------------------------------------------------------------------------
std::vector<ResourceId> ResourceManager::findAll(std::string_view p_name) const
{
    ResourceId const id = find(p_name);
    std::size_t const group = placeOf(m_groups, p_name, &Members::name);
    if (group == m_groups.size())
    {
        return id == NO_RESOURCE ? std::vector<ResourceId>{}
                                 : std::vector{ id };
    }
    // The arm of a robot and the group of another one, with one short name.
    return id == NO_RESOURCE ? m_groups[group].ids : std::vector<ResourceId>{};
}

// -----------------------------------------------------------------------------
Result<void> ResourceManager::addGroup(ResourceGroup const& p_group)
{
    std::string const where = "group '" + p_group.name + "'";
    if (p_group.name.empty() || p_group.members.empty())
    {
        return failure(where + ": it needs a name and members");
    }
    if (std::ranges::find(m_names, p_group.name) != m_names.end() ||
        std::ranges::find(m_groups, p_group.name, &Members::name) !=
            m_groups.end())
    {
        return failure(where + ": the name is taken");
    }
    std::vector<ResourceId> ids;
    for (std::string const& member : p_group.members)
    {
        std::vector<ResourceId> const found = findAll(member);
        if (found.empty())
        {
            return failure(where + ": no resource '" + member + "'");
        }
        ids.insert(ids.end(), found.begin(), found.end());
    }
    m_groups.push_back({ p_group.name, std::move(ids) });
    return {};
}

// -----------------------------------------------------------------------------
std::string ResourceManager::describeUnknown(std::string_view p_name) const
{
    std::string message = "Unknown resource '" + std::string(p_name) + "'";
    if (std::vector<ResourceId> const members = findAll(p_name);
        !members.empty())
    {
        return "'" + std::string(p_name) + "' is a group of " +
               std::to_string(members.size()) + " resources: use requireAll";
    }
    std::string const suffix = "." + std::string(p_name);
    for (std::string const& name : m_names)
    {
        if (name.ends_with(suffix))
        {
            message += "; give the robot: " + name;
        }
    }
    return message;
}

// -----------------------------------------------------------------------------
void ResourceManager::fail(ResourceId p_id, FaultCause p_cause)
{
    if (p_id < m_failed.size())
    {
        m_failed[p_id] = static_cast<std::uint8_t>(
            m_failed[p_id] | static_cast<std::uint8_t>(p_cause));
    }
}

// -----------------------------------------------------------------------------
void ResourceManager::restore(ResourceId p_id, FaultCause p_cause)
{
    if (p_id < m_failed.size())
    {
        m_failed[p_id] = static_cast<std::uint8_t>(
            m_failed[p_id] & ~static_cast<std::uint8_t>(p_cause));
    }
}

// -----------------------------------------------------------------------------
void ResourceManager::overlap(ResourceId p_a, ResourceId p_b)
{
    if (p_a == p_b || p_a >= m_overlaps.size() || p_b >= m_overlaps.size() ||
        std::ranges::find(m_overlaps[p_a], p_b) != m_overlaps[p_a].end())
    {
        return;
    }
    m_overlaps[p_a].push_back(p_b);
    m_overlaps[p_b].push_back(p_a);
}

// -----------------------------------------------------------------------------
bool ResourceManager::isAvailable(ResourceId p_id) const
{
    return p_id < m_failed.size() && !hasFailed(p_id) &&
           std::ranges::none_of(
               m_overlaps[p_id],
               [this](ResourceId p_other) { return hasFailed(p_other); });
}

// -----------------------------------------------------------------------------
bool ResourceManager::mayWrite(std::span<ResourceId const> p_ids) const noexcept
{
    if (p_ids.empty() || m_writer == SAFETY)
    {
        return true;
    }
    bool held = false;
    for (ResourceId const id : p_ids)
    {
        if (m_owners[id] == NO_OWNER)
        {
            continue;
        }
        if (m_owners[id] == m_writer)
        {
            return true;
        }
        held = true;
    }
    return m_writer == NO_OWNER && !held;
}

// -----------------------------------------------------------------------------
void ResourceManager::restoreAll(FaultCause p_cause)
{
    for (ResourceId id = 0; id < m_failed.size(); ++id)
    {
        restore(id, p_cause);
    }
}

// -----------------------------------------------------------------------------
Conflict ResourceManager::findHolder(ResourceId p_id, Access p_access) const
{
    if (m_owners[p_id] != NO_OWNER ||
        (p_access == Access::Exclusive && m_users[p_id] > 0U))
    {
        return { p_id, m_owners[p_id], false };
    }
    return {};
}

// -----------------------------------------------------------------------------
Conflict ResourceManager::findConflict(
    std::span<ResourceRequirement const> p_requirements,
    Faults p_faults) const
{
    for (auto const& [id, access] : p_requirements)
    {
        if (id >= m_names.size())
        {
            return { id, NO_OWNER, true, true };
        }
        if (p_faults == Faults::Refuse && !isAvailable(id))
        {
            return { id, NO_OWNER, true };
        }
        if (Conflict const held = findHolder(id, access))
        {
            return held;
        }
        for (ResourceId const other : m_overlaps[id])
        {
            if (Conflict const held = findHolder(other, access))
            {
                return held;
            }
        }
    }
    return {};
}

// -----------------------------------------------------------------------------
ResourceLease
ResourceManager::acquire(std::span<ResourceRequirement const> p_requirements,
                         Faults p_faults)
{
    // As normalize does, but in the memory of the lease: a skill starts in the
    // control cycle, which allocates nothing.
    ResourceLease lease;
    for (ResourceRequirement const& wanted : p_requirements)
    {
        auto const end =
            lease.m_items.begin() + static_cast<std::ptrdiff_t>(lease.m_count);
        auto const place = std::ranges::lower_bound(lease.m_items.begin(),
                                                    end,
                                                    wanted.id,
                                                    {},
                                                    &ResourceRequirement::id);
        if (place != end && place->id == wanted.id)
        {
            if (wanted.access == Access::Exclusive)
            {
                place->access = Access::Exclusive;
            }
            continue;
        }
        if (lease.m_count == ResourceLease::CAPACITY)
        {
            return {};
        }
        std::move_backward(place, end, end + 1);
        *place = wanted;
        ++lease.m_count;
    }
    std::span<ResourceRequirement const> const requirements(
        lease.m_items.data(), lease.m_count);
    if (findConflict(requirements, p_faults))
    {
        return {};
    }
    lease.m_manager = this;
    lease.m_owner = ++m_last_owner;
    for (ResourceRequirement const& requirement : requirements)
    {
        if (requirement.access == Access::Exclusive)
        {
            m_owners[requirement.id] = lease.m_owner;
        }
        else
        {
            ++m_users[requirement.id];
        }
    }
    return lease;
}

// -----------------------------------------------------------------------------
std::string ResourceManager::describeRefusal(std::span<ResourceId const> p_ids,
                                             std::string_view p_what) const
{
    std::string const writer = m_writer == NO_OWNER
                                   ? "a command without a lease"
                                   : "the running skill";
    auto const held = std::ranges::find_if(
        p_ids, [this](ResourceId p_id) { return m_owners[p_id] != NO_OWNER; });
    if (held != p_ids.end())
    {
        return std::string(p_what) + ": resource '" + m_names[*held] +
               "' is held by another lease, so " + writer +
               " may not command it";
    }
    std::string names;
    for (ResourceId const id : p_ids)
    {
        names += (names.empty() ? "'" : " or '") + m_names[id] + "'";
    }
    return std::string(p_what) + ": " + writer + " does not hold " + names +
           " alone, so it may not command it: declare it in "
           "SkillSpec::resources";
}

// -----------------------------------------------------------------------------
void ResourceManager::release(ResourceLease& p_lease)
{
    for (ResourceRequirement const& requirement : p_lease.resources())
    {
        if (requirement.access == Access::Exclusive)
        {
            m_owners[requirement.id] = NO_OWNER;
        }
        else if (m_users[requirement.id] > 0U)
        {
            --m_users[requirement.id];
        }
    }
}

} // namespace robotik
