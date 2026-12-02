// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Resources.hpp"

#include <algorithm>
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
                         ResourceRequirement const& p_b)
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
ResourceId ResourceManager::add(std::string p_name)
{
    if (ResourceId const existing = find(p_name); existing != NO_RESOURCE)
    {
        return existing;
    }
    if (m_names.size() >= NO_RESOURCE)
    {
        throw std::length_error("Too many resources");
    }
    m_names.push_back(std::move(p_name));
    m_failed.push_back(0U);
    m_owners.push_back(NO_OWNER);
    m_users.push_back(0U);
    return static_cast<ResourceId>(m_names.size() - 1U);
}

// -----------------------------------------------------------------------------
ResourceId ResourceManager::find(std::string_view p_name) const
{
    for (std::size_t i = 0; i < m_names.size(); ++i)
    {
        if (m_names[i] == p_name)
        {
            return static_cast<ResourceId>(i);
        }
    }
    return NO_RESOURCE;
}

// -----------------------------------------------------------------------------
ResourceRequirement ResourceManager::require(std::string_view p_name,
                                             Access p_access) const
{
    ResourceId const id = find(p_name);
    if (id == NO_RESOURCE)
    {
        throw std::invalid_argument("Unknown resource '" + std::string(p_name) +
                                    "'");
    }
    return { id, p_access };
}

// -----------------------------------------------------------------------------
void ResourceManager::fail(ResourceId p_id)
{
    if (p_id < m_failed.size())
    {
        m_failed[p_id] = 1U;
    }
}

// -----------------------------------------------------------------------------
void ResourceManager::restore(ResourceId p_id)
{
    if (p_id < m_failed.size())
    {
        m_failed[p_id] = 0U;
    }
}

// -----------------------------------------------------------------------------
void ResourceManager::fail(std::string_view p_name)
{
    fail(find(p_name));
}

// -----------------------------------------------------------------------------
void ResourceManager::restore(std::string_view p_name)
{
    restore(find(p_name));
}

// -----------------------------------------------------------------------------
void ResourceManager::restoreAll()
{
    std::ranges::fill(m_failed, std::uint8_t(0U));
}

// -----------------------------------------------------------------------------
Conflict ResourceManager::findConflict(
    std::span<ResourceRequirement const> p_requirements) const
{
    for (ResourceRequirement const& requirement : p_requirements)
    {
        ResourceId const id = requirement.id;
        if (id >= m_names.size())
        {
            return { id, NO_OWNER, true, true };
        }
        if (!isAvailable(id))
        {
            return { id, NO_OWNER, true };
        }
        if (m_owners[id] != NO_OWNER)
        {
            return { id, m_owners[id], false };
        }
        if (requirement.access == Access::Exclusive && m_users[id] > 0U)
        {
            return { id, NO_OWNER, false };
        }
    }
    return {};
}

// -----------------------------------------------------------------------------
ResourceLease
ResourceManager::acquire(std::span<ResourceRequirement const> p_requirements,
                         OwnerId p_owner)
{
    ResourceLease lease;
    std::vector<ResourceRequirement> const requirements =
        normalize(p_requirements);
    if (requirements.size() > ResourceLease::CAPACITY ||
        findConflict(requirements))
    {
        return lease;
    }
    for (ResourceRequirement const& requirement : requirements)
    {
        if (requirement.access == Access::Exclusive)
        {
            m_owners[requirement.id] = p_owner;
        }
        else
        {
            ++m_users[requirement.id];
        }
        lease.m_items[lease.m_count++] = requirement;
    }
    lease.m_manager = this;
    lease.m_owner = p_owner;
    return lease;
}

// -----------------------------------------------------------------------------
void ResourceManager::refuseWrite(ResourceId p_id, std::string_view p_what) const
{
    OwnerId const owner = m_owners[p_id];
    std::string const holder = owner == ANONYMOUS
                                   ? std::string("a lease outside the scheduler")
                                   : "skill #" + std::to_string(owner);
    std::string const writer = m_writer == ANONYMOUS
                                   ? std::string("a command outside the skills")
                                   : "skill #" + std::to_string(m_writer);
    throw std::logic_error(std::string(p_what) + ": resource '" +
                           m_names[p_id] + "' is held by " + holder + ", so " +
                           writer + " may not command it");
}

// -----------------------------------------------------------------------------
void ResourceManager::release(ResourceLease& p_lease)
{
    for (ResourceRequirement const& requirement : p_lease.getResources())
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
