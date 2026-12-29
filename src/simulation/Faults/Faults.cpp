// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Faults/Faults.hpp"

#include "runtime/Common/Text.hpp"

#include <algorithm>
#include <cmath>
#include <string_view>

namespace robotik
{

// -----------------------------------------------------------------------------
FaultInjector::FaultInjector(std::vector<Fault> p_scheduled,
                             std::vector<RandomFault> p_random)
    : m_scheduled(std::move(p_scheduled)), m_random_faults(std::move(p_random))
{
    std::ranges::stable_sort(m_scheduled,
                             [](Fault const& p_a, Fault const& p_b) noexcept
                             { return p_a.at < p_b.at; });
}

// -----------------------------------------------------------------------------
Result<void> FaultInjector::check(ResourceManager const& p_resources) const
{
    std::vector<std::string_view> names;
    for (Fault const& fault : m_scheduled)
    {
        names.push_back(fault.resource);
    }
    for (RandomFault const& fault : m_random_faults)
    {
        names.push_back(fault.resource);
    }
    std::vector<std::string_view> known;
    for (std::size_t i = 0; i < p_resources.countResources(); ++i)
    {
        std::string_view const full =
            p_resources.getName(static_cast<ResourceId>(i));
        known.push_back(full);
        known.push_back(full.substr(full.find('.') + 1U));
    }
    for (std::string_view const name : names)
    {
        if (p_resources.find(name) != NO_RESOURCE)
        {
            continue;
        }
        std::string const close = closestWord(name, known);
        return failure("faults: no resource '" + std::string(name) + "'" +
                       (close.empty()   ? std::string()
                        : close == name ? " alone: several robots have one, "
                                          "write <robot>." +
                                              close
                                        : " (did you mean '" + close + "'?)"));
    }
    return {};
}

// -----------------------------------------------------------------------------
void FaultInjector::reset(Seed p_seed)
{
    m_next = 0;
    m_random = Random(p_seed);
}

// -----------------------------------------------------------------------------
void FaultInjector::update(ResourceManager& p_resources,
                           Seconds p_now,
                           Seconds p_dt)
{
    for (; m_next < m_scheduled.size() && m_scheduled[m_next].at <= p_now;
         ++m_next)
    {
        Fault const& fault = m_scheduled[m_next];
        if (fault.disable)
        {
            p_resources.fail(fault.resource);
        }
        else
        {
            p_resources.restore(fault.resource);
        }
    }

    for (RandomFault const& fault : m_random_faults)
    {
        // Poisson process: probability of at least one event during dt.
        double const probability = 1.0 - std::exp(-(fault.rate * p_dt).value());
        if (m_random.chance(probability))
        {
            p_resources.fail(fault.resource);
        }
    }
}

} // namespace robotik
