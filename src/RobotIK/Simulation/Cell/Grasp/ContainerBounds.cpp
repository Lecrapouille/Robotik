// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Cell/Grasp/ContainerBounds.hpp"

#include <algorithm>
#include <cmath>

namespace robotik::scene
{

static constexpr double FLOOR_CONTACT_EPSILON_M = 1e-3;

// -----------------------------------------------------------------------------
std::optional<ContainerInner> innerBounds(ecs::Shape const& p_object,
                                          Vector3 const& p_center)
{
    if (p_object.type != ecs::Shape::Type::CONTAINER)
    {
        return std::nullopt;
    }
    double const half_z = 0.5 * p_object.size[2].value();
    ContainerInner inner;
    inner.center = p_center;
    inner.half_x = Length(std::max(
        0.0, 0.5 * p_object.size[0].value() - ecs::CONTAINER_WALL.value()));
    inner.half_y = Length(std::max(
        0.0, 0.5 * p_object.size[1].value() - ecs::CONTAINER_WALL.value()));
    inner.floor_z = Length(p_center.z - half_z + ecs::CONTAINER_WALL.value());
    inner.rim_z = Length(p_center.z + half_z);
    return inner;
}

// -----------------------------------------------------------------------------
bool insideInner(ContainerInner const& p_inner,
                 Vector3 const& p_point,
                 Length p_margin)
{
    return std::abs(p_point.x - p_inner.center.x) <=
               p_inner.half_x.value() - p_margin.value() &&
           std::abs(p_point.y - p_inner.center.y) <=
               p_inner.half_y.value() - p_margin.value();
}

// -----------------------------------------------------------------------------
bool overOuterFootprint(ecs::Shape const& p_object,
                        Vector3 const& p_center,
                        Vector3 const& p_point,
                        Length p_slack)
{
    double const hx = 0.5 * p_object.size[0].value() + p_slack.value();
    double const hy = 0.5 * p_object.size[1].value() + p_slack.value();
    return std::abs(p_point.x - p_center.x) <= hx &&
           std::abs(p_point.y - p_center.y) <= hy;
}

// -----------------------------------------------------------------------------
bool fitsInside(ContainerInner const& p_inner,
                Vector3 const& p_point,
                Vector3 const& p_half)
{
    return p_point.x - p_half.x >= p_inner.center.x - p_inner.half_x.value() &&
           p_point.x + p_half.x <= p_inner.center.x + p_inner.half_x.value() &&
           p_point.y - p_half.y >= p_inner.center.y - p_inner.half_y.value() &&
           p_point.y + p_half.y <= p_inner.center.y + p_inner.half_y.value() &&
           p_point.z - p_half.z >=
               p_inner.floor_z.value() - FLOOR_CONTACT_EPSILON_M;
}

// -----------------------------------------------------------------------------
bool restsInside(ecs::Shape const& p_container,
                 Vector3 const& p_container_center,
                 Vector3 const& p_object_center,
                 Vector3 const& p_object_half)
{
    std::optional<ContainerInner> const inner =
        innerBounds(p_container, p_container_center);
    if (!inner)
    {
        return false;
    }
    double const bottom = p_object_center.z - p_object_half.z;
    double const top = p_object_center.z + p_object_half.z;
    return fitsInside(*inner, p_object_center, p_object_half) &&
           top <= inner->rim_z.value() + FLOOR_CONTACT_EPSILON_M &&
           bottom <= inner->floor_z.value() + FLOOR_CONTACT_EPSILON_M;
}

// -----------------------------------------------------------------------------
bool penetratesContainer(ecs::Shape const& p_container,
                         Vector3 const& p_container_center,
                         Vector3 const& p_cube_center,
                         Vector3 const& p_cube_half)
{
    if (p_container.type != ecs::Shape::Type::CONTAINER)
    {
        return false;
    }
    std::optional<ContainerInner> const inner =
        innerBounds(p_container, p_container_center);
    if (!inner)
    {
        return false;
    }
    if (!overOuterFootprint(
            p_container, p_container_center, p_cube_center, Length(0.0)))
    {
        return false;
    }
    if (p_cube_center.z - p_cube_half.z >
        inner->rim_z.value() + FLOOR_CONTACT_EPSILON_M)
    {
        return false;
    }
    return !fitsInside(*inner, p_cube_center, p_cube_half);
}

// -----------------------------------------------------------------------------
std::optional<Vector3> dropInto(ecs::Shape const& p_container,
                                Vector3 const& p_container_center,
                                Vector3 const& p_point,
                                Length p_half_z,
                                Length p_lift,
                                Length p_slack)
{
    std::optional<ContainerInner> const inner =
        innerBounds(p_container, p_container_center);
    if (!inner ||
        !overOuterFootprint(p_container, p_container_center, p_point, p_slack))
    {
        return std::nullopt;
    }
    return Vector3{ inner->center.x,
                    inner->center.y,
                    inner->floor_z.value() + p_half_z.value() +
                        p_lift.value() };
}

} // namespace robotik::scene
