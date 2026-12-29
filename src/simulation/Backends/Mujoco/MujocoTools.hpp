// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MujocoTools.hpp
//! Small bridges between the arrays of MuJoCo and the vectors and poses of
//! RobotIK, shared by the files of the backend.
//!
//! @par Contract
//! No allocation, except @c forEachGeom that calls what it is given. MuJoCo
//! writes a rotation w, x, y, z, as our quaternion.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"

#include <mujoco/mujoco.h>

namespace robotik
{

// ----------------------------------------------------------------------------
//! @return Vector number @p p_index of an array of vectors.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Vector3 vectorAt(mjtNum const* p_array,
                                      int p_index = 0) noexcept
{
    mjtNum const* const v = p_array + 3 * p_index;
    return Vector3(v[0], v[1], v[2]);
}

// ----------------------------------------------------------------------------
//! @return Rotation number @p p_index of an array of rotations.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Quaternion rotationAt(mjtNum const* p_array,
                                           int p_index = 0) noexcept
{
    mjtNum const* const q = p_array + 4 * p_index;
    return Quaternion(q[0], q[1], q[2], q[3]);
}

// ----------------------------------------------------------------------------
//! @return Pose of a body in the world, after the last step.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Pose poseOf(mjData const& p_data, int p_body) noexcept
{
    return { vectorAt(p_data.xpos, p_body), rotationAt(p_data.xquat, p_body) };
}

// ----------------------------------------------------------------------------
//! Writes a vector in three numbers of MuJoCo.
// ----------------------------------------------------------------------------
inline void put(Vector3 const& p_vector, mjtNum* p_out) noexcept
{
    p_out[0] = p_vector.x;
    p_out[1] = p_vector.y;
    p_out[2] = p_vector.z;
}

// ----------------------------------------------------------------------------
//! Writes a rotation in four numbers of MuJoCo.
// ----------------------------------------------------------------------------
inline void put(Quaternion const& p_rotation, mjtNum* p_out) noexcept
{
    p_out[0] = p_rotation.w;
    p_out[1] = p_rotation.x;
    p_out[2] = p_rotation.y;
    p_out[3] = p_rotation.z;
}

// ----------------------------------------------------------------------------
//! Writes a pose where MuJoCo keeps its position and its rotation.
// ----------------------------------------------------------------------------
inline void
put(Pose const& p_pose, mjtNum* p_position, mjtNum* p_rotation) noexcept
{
    put(p_pose.position, p_position);
    put(p_pose.rotation, p_rotation);
}

// ----------------------------------------------------------------------------
//! Calls @p p_visit with each shape of a body, not those of its children.
// ----------------------------------------------------------------------------
template <typename Visit>
void forEachGeom(mjsBody* p_body, Visit p_visit)
{
    for (mjsElement* geom = mjs_firstChild(p_body, mjOBJ_GEOM, 0);
         geom != nullptr;
         geom = mjs_nextChild(p_body, geom, 0))
    {
        p_visit(*mjs_asGeom(geom));
    }
}

} // namespace robotik
