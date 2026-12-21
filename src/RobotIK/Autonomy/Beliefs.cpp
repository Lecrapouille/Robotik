// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Beliefs.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace robotik
{

// -----------------------------------------------------------------------------
LinearVelocity approachSpeed(WorldPerson const& p_person,
                             Vector3 const& p_point)
{
    double const dx = p_point.x - p_person.position.x;
    double const dy = p_point.y - p_person.position.y;
    double const distance = std::hypot(dx, dy);
    if (distance < 1e-9)
    {
        return LinearVelocity(0.0);
    }
    return LinearVelocity(
        (p_person.velocity.x * dx + p_person.velocity.y * dy) / distance);
}

// -----------------------------------------------------------------------------
Length floorDistance(WorldPerson const& p_person, Vector3 const& p_point)
{
    return Length(std::hypot(p_point.x - p_person.position.x,
                             p_point.y - p_person.position.y));
}

// -----------------------------------------------------------------------------
WorldPerson& Beliefs::observePerson(std::string_view p_name,
                                       Vector3 const& p_point,
                                       float p_confidence,
                                       Seconds p_stamp,
                                       BeliefSource p_source)
{
    auto found = std::ranges::find(m_persons, p_name, &WorldPerson::name);
    WorldPerson* person = nullptr;
    if (found == m_persons.end())
    {
        person = &m_persons.emplace_back();
        person->name = std::string(p_name);
    }
    else
    {
        person = &*found;
        double const dt = (p_stamp - person->seen).value();
        if (person->observations > 0U && dt > 1e-9)
        {
            Vector3 const step = (p_point - person->position) * (1.0 / dt);
            Vector3 const smoothed = person->observations == 1U
                                         ? step
                                         : (plain(person->velocity) + step) * 0.5;
            person->velocity = withUnit<LinearVelocity>(smoothed);
        }
    }
    person->position = p_point;
    person->confidence = p_confidence;
    person->seen = p_stamp;
    person->source = p_source;
    ++person->observations;
    return *person;
}

// -----------------------------------------------------------------------------
WorldPerson const* Beliefs::findPerson(std::string_view p_name) const
{
    auto found = std::ranges::find(m_persons, p_name, &WorldPerson::name);
    return found == m_persons.end() ? nullptr : &*found;
}

// -----------------------------------------------------------------------------
void Beliefs::forgetPerson(std::string_view p_name)
{
    std::erase_if(m_persons,
                  [p_name](WorldPerson const& p_person) noexcept
                  { return p_person.name == p_name; });
}

// -----------------------------------------------------------------------------
WorldObject&
Beliefs::add(std::string p_name, Vector3 p_position, Vector3 p_size)
{
    WorldObject* object = find(p_name);
    if (object == nullptr)
    {
        object = &m_objects.emplace_back();
        object->name = std::move(p_name);
    }
    object->position = p_position;
    object->size = p_size;
    object->confidence = 0.0F;
    object->seen = Seconds(-1.0);
    object->observations = 0;
    object->source = BeliefSource::Prior;
    return *object;
}

// -----------------------------------------------------------------------------
WorldObject* Beliefs::find(std::string_view p_name)
{
    for (WorldObject& object : m_objects)
    {
        if (object.name == p_name)
        {
            return &object;
        }
    }
    return nullptr;
}

// -----------------------------------------------------------------------------
WorldObject const* Beliefs::find(std::string_view p_name) const
{
    return const_cast<Beliefs*>(this)->find(p_name);
}

// -----------------------------------------------------------------------------
bool Beliefs::observe(std::string_view p_name,
                         Vector3 const& p_point,
                         float p_confidence,
                         Seconds p_stamp)
{
    WorldObject* object = find(p_name);
    if (object == nullptr)
    {
        return false;
    }
    Vector3 next = p_point;
    if (object->size.z > 0.0)
    {
        next.z = object->position.z;
    }
    if ((next - object->position).norm() > m_gate.value())
    {
        return false;
    }
    object->position = next;
    object->confidence = p_confidence;
    object->seen = p_stamp;
    object->source = BeliefSource::Sensed;
    ++object->observations;
    return true;
}

// -----------------------------------------------------------------------------
void Beliefs::place(std::string_view p_name,
                       Vector3 const& p_position,
                       Seconds p_stamp,
                       BeliefSource p_source)
{
    if (WorldObject* object = find(p_name))
    {
        object->position = p_position;
        object->confidence = 1.0F;
        object->seen = p_stamp;
        object->source = p_source;
        ++object->observations;
    }
}

// -----------------------------------------------------------------------------
//! True when @p p_detection shows all the top face of @p p_object at
//! @p p_point: the face projects inside the picture, and the detection box
//! is about as large as the face would look (Beliefs::WHOLE_VIEW).
// -----------------------------------------------------------------------------
static bool seenWhole(Detections const& p_detections,
                      Detection const& p_detection,
                      WorldObject const& p_object,
                      Vector3 const& p_point)
{
    if (p_object.size.x <= 0.0 || p_object.size.y <= 0.0)
    {
        return true;
    }
    CameraIntrinsics const& lens = p_detections.intrinsics;
    Pose const to_camera = p_detections.camera.inverse();
    double lo_u = std::numeric_limits<double>::max();
    double lo_v = lo_u;
    double hi_u = -lo_u;
    double hi_v = -lo_u;
    for (double const dx : { -0.5, 0.5 })
    {
        for (double const dy : { -0.5, 0.5 })
        {
            Vector3 const corner{ p_point.x + dx * p_object.size.x,
                                  p_point.y + dy * p_object.size.y,
                                  p_point.z };
            auto const pixel = lens.project(to_camera * corner);
            if (!pixel)
            {
                return false;
            }
            lo_u = std::min(lo_u, (*pixel)[0]);
            hi_u = std::max(hi_u, (*pixel)[0]);
            lo_v = std::min(lo_v, (*pixel)[1]);
            hi_v = std::max(hi_v, (*pixel)[1]);
        }
    }
    if (lo_u < 0.0 || lo_v < 0.0 || hi_u > double(lens.width) - 1.0 ||
        hi_v > double(lens.height) - 1.0)
    {
        return false;
    }
    std::array<int, 4> const& box = p_detection.box;
    double const across = double(box[2] - box[0] + 1) / std::max(1.0, hi_u - lo_u);
    double const down = double(box[3] - box[1] + 1) / std::max(1.0, hi_v - lo_v);
    return across >= Beliefs::WHOLE_VIEW && down >= Beliefs::WHOLE_VIEW;
}

// -----------------------------------------------------------------------------
void Beliefs::update(Detections const& p_detections)
{
    Pose const& camera = p_detections.camera;
    for (Detection const& detection : p_detections.items)
    {
        // A person with a track id: a belief of its own, by track.
        if (detection.label == PERSON_LABEL)
        {
            if (detection.id >= 0 && detection.position)
            {
                (void)observePerson("person_" + std::to_string(detection.id),
                                    camera * *detection.position,
                                    detection.confidence,
                                    p_detections.stamp);
            }
            continue;
        }
        WorldObject const* object = find(detection.label);
        if (object == nullptr)
        {
            continue;
        }

        Vector3 point = Vector3::ZERO;
        if (detection.pose)
        {
            point = camera * detection.pose->position;
        }
        else if (detection.position)
        {
            point = camera * *detection.position;
        }
        else
        {
            // Monocular: the center lies on the top plane of the object.
            Vector3 const ray =
                camera.rotation * p_detections.intrinsics.getRay(
                                      detection.center[0], detection.center[1]);
            double const height = top(*object).value() - camera.position.z;
            if (std::abs(ray.z) < 1e-9 || height / ray.z <= 0.0)
            {
                continue;
            }
            point = camera.position + ray * (height / ray.z);
            if (!seenWhole(p_detections, detection, *object, point))
            {
                continue;
            }
        }
        (void)observe(
            detection.label, point, detection.confidence, p_detections.stamp);
    }
}

} // namespace robotik
