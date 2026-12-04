// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Beliefs.hpp"

#include <algorithm>
#include <cmath>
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
                  [p_name](WorldPerson const& p_person)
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
        }
        (void)observe(
            detection.label, point, detection.confidence, p_detections.stamp);
    }
}

} // namespace robotik
