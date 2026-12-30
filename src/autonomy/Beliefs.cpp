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

//! Part of the picture, on each side, where a miss gives no evidence: an
//! object at the edge may be cut and not detected.
static constexpr double VIEW_MARGIN = 0.1;

// -----------------------------------------------------------------------------
//! @return @p p_value squared.
// -----------------------------------------------------------------------------
static double square(double p_value)
{
    return p_value * p_value;
}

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
            Vector3 const smoothed =
                person->observations == 1U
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
WorldObject& Beliefs::add(std::string p_name,
                          Vector3 p_position,
                          Vector3 p_size,
                          std::string_view p_kind)
{
    WorldObject* object = find(p_name);
    if (object == nullptr)
    {
        object = &m_objects.emplace_back();
        object->name = std::move(p_name);
        m_filters.emplace_back();
    }
    if (!p_kind.empty())
    {
        object->kind = std::string(p_kind);
    }
    object->position = p_position;
    object->size = p_size;
    object->confidence = 0.0F;
    object->seen = Seconds(-1.0);
    object->observations = 0;
    object->source = BeliefSource::Prior;
    object->existence = {};
    object->position_variance = 0.0;
    object->state = TrackState::Tentative;
    if (m_tracking)
    {
        restart(std::size_t(object - m_objects.data()));
    }
    return *object;
}

// -----------------------------------------------------------------------------
void Beliefs::setTracking(Tracking const& p_tracking)
{
    m_tracking = p_tracking;
    for (std::size_t i = 0; i < m_objects.size(); ++i)
    {
        restart(i);
    }
}

// -----------------------------------------------------------------------------
void Beliefs::restart(std::size_t p_index)
{
    WorldObject& object = m_objects[p_index];
    Filter& filter = m_filters[p_index];
    double const variance = square(m_tracking->prior_noise.value());
    filter.x = makeConstantVelocityAxis(object.position.x, variance, 0.0);
    filter.y = makeConstantVelocityAxis(object.position.y, variance, 0.0);
    filter.z = makeConstantVelocityAxis(object.position.z, variance, 0.0);
    filter.stamp = Seconds(-1.0);
    filter.confirmed_once = false;
    object.existence = {};
    object.position_variance = variance;
    object.state = TrackState::Tentative;
}

// -----------------------------------------------------------------------------
void Beliefs::drift(std::size_t p_index, Seconds p_stamp)
{
    Filter& filter = m_filters[p_index];
    double const dt = (p_stamp - filter.stamp).value();
    if (filter.stamp.value() < 0.0 || !(dt > 0.0))
    {
        filter.stamp = std::max(filter.stamp, p_stamp);
        return;
    }
    double const growth = square(m_tracking->drift) * dt;
    double const most = square(m_tracking->prior_noise.value());
    for (ConstantVelocityAxis* axis : { &filter.x, &filter.y, &filter.z })
    {
        axis->position_variance =
            std::max(axis->position_variance,
                     std::min(axis->position_variance + growth, most));
    }
    filter.stamp = p_stamp;
}

// -----------------------------------------------------------------------------
double Beliefs::gated(std::size_t p_index,
                      Vector3 const& p_point,
                      double p_variance,
                      Seconds p_stamp)
{
    WorldObject const& object = m_objects[p_index];
    Filter const& filter = m_filters[p_index];
    drift(p_index, p_stamp);
    // An object of known size rests on a support: its height is kept.
    bool const rests = object.size.z > 0.0;
    double distance = mahalanobis(filter.x, p_point.x, p_variance) +
                      mahalanobis(filter.y, p_point.y, p_variance);
    if (!rests)
    {
        distance += mahalanobis(filter.z, p_point.z, p_variance);
    }
    return distance / (rests ? CHI2_95_2D : CHI2_95_3D);
}

// -----------------------------------------------------------------------------
//! True for a sighting that is older than what is known. Two cameras do not
//! deliver at the same pace: the late one must not bring back the past.
static bool isOlder(WorldObject const& p_object, Seconds p_stamp)
{
    return p_object.observations > 0U && p_stamp < p_object.seen;
}

// -----------------------------------------------------------------------------
bool Beliefs::observeTracked(std::size_t p_index,
                             Vector3 const& p_point,
                             double p_variance,
                             float p_confidence,
                             Seconds p_stamp,
                             bool p_height)
{
    WorldObject& object = m_objects[p_index];
    if (isOlder(object, p_stamp))
    {
        return false;
    }
    Filter& filter = m_filters[p_index];
    bool const rests = object.size.z > 0.0;
    if (gated(p_index, p_point, p_variance, p_stamp) <= 1.0)
    {
        (void)correct(filter.x, p_point.x, p_variance);
        (void)correct(filter.y, p_point.y, p_variance);
        if (!rests)
        {
            (void)correct(filter.z, p_point.z, p_variance);
        }
    }
    else if ((object.state == TrackState::Lost || object.observations == 0U) &&
             std::isfinite(p_point.x) && std::isfinite(p_point.y) &&
             std::isfinite(p_point.z))
    {
        // Reacquisition: a lost object is where it is seen again, at the
        // measured height when the point measures it (another table). A
        // prior never seen is a hint, not a sighting: the first detection
        // of its name wins.
        if (rests && p_height)
        {
            object.position.z = p_point.z;
        }
        filter.x = makeConstantVelocityAxis(p_point.x, p_variance, 0.0);
        filter.y = makeConstantVelocityAxis(p_point.y, p_variance, 0.0);
        filter.z = makeConstantVelocityAxis(
            rests ? object.position.z : p_point.z, p_variance, 0.0);
        if (object.observations > 0U)
        {
            ++m_counts.reacquisitions;
        }
    }
    else
    {
        ++m_counts.refused;
        return false;
    }
    object.position = { filter.x.position,
                        filter.y.position,
                        rests ? object.position.z : filter.z.position };
    object.confidence = p_confidence;
    object.seen = p_stamp;
    object.source = BeliefSource::Sensed;
    ++object.observations;
    (void)weigh(object.existence, 1.0, p_stamp, m_tracking->existence);
    publish(p_index, true);
    return true;
}

// -----------------------------------------------------------------------------
void Beliefs::miss(std::size_t p_index, Seconds p_stamp)
{
    drift(p_index, p_stamp);
    (void)weigh(
        m_objects[p_index].existence, 0.0, p_stamp, m_tracking->existence);
    publish(p_index, false);
}

// -----------------------------------------------------------------------------
void Beliefs::publish(std::size_t p_index, bool p_seen)
{
    WorldObject& object = m_objects[p_index];
    Filter& filter = m_filters[p_index];
    TrackState const before = object.state;
    object.position_variance =
        std::max(filter.x.position_variance, filter.y.position_variance);
    if (object.existence.confirmed)
    {
        filter.confirmed_once = true;
        object.state = p_seen ? TrackState::Confirmed : TrackState::Occluded;
    }
    else
    {
        object.state =
            filter.confirmed_once ? TrackState::Lost : TrackState::Tentative;
    }
    if (object.state == TrackState::Lost && before != TrackState::Lost)
    {
        ++m_counts.losses;
    }
}

// -----------------------------------------------------------------------------
//! True when tracking may give a camera detection to @p p_object: the
//! truth, its mock and a carried object are written by others.
// -----------------------------------------------------------------------------
static bool byCamera(WorldObject const& p_object)
{
    return p_object.source != BeliefSource::Truth &&
           p_object.source != BeliefSource::NoisyTruth &&
           p_object.source != BeliefSource::Carried;
}

// -----------------------------------------------------------------------------
void Beliefs::associate(Detections const& p_detections)
{
    //! A detection of a class with its point in the frame of the beliefs.
    struct Seen
    {
        Detection const* detection;
        Vector3 point;
    };
    std::vector<Seen> seen;
    Pose const& camera = p_detections.camera;
    for (Detection const& detection : p_detections.items)
    {
        if (detection.label == PERSON_LABEL ||
            find(detection.label) != nullptr ||
            (!detection.pose && !detection.position) ||
            std::ranges::none_of(m_objects,
                                 [&](WorldObject const& p_object)
                                 { return p_object.kind == detection.label; }))
        {
            continue;
        }
        seen.push_back({ &detection,
                         camera * (detection.pose ? detection.pose->position
                                                  : *detection.position) });
    }
    // Sure detections first, as the people tracker does.
    std::ranges::stable_sort(
        seen,
        [](Seen const& p_a, Seen const& p_b)
        { return p_a.detection->confidence > p_b.detection->confidence; });
    for (Seen const& one : seen)
    {
        double const sigma =
            m_tracking->measure_noise.value() *
            std::max(1.0, (one.point - camera.position).norm());
        double const variance = square(sigma);
        // The objects already confirmed first, then the doubtful ones: a
        // known cup is a better match than a prior.
        std::optional<std::size_t> best;
        for (bool const confirmed : { true, false })
        {
            double fit = 1.0;
            for (std::size_t i = 0; i < m_objects.size(); ++i)
            {
                WorldObject const& object = m_objects[i];
                if (object.kind != one.detection->label ||
                    m_evidence[i] != Evidence::None || !byCamera(object) ||
                    object.state == TrackState::Lost ||
                    object.existence.confirmed != confirmed)
                {
                    continue;
                }
                double const score =
                    gated(i, one.point, variance, p_detections.stamp);
                if (score <= fit)
                {
                    fit = score;
                    best = i;
                }
            }
            if (best)
            {
                break;
            }
        }
        if (best && observeTracked(*best,
                                   one.point,
                                   variance,
                                   one.detection->confidence,
                                   p_detections.stamp))
        {
            m_evidence[*best] = Evidence::Detected;
        }
    }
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
    if (m_tracking)
    {
        return observeTracked(std::size_t(object - m_objects.data()),
                              p_point,
                              square(m_tracking->measure_noise.value()),
                              p_confidence,
                              p_stamp);
    }
    if (isOlder(*object, p_stamp))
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
        if (!m_tracking)
        {
            return;
        }
        // The robot knows where the object is: confirmed, little doubt.
        std::size_t const index = std::size_t(object - m_objects.data());
        Filter& filter = m_filters[index];
        double const variance = square(m_tracking->measure_noise.value());
        filter.x = makeConstantVelocityAxis(p_position.x, variance, 0.0);
        filter.y = makeConstantVelocityAxis(p_position.y, variance, 0.0);
        filter.z = makeConstantVelocityAxis(p_position.z, variance, 0.0);
        filter.stamp = p_stamp;
        Existence& existence = object->existence;
        existence.confidence = 1.0;
        existence.hits = std::max(existence.hits, m_tracking->existence.hits);
        existence.confirmed = true;
        existence.stamp = std::max(existence.stamp, p_stamp);
        publish(index, true);
    }
}

// -----------------------------------------------------------------------------
//! True when @p p_object should show in the picture of @p p_detections: in
//! front of the camera, nearer than the range, large enough, inside the
//! picture without its edges (VIEW_MARGIN), and not behind the box of
//! another detection.
// -----------------------------------------------------------------------------
static bool inView(Detections const& p_detections,
                   WorldObject const& p_object,
                   Beliefs::Tracking const& p_tracking)
{
    CameraIntrinsics const& lens = p_detections.intrinsics;
    Vector3 const local = p_detections.camera.inverse() * p_object.position;
    if (lens.width == 0U || lens.height == 0U ||
        local.norm() > p_tracking.range.value())
    {
        return false;
    }
    double const side = std::max(p_object.size.x, p_object.size.y);
    if (side > 0.0 && local.z > 0.0 &&
        side * std::max(lens.fx, lens.fy) / local.z < p_tracking.smallest_size)
    {
        return false;
    }
    auto const pixel = lens.project(local);
    if (!pixel)
    {
        return false;
    }
    double const width = double(lens.width);
    double const height = double(lens.height);
    double const u = (*pixel)[0];
    double const v = (*pixel)[1];
    if (u < VIEW_MARGIN * width || u > (1.0 - VIEW_MARGIN) * width ||
        v < VIEW_MARGIN * height || v > (1.0 - VIEW_MARGIN) * height)
    {
        return false;
    }
    return std::ranges::none_of(p_detections.items,
                                [&](Detection const& p_other)
                                {
                                    return p_other.label != p_object.name &&
                                           u >= double(p_other.box[0]) &&
                                           u <= double(p_other.box[2]) &&
                                           v >= double(p_other.box[1]) &&
                                           v <= double(p_other.box[3]);
                                });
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
    double const across =
        double(box[2] - box[0] + 1) / std::max(1.0, hi_u - lo_u);
    double const down =
        double(box[3] - box[1] + 1) / std::max(1.0, hi_v - lo_v);
    return across >= Beliefs::WHOLE_VIEW && down >= Beliefs::WHOLE_VIEW;
}

// -----------------------------------------------------------------------------
void Beliefs::update(Detections const& p_detections)
{
    Pose const& camera = p_detections.camera;
    if (m_tracking)
    {
        m_evidence.assign(m_objects.size(), Evidence::None);
    }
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
        std::size_t const index = std::size_t(object - m_objects.data());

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
                camera.rotation * p_detections.intrinsics.ray(
                                      detection.center[0], detection.center[1]);
            double const height = top(*object).value() - camera.position.z;
            if (std::abs(ray.z) < 1e-9 || height / ray.z <= 0.0)
            {
                continue;
            }
            point = camera.position + ray * (height / ray.z);
            if (!seenWhole(p_detections, detection, *object, point))
            {
                if (m_tracking && m_evidence[index] == Evidence::None)
                {
                    m_evidence[index] = Evidence::Partial;
                }
                continue;
            }
        }
        if (!m_tracking)
        {
            (void)observe(detection.label,
                          point,
                          detection.confidence,
                          p_detections.stamp);
            continue;
        }
        // The doubt of a measure grows with its distance to the camera.
        double const sigma = m_tracking->measure_noise.value() *
                             std::max(1.0, (point - camera.position).norm());
        if (observeTracked(index,
                           point,
                           square(sigma),
                           detection.confidence,
                           p_detections.stamp,
                           detection.pose || detection.position))
        {
            m_evidence[index] = Evidence::Detected;
        }
    }
    if (!m_tracking)
    {
        return;
    }
    associate(p_detections);
    // The objects that should be in the picture and were not detected.
    for (std::size_t i = 0; i < m_objects.size(); ++i)
    {
        WorldObject const& object = m_objects[i];
        if (m_evidence[i] != Evidence::None || !byCamera(object))
        {
            continue;
        }
        if (inView(p_detections, object, *m_tracking))
        {
            miss(i, p_detections.stamp);
            continue;
        }
        // No evidence: only the doubt grows.
        drift(i, p_detections.stamp);
        m_objects[i].position_variance = std::max(
            m_filters[i].x.position_variance, m_filters[i].y.position_variance);
    }
}

} // namespace robotik
