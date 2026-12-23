// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Beliefs.hpp
//! Stores what the robot believes about nearby objects and people: their
//! positions, sizes and the reliability of the observations.
//!
//! Skills read this belief, never the ground truth of the simulator: a real
//! robot has no ground truth. A belief comes from the scenario logic (where objects
//! should be), from detectors, or from the simulator when the scenario asks
//! for a truth fidelity (see doc/reference/glossary.md: "Perception fidelity").
//!
//! @par Contract
//! - Promises: each belief says where it comes from (@ref
//!   robotik::BeliefSource) and when it was last seen; an old belief is not
//!   taken as fresh.
//! - Expects: skills and observers read it; only perception, the scenario logic
//!   (priors) and the cell (truth fidelity) write it.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Perception/Detection.hpp"

#include <limits>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Where a belief comes from: a robot can never tell, but a report and a
//! test must (see @ref PerceptionFidelity).
// ****************************************************************************
enum class BeliefSource : std::uint8_t
{
    Prior,      //!< Told by the scenario logic (the layout); never observed.
    Sensed,     //!< Observed by the perception pipeline.
    NoisyTruth, //!< Written by the simulator from the truth, degraded.
    Truth,      //!< Written by the simulator from the truth (a mock).
    //! Moved by the robot that carries it: the robot knows where it put it
    //! on itself (a tray, a hand), no sensor saw it there. Written by the
    //! skill that carries it, as a grasp skill writes the label of a cup.
    Carried,
};

// ****************************************************************************
//! Belief about one object, in the robot base frame (in the world frame when
//! several robots share the beliefs: Simulation::beliefFrame).
//!
//! @code
//! robotik::WorldObject const* cube = p_context.beliefs.find("red_cube");
//! if (cube != nullptr && observed(*cube))
//!     aimAt(cube->position.x, cube->position.y, top(*cube));
//! @endcode
// ****************************************************************************
struct WorldObject
{
    //! Object name, matched to the detection labels.
    std::string name;
    //! Estimated center (m).
    Vector3 position = Vector3::ZERO;
    //! Known extents (m); zero when unknown.
    Vector3 size = Vector3::ZERO;
    //! Confidence of the last observation; 0 for a prior never observed.
    float confidence = 0.0F;
    //! Time of the last observation.
    Seconds seen{ -1.0 };
    //! Number of observations since the last reset.
    std::uint32_t observations = 0;
    //! Where the last value comes from.
    BeliefSource source = BeliefSource::Prior;
};

// -------------------------------------------------------------------------
//! @return True when the object was seen at least once since the reset;
//!   false for a prior only.
// -------------------------------------------------------------------------
[[nodiscard]] inline bool observed(WorldObject const& p_object)
{
    return p_object.observations > 0U;
}

// -------------------------------------------------------------------------
//! @return Height of the top face (center plus half the extent).
// -------------------------------------------------------------------------
[[nodiscard]] inline Length top(WorldObject const& p_object)
{
    return Length(p_object.position.z + 0.5 * p_object.size.z);
}

// ****************************************************************************
//! Belief about one person, in the same frame as the objects.
//!
//! Keep an estimated speed for each person and smooth it over successive
//! observations. Skills can then tell whether someone is approaching or
//! passing. A person name starts as a track id, such as @c person_3. It can
//! become a recognised name later. When perception is simulated from the actual
//! state, the name is the actor id.
//!
//! @code
//! for (robotik::WorldPerson const& person : p_context.beliefs.persons())
//!     if (robotik::approachSpeed(person, robotik::Vector3::ZERO) > 0.25)
//!         greet(person.name);
//! @endcode
// ****************************************************************************
struct WorldPerson
{
    //! Id of the person for the robot.
    std::string name;
    //! Estimated position of the feet on the floor, or of the body (m).
    Vector3 position = Vector3::ZERO;
    //! Estimated velocity, smoothed; zero after one observation.
    Vector3mps velocity = Vector3mps::ZERO;
    //! Confidence of the last observation.
    float confidence = 0.0F;
    //! Time of the last observation.
    Seconds seen{ -1.0 };
    //! Number of observations.
    std::uint32_t observations = 0;
    //! Where the last value comes from.
    BeliefSource source = BeliefSource::Sensed;
};

// -------------------------------------------------------------------------
//! Speed at which a person comes toward a point, on the floor plane: the
//! velocity projected on the line from the person to the point.
//! @param p_person The belief.
//! @param p_point The point, often the robot (the origin of the base frame).
//! @return m/s; positive when the person comes nearer, negative when the
//!   person goes away, zero when the person is on the point.
// -------------------------------------------------------------------------
[[nodiscard]] LinearVelocity approachSpeed(WorldPerson const& p_person,
                                           Vector3 const& p_point);

// -------------------------------------------------------------------------
//! Distance from a person to a point on the floor plane (m).
// -------------------------------------------------------------------------
[[nodiscard]] Length floorDistance(WorldPerson const& p_person,
                                   Vector3 const& p_point);

// ****************************************************************************
//! Dense list of beliefs, matched to detections by label.
//!
//! Store the estimated position of each object, how reliable it is, and when it
//! was last seen. Skills, planner observers and behavior trees use these
//! estimates. They do not read the actual positions stored by the simulator.
//! The mission fills the estimates from detectors or from a simulated detector
//! source chosen by the scenario.
//!
//! Objects of known size are assumed to rest on a support: an observation
//! refines their horizontal position and keeps their height. Without a 3D
//! point, a detection center is lifted by intersecting its pixel ray with the
//! top plane of the object. A detection farther than the @ref gate from the
//! belief is ignored, so one wrong detection does not teleport an object.
//! An object never seen keeps its prior; @ref observed tells it apart.
//!
//! @code
//! robotik::Beliefs beliefs;
//! beliefs.add("red_cube", robotik::Vector3(0.4, 0.0, 0.02),
//!             robotik::Vector3(0.04, 0.04, 0.04));      // prior
//! beliefs.gate(0.10);                         // ignore jumps > 10 cm
//! beliefs.update(pipeline.process(frame));     // perception
//! @endcode
// ****************************************************************************
class Beliefs
{
public:

    // -------------------------------------------------------------------------
    //! Declares an object with a prior position, or resets the prior of a
    //! known one.
    //! @param p_name Object name, matched to the detection labels.
    //! @param p_position Prior center (m).
    //! @param p_size Known extents (m); zero when unknown.
    //! @return The belief.
    // -------------------------------------------------------------------------
    WorldObject&
    add(std::string p_name, Vector3 p_position, Vector3 p_size = {});

    // -------------------------------------------------------------------------
    //! Finds a belief by name.
    //! @param p_name Object name.
    //! @return The belief, or null.
    // -------------------------------------------------------------------------
    [[nodiscard]] WorldObject* find(std::string_view p_name);

    //! @copydoc find(std::string_view)
    [[nodiscard]] WorldObject const* find(std::string_view p_name) const;

    // -------------------------------------------------------------------------
    //! Rejects observations too far from the current belief: a detector
    //! matching the wrong thing (a robot link of the same color) must not
    //! teleport an object. Unbounded by default.
    //! @param p_distance Largest accepted jump (m).
    // -------------------------------------------------------------------------
    void setGate(Length p_distance)
    {
        m_gate = p_distance;
    }

    // -------------------------------------------------------------------------
    //! @return The largest accepted jump (m).
    // -------------------------------------------------------------------------
    [[nodiscard]] Length getGate() const
    {
        return m_gate;
    }

    // -------------------------------------------------------------------------
    //! Records that an object was seen. Unknown names and observations
    //! outside the @ref gate are ignored.
    //! @param p_name Object name.
    //! @param p_point Seen position (robot base frame).
    //! @param p_confidence Confidence of the detector in [0, 1].
    //! @param p_stamp Time of the observation.
    //! @return True when the belief was updated.
    // -------------------------------------------------------------------------
    bool observe(std::string_view p_name,
                 Vector3 const& p_point,
                 float p_confidence,
                 Seconds p_stamp);

    // -------------------------------------------------------------------------
    //! Overwrites the belief (perception mock / RL). No gate. Stamps @p_stamp so
    //! Detect sees a fresh observation.
    //! @param p_name Object name.
    //! @param p_position New center (m).
    //! @param p_stamp Time of the observation.
    //! @param p_source Where the value comes from.
    // -------------------------------------------------------------------------
    void place(std::string_view p_name,
               Vector3 const& p_position,
               Seconds p_stamp,
               BeliefSource p_source = BeliefSource::Truth);

    // -------------------------------------------------------------------------
    //! Folds the detections of one frame into the beliefs. A detection of an
    //! object updates the object of the same label. A detection labelled
    //! @ref PERSON_LABEL with a track id @c n (see @ref PersonTracker) and a
    //! 3D point updates the person @c person_n; without a track id it is
    //! ignored. A detection with neither a 3D point nor a pose (one camera,
    //! no depth) is placed on the top face of the object; it is ignored
    //! when the object is seen only in part: its top face would leave the
    //! picture, or the detection box is smaller than the face would look
    //! (@ref WHOLE_VIEW), as when the gripper hides the object it nears.
    //! The belief then keeps the last position seen whole.
    //! @param p_detections Detections with the camera pose of the frame.
    // -------------------------------------------------------------------------
    void update(Detections const& p_detections);

    //! The smallest part of the expected size, across and down, that a
    //! detection box must have to be seen whole. A box seen whole measures
    //! 0.95 to 1.25 times the projected top face (its sides add to it); a
    //! hidden part takes it below.
    static constexpr double WHOLE_VIEW = 0.85;

    // -------------------------------------------------------------------------
    //! Records that a person was seen. A new name adds the person. The
    //! velocity is the change of position since the last observation,
    //! smoothed (half the old value, half the new one); the first
    //! observation gives a zero velocity. No gate: a person may run.
    //! @param p_name Id of the person for the robot.
    //! @param p_point Seen position (frame of the beliefs).
    //! @param p_confidence Confidence of the detector in [0, 1].
    //! @param p_stamp Time of the observation.
    //! @param p_source Where the value comes from.
    //! @return The belief.
    // -------------------------------------------------------------------------
    WorldPerson& observePerson(std::string_view p_name,
                               Vector3 const& p_point,
                               float p_confidence,
                               Seconds p_stamp,
                               BeliefSource p_source = BeliefSource::Sensed);

    // -------------------------------------------------------------------------
    //! Finds the belief about a person.
    //! @param p_name Id of the person for the robot.
    //! @return The belief, or null when the robot never saw this person.
    // -------------------------------------------------------------------------
    [[nodiscard]] WorldPerson const* findPerson(std::string_view p_name) const;

    // -------------------------------------------------------------------------
    //! Forgets a person (a track the detector dropped). Nothing happens for
    //! an unknown name.
    //! @param p_name Id of the person for the robot.
    // -------------------------------------------------------------------------
    void forgetPerson(std::string_view p_name);

    // -------------------------------------------------------------------------
    //! Writes a fact the robot keeps in memory: what it did, not what it
    //! saw (@c greeted_person_2 = 1). A skill writes it; a condition reads
    //! it with @c (memory key).
    //! @param p_key Name of the fact.
    //! @param p_value Its value.
    // -------------------------------------------------------------------------
    void remember(std::string_view p_key, double p_value)
    {
        m_memory.insert_or_assign(std::string(p_key), p_value);
    }

    // -------------------------------------------------------------------------
    //! @param p_key Name of a fact.
    //! @return Its value, or nothing when the robot never wrote it.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<double> recall(std::string_view p_key) const
    {
        auto const found = m_memory.find(p_key);
        return found == m_memory.end() ? std::nullopt
                                       : std::optional<double>(found->second);
    }

    // -------------------------------------------------------------------------
    //! @return Every belief about an object, in declaration order.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<WorldObject const> objects() const
    {
        return m_objects;
    }

    // -------------------------------------------------------------------------
    //! @return Every belief about a person, in the order first seen.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<WorldPerson const> persons() const
    {
        return m_persons;
    }

    // -------------------------------------------------------------------------
    //! Forgets every belief.
    // -------------------------------------------------------------------------
    void clear()
    {
        m_objects.clear();
        m_persons.clear();
        m_memory.clear();
    }

private:

    //! Beliefs about objects, in declaration order.
    std::vector<WorldObject> m_objects;
    //! Beliefs about people, in the order first seen.
    std::vector<WorldPerson> m_persons;
    //! Facts the robot wrote (@ref remember).
    std::map<std::string, double, std::less<>> m_memory;
    //! Largest accepted jump (m).
    Length m_gate{ std::numeric_limits<double>::infinity() };
};

} // namespace robotik
