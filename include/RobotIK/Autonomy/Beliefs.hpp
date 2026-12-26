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
#include "RobotIK/Common/Estimation/ConstantVelocity.hpp"
#include "RobotIK/Common/Estimation/Existence.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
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
//! Where a tracked object is in its life (see @ref Beliefs::Tracking). The
//! end of a track never removes the object: a lost object keeps its last
//! position, and the next detection anywhere finds it again.
// ****************************************************************************
enum class TrackState : std::uint8_t
{
    //! Never confirmed yet: a prior, or a few detections only.
    Tentative,
    //! Confirmed, and seen when last in view.
    Confirmed,
    //! Confirmed, but not seen when last in view: hidden, or gone; the
    //! confidence still holds it.
    Occluded,
    //! Was confirmed, then missed until the confidence fell below the low
    //! limit. Its position is the last one estimated.
    Lost,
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
    //! Class of the object, as a detector writes it in a label (@c cup);
    //! empty: only a detection of its name updates it. Several objects may
    //! share a class: their names tell them apart.
    std::string kind;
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
    //! How sure the robot is that the object is there, filtered with a
    //! hysteresis; with @ref Beliefs::Tracking only (else stays empty).
    //! Not the score of the detector: that is @ref confidence.
    Existence existence;
    //! Variance of the horizontal position (m²); with @ref Beliefs::Tracking
    //! only (else 0).
    double position_variance = 0.0;
    //! Where the object is in its life; with @ref Beliefs::Tracking only.
    TrackState state = TrackState::Tentative;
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

// ----------------------------------------------------------------------------
//! @return True when the centre of an object is above the footprint of a place
//!   (a box, a pad, a zone), whatever its height.
// ----------------------------------------------------------------------------
[[nodiscard]] inline bool isOver(WorldObject const& p_object,
                                 WorldObject const& p_place)
{
    return std::abs(p_object.position.x - p_place.position.x) <
               0.5 * p_place.size.x &&
           std::abs(p_object.position.y - p_place.position.y) <
               0.5 * p_place.size.y;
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
//! A fact a person told the robot: a belief like the others, that no sensor
//! gave. It says who told it and when, so that a report can tell it from what
//! the robot saw. What the robot sees for itself wins over it: the planning
//! domain says how (an observer is read before what was told).
//!
//! @code
//! // "The espresso is on the second table."
//! beliefs.learn({ "expected", { "espresso", "table2" }, "alice", now });
//! @endcode
// ****************************************************************************
struct ToldFact
{
    //! Predicate of the planning domain.
    std::string predicate;
    //! Its arguments, as entity ids. The last one is the value told.
    std::vector<std::string> args;
    //! Who told it.
    std::string speaker{};
    //! When, on the clock of the mission.
    Seconds time{};
};

// ----------------------------------------------------------------------------
//! @return True when two facts give a value to the same thing: the same
//!   predicate, and the same arguments but the last one.
// ----------------------------------------------------------------------------
[[nodiscard]] inline bool isAboutTheSame(ToldFact const& p_a,
                                         ToldFact const& p_b)
{
    return p_a.predicate == p_b.predicate &&
           p_a.args.size() == p_b.args.size() && !p_a.args.empty() &&
           std::equal(p_a.args.begin(), p_a.args.end() - 1, p_b.args.begin());
}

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
//! With @ref setTracking, each object keeps a doubt on its position and a
//! confidence that it is there (@ref Tracking): a statistical gate replaces
//! the fixed one, and an image that should have shown the object but did
//! not lowers the confidence slowly.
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

    // ************************************************************************
    //! How objects are tracked: a doubt on the position of each object, a
    //! gate on the doubt, and a confidence that the object is there.
    //!
    //! Why: a fixed gate of 10 cm refuses a cup that the robot sees again
    //! after a long walk, and accepts a wrong detection of a cup it has
    //! seen a hundred times. A doubt that grows while the object is not
    //! seen, and shrinks with each detection, makes the gate fit.
    //!
    //! How: an object rests where it is (a filter of constant position on
    //! each axis, @ref correct). Its doubt grows by @ref drift at each frame
    //! that does not show it, never above the doubt of a prior. A detection passes if
    //! its squared Mahalanobis distance is below @ref CHI2_95_2D (height
    //! kept: object of known size) or @ref CHI2_95_3D. A lost object, and
    //! a prior never seen, accept a detection of their name anywhere
    //! (reacquisition; the prior was a hint). Each frame gives an
    //! evidence to each object (@ref weigh): 1 when a detection is
    //! accepted; 0 when the object is in the picture, nearer than
    //! @ref range, as large as @ref smallest_size, not behind another
    //! detection, and no detection of it is accepted; none otherwise (out of view, seen in part, no frame).
    //! @ref Beliefs::place (truth, carried) confirms the object.
    //!
    //! A detection labelled with a class (@ref WorldObject::kind) and not
    //! a name, with a 3D point, updates the object of that class that fits
    //! it best, sure detections first; a lost object is never found again
    //! by its class alone (it needs its name). An object of known size
    //! keeps its height while it rests; found again from a 3D point, it
    //! takes the measured height (someone moved it to another table).
    //!
    //! Limits: an object that moves while seen is followed only by its
    //! detections, without a speed; one carried by the robot is written by
    //! @ref place. Without a depth image the robot cannot tell a hidden
    //! object from a missing one, unless a detection covers it. Track in a
    //! fixed frame (perception.frame: world) when the robot moves.
    // ************************************************************************
    struct Tracking
    {
        //! Limits and speed of the confidence.
        ExistenceRule existence;
        //! Standard deviation of a measured position, at 1 m from the
        //! camera; it grows with the distance.
        Length measure_noise{ 0.03 };
        //! Standard deviation of a prior position (the layout): the most
        //! doubt the robot has about an object.
        Length prior_noise{ 0.3 };
        //! Growth of the standard deviation while the object is not seen,
        //! in m per square root of a second.
        double drift = 0.02;
        //! Beyond this distance from the camera, a miss gives no evidence.
        Length range{ 3.0 };
        //! An object of known size that would look smaller than this in
        //! the picture (its largest side, in pixels) gives no evidence by a
        //! miss: the detector may not see so small an object. Calibrate it
        //! for the detector (YOLOX nano: about 40 px for a cup).
        double smallest_size = 16.0;
    };

    // -------------------------------------------------------------------------
    //! Declares an object with a prior position, or resets the prior of a
    //! known one.
    //! @param p_name Object name, matched to the detection labels.
    //! @param p_position Prior center (m).
    //! @param p_size Known extents (m); zero when unknown.
    //! @param p_kind Class of the object (@ref WorldObject::kind); empty
    //!   keeps the class of a known object.
    //! @return The belief.
    // -------------------------------------------------------------------------
    WorldObject& add(std::string p_name,
                     Vector3 p_position,
                     Vector3 p_size = {},
                     std::string_view p_kind = {});

    // -------------------------------------------------------------------------
    //! Finds a belief by name.
    //! @param p_name Object name.
    //! @return The belief, or null.
    // -------------------------------------------------------------------------
    [[nodiscard]] WorldObject* find(std::string_view p_name);

    //! @copydoc find(std::string_view)
    [[nodiscard]] WorldObject const* find(std::string_view p_name) const;

    // -------------------------------------------------------------------------
    //! Tracks the objects (see @ref Tracking) from now on; the gate of
    //! @ref setGate is then unused. The beliefs already declared start
    //! again from their position, with the doubt of a prior.
    //! @param p_tracking Noises and limits.
    // -------------------------------------------------------------------------
    void setTracking(Tracking const& p_tracking);

    // ************************************************************************
    //! What tracking did since the last @ref clear: the metrics
    //! @c track.* of a run.
    // ************************************************************************
    struct Counts
    {
        //! Lost objects found again by a detection outside their gate.
        std::uint32_t reacquisitions = 0U;
        //! Times an object became lost.
        std::uint32_t losses = 0U;
        //! Detections of a name refused by the gate.
        std::uint32_t refused = 0U;
    };

    // -------------------------------------------------------------------------
    //! @return What tracking did since the last @ref clear; zeros without
    //!   tracking.
    // -------------------------------------------------------------------------
    [[nodiscard]] Counts const& getCounts() const
    {
        return m_counts;
    }

    // -------------------------------------------------------------------------
    //! @return The tracking settings, or nothing when objects are not
    //!   tracked.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Tracking> const& getTracking() const
    {
        return m_tracking;
    }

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
    //! outside the gate are ignored. With @ref Tracking, the measure has
    //! the noise of a measure at 1 m.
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
    //! Overwrites the belief (perception mock / RL, a carried object). No
    //! gate; with @ref Tracking, the object is confirmed. Stamps @p_stamp so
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
    //! With @ref Tracking, a detection of a class updates an object of
    //! that class, and the objects not detected in the frame receive
    //! their evidence too (see @ref Tracking).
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
    //! Believes what a person said. It replaces what was told about the same
    //! thing: the same predicate and the same arguments but the last one (a
    //! cup is expected in one place).
    //! @param p_fact What was said.
    // -------------------------------------------------------------------------
    void learn(ToldFact p_fact)
    {
        std::erase_if(m_told,
                      [&p_fact](ToldFact const& p_known)
                      { return isAboutTheSame(p_known, p_fact); });
        m_told.push_back(std::move(p_fact));
    }

    // -------------------------------------------------------------------------
    //! Adds a fact beside those told about the same thing: what the robot
    //! would believe if one of several answers came. For a copy of the
    //! beliefs, to compare the answers; never for those of the robot.
    //! @param p_fact A possible answer.
    // -------------------------------------------------------------------------
    void suppose(ToldFact p_fact)
    {
        m_told.push_back(std::move(p_fact));
    }

    // -------------------------------------------------------------------------
    //! @return What persons told, the oldest first.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<ToldFact const> getTold() const
    {
        return m_told;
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
        m_filters.clear();
        m_persons.clear();
        m_memory.clear();
        m_told.clear();
        m_counts = {};
    }

private:

    //! What tracking keeps of an object besides its @ref WorldObject. Same
    //! index as in @ref m_objects.
    struct Filter
    {
        //! Position (m) along each axis; the speed stays zero.
        ConstantVelocityAxis x;
        ConstantVelocityAxis y;
        ConstantVelocityAxis z;
        //! Time of the state; negative before any measure.
        Seconds stamp{ -1.0 };
        //! True once the object was confirmed: a later fall is a loss.
        bool confirmed_once = false;
    };

    //! Evidence a frame gives an object (Beliefs::update).
    enum class Evidence : std::uint8_t
    {
        None,     //!< Out of view, or not tracked.
        Detected, //!< A detection was accepted.
        Partial,  //!< Detected, seen in part: no evidence.
    };

    //! Starts the filter of object @p p_index again at its position with
    //! the doubt of a prior.
    void restart(std::size_t p_index);
    //! Grows the doubt of object @p p_index up to @p p_stamp.
    void drift(std::size_t p_index, Seconds p_stamp);
    //! Tracked version of observe: @p p_variance is the variance of the
    //! measure; @p p_height true when @p p_point measures the height (a 3D
    //! point, not a point put on the top plane).
    bool observeTracked(std::size_t p_index,
                        Vector3 const& p_point,
                        double p_variance,
                        float p_confidence,
                        Seconds p_stamp,
                        bool p_height = true);
    //! Squared Mahalanobis distance of @p p_point to object @p p_index at
    //! @p p_stamp, divided by the limit of its gate: at most 1 passes.
    double gated(std::size_t p_index,
                 Vector3 const& p_point,
                 double p_variance,
                 Seconds p_stamp);
    //! Gives the detections of a class, with a 3D point, to the objects of
    //! that class not detected by name in the frame.
    void associate(Detections const& p_detections);
    //! A miss of object @p p_index at @p p_stamp: lowers its confidence.
    void miss(std::size_t p_index, Seconds p_stamp);
    //! Copies the filter of object @p p_index into its belief.
    void publish(std::size_t p_index, bool p_seen);

    //! Beliefs about objects, in declaration order.
    std::vector<WorldObject> m_objects;
    //! Beliefs about people, in the order first seen.
    std::vector<WorldPerson> m_persons;
    //! Facts the robot wrote (@ref remember).
    std::map<std::string, double, std::less<>> m_memory;
    //! Facts persons told (@ref learn).
    std::vector<ToldFact> m_told;
    //! Largest accepted jump (m).
    Length m_gate{ std::numeric_limits<double>::infinity() };
    //! The filter of each object, same index; used with tracking only.
    std::vector<Filter> m_filters;
    //! How objects are tracked; nothing: not tracked.
    std::optional<Tracking> m_tracking;
    //! Evidence of the frame being folded, one per object (reused).
    std::vector<Evidence> m_evidence;
    //! What tracking did since the last clear.
    Counts m_counts;
};

} // namespace robotik
