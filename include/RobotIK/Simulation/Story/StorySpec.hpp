// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file StorySpec.hpp
//! Describes the events of a story and the actions of its people, vehicles or
//! animals. A condition starts an event, which then runs its list of actions.
//! These actors follow the story; robot skills do not control them.
//!
//! The Package layer reads it from the @c story: section of a scenario file
//! (doc/reference/07-story-file.md); a program may also fill it in C++.
//!
//! @par Contract
//! - Promises: plain data; nothing here reads a file or moves an actor.
//! - Expects: ids of events are unique; an action that moves names an actor
//!   of type @c actor in the world (checked when the cell is built). A
//!   keyword that is not built in is a @ref StoryAction::Type::Custom action:
//!   a scenario logic adds it (@ref robotik::SimulatedMission::addStoryAction), else
//!   the mission refuses it when it is built.
//! - Errors: none here; the reader and @ref robotik::Story return a message.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Simulation/Cell/CellDesc.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! How an actor of the world looks and moves (@c actor: of an entity of type
//! @c actor).
//!
//! Why: a person walks on arcs at a few speeds, has a head the robot looks
//! at, and plays clips (Idle, Walk, Run, Wave) when a view draws it. These
//! numbers are the same for every story it plays in.
//!
//! @code{.yaml}
//! - id: visitor
//!   type: actor
//!   model: robotik.people.soldier      # a glTF; optional (headless: none)
//!   pose: { position: [6, 0, 0], rpy: [0, 0, 3.14] }
//!   actor:
//!     height: 1.8
//!     walk_speed: 1.3
//!     run_speed: 3.0
//!     model_yaw: 1.5708                # rad, so that it faces +X
//!     clips: { idle: Idle, walk: Walk, run: Run, talk: Idle }
//!     frames: { head: [0, 0, 1.65] }
//! @endcode
//!
//! The actor faces +X of its own frame and turns about Z, like a mobile
//! robot. Limits: no physics, so a robot passes through it and a lidar does
//! not see it yet (ROADMAP-HRI.md).
// ****************************************************************************
//! Where an action goes or looks: a named place of the story, an entity, a
//! frame of an entity (@c robot.tool0, @c visitor.head) or a point.
// ****************************************************************************
struct StoryTarget
{
    //! Place, entity or @c entity.frame; empty when @ref point is set.
    std::string reference;
    //! A point of the floor (z ignored), in the world frame.
    std::optional<Vector3> point;
};

// ****************************************************************************
//! How fast a moving action goes.
// ****************************************************************************
enum class Gait : std::uint8_t
{
    Walk, //!< @c walk_speed, clip @c walk.
    Run,  //!< @c run_speed, clip @c run.
};

struct StoryAction;

//! The keywords of the built-in actions. Any other keyword of a story file
//! is a @ref StoryAction::Type::Custom action.
inline constexpr std::array<std::string_view, 20> STORY_KEYWORDS = {
    "walk_to",  "run_to",     "follow_path", "follow",   "turn_to",
    "wait",     "wait_until", "say",         "play",     "expression",
    "teleport", "show",       "hide",        "set",      "add",
    "start",    "stop",       "choose",      "parallel", "race"
};

// ****************************************************************************
//! One branch of a @c choose action, drawn with its weight, or of a
//! @c parallel or @c race action, played with the other branches.
// ****************************************************************************
struct StoryBranch
{
    //! @c choose: relative chance of this branch; @c parallel, @c race: unused.
    double weight = 1.0;
    //! What the branch does.
    std::vector<StoryAction> actions;
};

// ****************************************************************************
//! One step of an event. The fields used depend on @ref type; the others
//! keep their default. The YAML keyword of each type is in the comment.
// ****************************************************************************
struct StoryAction
{
    // ------------------------------------------------------------------------
    //! What the action does.
    // ------------------------------------------------------------------------
    enum class Type : std::uint8_t
    {
        WalkTo,     //!< @c walk_to / @c run_to: go to a target, stop near it.
        FollowPath, //!< @c follow_path: go through points, in order.
        Follow,     //!< @c follow: keep a distance behind a target.
        TurnTo,     //!< @c turn_to: face a target or a heading.
        Wait,       //!< @c wait: stand still for a time.
        WaitUntil,  //!< @c wait_until: stand still until a condition holds.
        Say,        //!< @c say: speak a sentence.
        Play,       //!< @c play: play a clip (wave, sit, point).
        Expression, //!< @c expression: a face (smile, angry) for a view.
        Teleport,   //!< @c teleport: be somewhere at once.
        Show,       //!< @c show: be seen (true) or leave the world (false).
        Set,        //!< @c set: give a value to a story variable.
        Add,        //!< @c add: add to a story variable.
        Start,      //!< @c start: start other events now.
        Stop,       //!< @c stop: cancel other events.
        Choose,     //!< @c choose: play one branch, drawn by weight.
        Parallel,   //!< @c parallel: play every branch at the same time;
                    //!< ends when all are done, fails when one fails.
        Race,       //!< @c race: play every branch at the same time; ends
                    //!< as the first branch that ends (done or failed),
                    //!< and drops the others.
        Custom,     //!< Another keyword: added by a scenario logic
                    //!< (@ref robotik::CustomStoryAction).
    };

    //! What the action does.
    Type type = Type::Wait;
    //! Line of the action in the YAML, for messages ("event 'arrive', action 2").
    std::string where;

    // --- Moves -------------------------------------------------------------
    //! Where to go, follow or look (one target; several for follow_path).
    std::vector<StoryTarget> targets;
    //! Walk or run.
    Gait gait = Gait::Walk;
    //! Speed (m/s), or nothing: the speed of the gait.
    std::optional<LinearVelocity> speed;
    //! @c walk_to stops this far from the target (m), body radius added;
    //! @c follow keeps this distance.
    Length distance{ 0.0 };
    //! @c follow: 0 behind the target, +1 at its left, -1 at its right
    //! (@c beside: left | right), @ref distance away from it.
    int beside = 0;
    //! @c follow_path starts again at the first point; @c play loops.
    bool loop = false;
    //! @c turn_to a heading (rad) instead of a target.
    std::optional<Radians> heading;

    // --- Time --------------------------------------------------------------
    //! @c wait, @c play, @c say, @c expression: how long (s). For @c wait,
    //! with @ref duration_max, a time drawn in [duration, duration_max].
    Seconds duration{ 0.0 };
    //! Upper bound of a drawn time; 0: not drawn.
    Seconds duration_max{ 0.0 };
    //! @c wait_until, @c follow: the condition that ends it (PDDL notation).
    std::string condition;
    //! Gives up after this time (s); 0: never. @c walk_to, @c follow_path,
    //! @c wait_until: the event fails. @c follow: the action ends normally.
    Seconds timeout{ 0.0 };

    // --- Speech, clips, variables -------------------------------------------
    //! @c say: id of the sentence, for @c (said who id); @c set/@c add: the
    //! variable; @c play: the clip role; @c expression: its name.
    std::string name;
    //! @c say: the sentence.
    std::string text;
    //! @c say: the sentences to draw from (@c text: @c { one_of: [...] }),
    //! one at each run of the action, by the random stream of the event;
    //! empty: @ref text.
    std::vector<std::string> texts;
    //! @c say: whom it speaks to (for the report; it turns to them).
    std::string to;
    //! @c say: what the sentence tells, a value per slot (@c tells:).
    std::map<std::string, std::string, std::less<>> tells;
    //! @c say: the slots it asks for (@c asks:).
    std::vector<std::string> asks;
    //! @c set/@c add: the value; @c expression: the weight in [0, 1];
    //! @c show: 1 or 0.
    double value = 0.0;
    //! @c teleport: where, in the world frame (yaw used).
    Pose pose{ Vector3::ZERO, Quaternion{} };
    //! @c start / @c stop: the events.
    std::vector<std::string> events;
    //! @c choose, @c parallel, @c race: the branches.
    std::vector<StoryBranch> branches;

    // --- Custom ------------------------------------------------------------
    //! The keyword of a custom action (@c jam).
    std::string keyword;
    //! What the file wrote under the keyword, read by the scenario logic.
    ConfigNode options;
};

// ****************************************************************************
//! A list of actions an actor plays when a condition becomes true.
//!
//! An event waits, starts on the rising edge of @ref start (false then true;
//! true at the first step counts), waits @ref delay, then plays its actions
//! one after the other. An actor plays one event at a time: a second one
//! waits for it, or cancels it when @ref interrupt is set.
//!
//! @code{.yaml}
//! - id: greet
//!   actor: visitor
//!   start: (< (distance visitor robot) 2.0)
//!   actions:
//!     - turn_to: robot
//!     - say: { id: hello, text: "Hello, I have a meeting at ten." }
//! @endcode
// ****************************************************************************
struct StoryEvent
{
    //! Unique id; conditions name it: @c (event_done greet).
    std::string id;
    //! Actor that plays it; empty for an event of the world only (set, add,
    //! start, stop, wait, wait_until, choose).
    std::string actor;
    //! Condition that starts it (PDDL notation); empty: at once.
    std::string start;
    //! Events that must be done before it starts.
    std::vector<std::string> after;
    //! Time between the start and the first action (s).
    Seconds delay{ 0.0 };
    //! Times it may run; 0: no limit. It starts again on the next rising
    //! edge of @ref start.
    std::uint32_t repeat = 1U;
    //! Cancels the event the actor plays, instead of waiting for it.
    bool interrupt = false;
    //! Condition that cancels it while it runs; empty: never.
    std::string stop_when;
    //! What it does, in order.
    std::vector<StoryAction> actions;
};

// ****************************************************************************
//! A named point of the floor, where people go: fixed in the world, or
//! attached to an entity (a spot in front of a robot that moves).
// ****************************************************************************
struct StoryPlace
{
    //! Without @ref of: the point in the world frame (m). With it: the point
    //! in the frame of the entity, x forward and y left, turned by the
    //! heading of the entity only.
    Vector3 point{ Vector3::ZERO };
    //! The entity the place follows; empty for a fixed place.
    std::string of;
};

// ----------------------------------------------------------------------------
//! Where a place is now.
//! @param p_place The place.
//! @param p_of Pose of the entity it follows; ignored for a fixed place.
//! @return The point in the world frame, at the height of the place.
// ----------------------------------------------------------------------------
[[nodiscard]] Vector3 placePoint(StoryPlace const& p_place, Pose const& p_of);

// ****************************************************************************
//! What the actors do during a scenario (@c story: of a scenario file).
//! @code
//! robotik::StorySpec story;
//! story.places["desk"] = { .point = robotik::Vector3(1.0, 0.0, 0.0) };
//! story.places["in_front_of_robot"] = { .point = robotik::Vector3(1.2, 0.0, 0.0), .of = "robot" };
//! story.events.push_back({ .id = "arrive", .actor = "visitor",
//!                          .actions = { { .type = robotik::StoryAction::Type::WalkTo,
//!                                         .targets = { { .reference = "desk" } } } } });
//! @endcode
// ****************************************************************************
struct StorySpec
{
    //! Named points of the floor: where people go.
    std::map<std::string, StoryPlace, std::less<>> places;
    //! Story variables and their value at the start: @c (story_var name).
    std::map<std::string, double, std::less<>> variables;
    //! Every event, in file order.
    std::vector<StoryEvent> events;
};

} // namespace robotik
