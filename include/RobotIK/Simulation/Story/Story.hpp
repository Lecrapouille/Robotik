// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Story.hpp
//! Plays the events of a story in simulation time. Events can move people, make
//! them speak or change the surrounding world.
//!
//! The @ref SimulatedMission owns one and steps it with the world, before the
//! scenario logic; another program plays one on its own @ref StoryWorld
//! (a bridge to another simulator). The actors are part of what the world
//! does by itself, like the @c simulate side of a scenario logic. No skill
//! commands an actor, and an actor never commands a robot. Conditions read
//! the state of the story with the queries @c (event_done e),
//! @c (said who id), @c (story_var name)... (doc/reference/07-story-file.md).
//!
//! @par Contract
//! - Promises: the same seed gives the same story, step for step; it runs
//!   headless (without a view, the actors are points that move); it reads
//!   and moves the world only through its @ref StoryWorld.
//! - Expects: built after the scenario logic added its queries and metrics;
//!   reset after the world placed the actors.
//! - Errors: a condition that does not compile, or a keyword no scenario
//!   logic added, throws @c std::invalid_argument at construction (the cell
//!   turns it into a load error); a timeout fails the event, not the run.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Condition.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Simulation/Story/StorySpec.hpp"
#include "RobotIK/Simulation/Story/StoryWorld.hpp"

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotik
{

struct CellDesc;

// ****************************************************************************
//! What one step of an action did.
// ****************************************************************************
enum class StoryOutcome : std::uint8_t
{
    Busy,   //!< Not finished: the event plays it again at the next step.
    Done,   //!< Finished: the next action starts in the same step.
    Failed, //!< Gave up: the event fails, as with a timeout.
};

// ****************************************************************************
//! An action of the story written in C++: a keyword the story file may use
//! as it uses @c walk_to or @c say.
//!
//! Built-in story actions move people and make them speak. A plugin can add
//! project actions, such as opening a door or jamming a conveyor. Register them
//! in @ref ScenarioLogic::setup with @ref SimulatedMission::addStoryAction. @ref check
//! validates the settings when they load. @ref play changes the world at each
//! update and returns a @ref StoryOutcome.
//!
//! @code
//! // DualArm: (jam: 3) stops the belt for 3 s.
//! p_mission.addStoryAction({
//!     .keyword = "jam",
//!     .check = [](robotik::ConfigNode const& p_options) -> robotik::Result<void>
//!     { return p_options.asNumber() ? robotik::success() : robotik::failure("jam takes a time (s)"); },
//!     .play = [this](robotik::CustomStoryAction::Step const& p_step)
//!     {
//!         m_conveyor.jam(p_step.elapsed < robotik::Seconds(*p_step.options.asNumber()));
//!         return m_conveyor.jammed() ? robotik::StoryOutcome::Busy : robotik::StoryOutcome::Done;
//!     } });
//! @endcode
//!
//! Guarantees: @ref play sees the world of the story (@ref StoryWorld): what
//! the world does by itself, never a skill nor a belief. An action that
//! needs more of a @ref SimulatedMission (its cell, its physics) keeps it from
//! @ref ScenarioLogic::setup. Limits: the keyword cannot be one of
//! @ref STORY_KEYWORDS; no @c timeout key is read for it (compare
//! @ref Step::elapsed); the action keeps no state of its own between runs
//! but @ref Step::first and @ref Step::elapsed.
// ****************************************************************************
struct CustomStoryAction
{
    // ------------------------------------------------------------------------
    //! What @ref play receives at each step.
    // ------------------------------------------------------------------------
    struct Step
    {
        //! The world of the story: time, poses, actors.
        StoryWorld& world;
        //! What the file wrote under the keyword.
        ConfigNode const& options;
        //! The actor of the event; empty for an event of the world.
        std::string const& actor;
        //! Since the action began, this step included.
        Seconds elapsed;
        //! Time of this step.
        Seconds dt;
        //! True at the first step of this run of the action.
        bool first;
    };

    //! The YAML keyword (@c jam).
    std::string keyword{};
    //! The event must have an @c actor: (the action moves or voices it).
    bool needs_actor = false;
    //! Checks the options at load; null: any options.
    std::function<Result<void>(ConfigNode const&)> check{};
    //! Plays one step.
    std::function<StoryOutcome(Step const&)> play{};
};

//! Who says the sentences of @c dialog.user: a person without a body, heard
//! by the robot that talks at any distance (@c (said user user_1)).
inline constexpr std::string_view USER_SPEAKER = "user";

// ****************************************************************************
//! A sentence said by an actor or a robot: what a microphone would hear.
//! The story keeps them all, in order.
// ****************************************************************************
struct Utterance
{
    //! When it started (simulated s).
    Seconds time{ 0.0 };
    //! Who said it: an entity id.
    std::string speaker;
    //! Id of the sentence, for @c (said speaker id).
    std::string id;
    //! The words.
    std::string text;
    //! Whom it was said to, or empty.
    std::string to;
    //! What the sentence tells: a value per slot (@c name: Alice Dupont).
    //! An assertion reads it with @c (told who slot); a microphone gives it
    //! to the robot when the hearing is @c meaning.
    std::map<std::string, std::string, std::less<>> tells;
    //! The slots the sentence asks for (@c (asked who slot)).
    std::vector<std::string> asks;
};

// ****************************************************************************
//! Where an event of the story is.
// ****************************************************************************
enum class EventPhase : std::uint8_t
{
    Waiting,  //!< Its start condition has not become true (or not again).
    Pending,  //!< Started, but its actor plays another event.
    Delaying, //!< Started, waiting its @c delay.
    Running,  //!< Playing its actions.
    Finished, //!< Done as many times as @c repeat allows.
};

// ****************************************************************************
//! Plays the events of a story on the actors of the world.
//!
//! A story lets a scenario repeat the same people movements without new C++
//! code. A seed can select a repeatable variation for an experiment. A @c story
//! section enables it. Each event checks its start condition, then advances its
//! current action. People move along arcs at their chosen walking or running
//! speed. The story tells the view which animation to show.
//!
//! @code
//! // SimulatedMission::step, after the physics, with the world of the mission:
//! m_story->step(world, p_dt);
//! // a test:
//! EXPECT_EQ(cell.requireQuery("event_done", { "arrive" }), 1.0);
//! @endcode
//!
//! Limits: no path planning (an actor walks straight, through walls and
//! robots); one event per actor at a time (its @c parallel and @c race branches play
//! together, on different channels: body, voice, face).
// ****************************************************************************
class Story
{
public:

    // ------------------------------------------------------------------------
    //! Compiles the conditions of the story.
    //! @param p_spec The story; kept by reference (the cell owns it).
    //! @param p_desc The description of the world, for the actors.
    //! @param p_compile Compiles a condition with the vocabulary of the cell.
    //! @param p_custom The actions the scenario logic added; kept by
    //!   reference (the mission owns them).
    //! @throws std::invalid_argument naming the event of a wrong condition,
    //!   of an unknown keyword, or of options @c check refused.
    // ------------------------------------------------------------------------
    Story(StorySpec const& p_spec,
          CellDesc const& p_desc,
          std::function<Result<Condition>(std::string_view)> const& p_compile,
          std::vector<CustomStoryAction> const& p_custom);

    // ------------------------------------------------------------------------
    //! Back to the start: events waiting, variables at their first value,
    //! no sentence said. The actors are where the world placed them.
    //! @param p_world The world, already reset.
    //! @param p_seed Seed of the drawn times and branches.
    // ------------------------------------------------------------------------
    void reset(StoryWorld& p_world, Seed p_seed);

    // ------------------------------------------------------------------------
    //! Plays one step of every event and moves the actors.
    //!
    //! A step is one instant, so that the order of the events in the file
    //! does not change the run. Every condition of the step (start,
    //! stop_when, wait_until, follow until) and every query sees the story
    //! as it was at the end of the previous step: the starts are decided
    //! first, then the conflicts on an actor are settled (an event with
    //! interrupt first, then the order of the file; one event takes an
    //! actor per step), then the actions play. What an action changes (an
    //! event done, a variable, a sentence, a pose, a stop of another event)
    //! is seen at the next step.
    //! @param p_world The world: time, values of the conditions, poses of
    //!   the targets; what moves and shows the actors.
    //! @param p_dt Time of the step.
    // ------------------------------------------------------------------------
    void step(StoryWorld& p_world, Seconds p_dt);

    // ------------------------------------------------------------------------
    //! Adds a sentence said by another speaker than an actor: a robot,
    //! through its @ref Speaker. Events and assertions see it as a sentence
    //! of an actor (@c (said robot hello)), and the log tells it at the
    //! time of the sentence.
    //! @param p_utterance The sentence; its @c speaker is an entity id.
    // ------------------------------------------------------------------------
    void addUtterance(Utterance p_utterance);

    //! @return Every sentence said since the reset, in order.
    [[nodiscard]] std::vector<Utterance> const& utterances() const
    {
        return m_utterances;
    }

    //! @return What happened, one line each ("2.40 s arrive: started").
    [[nodiscard]] std::vector<std::string> const& log() const
    {
        return m_log;
    }

    // --- Answers of the queries ---------------------------------------------

    //! @return Phase of an event; throws std::invalid_argument when unknown.
    [[nodiscard]] EventPhase requirePhase(std::string_view p_event) const;
    //! @return Times the event started; throws when unknown.
    [[nodiscard]] std::uint32_t requireStarts(std::string_view p_event) const;
    //! @return Times the event played all its actions; throws when unknown.
    [[nodiscard]] std::uint32_t
    requireCompletions(std::string_view p_event) const;
    //! @return Times an action of the event passed its timeout.
    [[nodiscard]] std::uint32_t requireFailures(std::string_view p_event) const;
    //! @return Times the event was cancelled (stop_when, stop, interrupt).
    [[nodiscard]] std::uint32_t
    requireCancellations(std::string_view p_event) const;
    //! @return Value of a story variable; throws when unknown.
    [[nodiscard]] double requireVariable(std::string_view p_name) const;
    //! @return True when @p_speaker said the sentence @p_id.
    [[nodiscard]] bool said(std::string_view p_speaker,
                            std::string_view p_id) const;
    //! @return True when @p_speaker said a sentence that tells @p_slot.
    [[nodiscard]] bool told(std::string_view p_speaker,
                            std::string_view p_slot) const;
    //! @return True when @p_speaker said a sentence that asks for @p_slot.
    [[nodiscard]] bool asked(std::string_view p_speaker,
                             std::string_view p_slot) const;
    //! @return Speed of an actor now (m/s); throws when it is no actor.
    [[nodiscard]] LinearVelocity requireSpeed(std::string_view p_actor) const;
    //! @return True while an actor is in the world (see the show action).
    [[nodiscard]] bool requireShown(std::string_view p_actor) const;
    //! @return True while an actor speaks.
    [[nodiscard]] bool requireSpeaking(std::string_view p_actor) const;
    //! @return Heading of an actor about Z (rad).
    [[nodiscard]] Radians requireHeading(std::string_view p_actor) const;
    //! @return True when @p_id names an actor.
    [[nodiscard]] bool isActor(std::string_view p_id) const;
    //! @return True when @p_name is a place of the story.
    [[nodiscard]] bool isPlace(std::string_view p_name) const;
    //! @return Weight of a face expression of an actor, 0 when not shown.
    [[nodiscard]] double expression(std::string_view p_actor,
                                    std::string_view p_name) const;
    //! @return Point of a place now (a place may follow an entity of
    //!   @p_world); throws when unknown.
    [[nodiscard]] Vector3 requirePlace(StoryWorld const& p_world,
                                       std::string_view p_name) const;

private:

    //! One level of actions being played (a branch of choose adds one).
    struct Frame
    {
        std::vector<StoryAction> const* actions = nullptr;
        std::size_t next = 0U;
    };

    struct Track;

    //! What the current action of a track keeps between steps.
    struct Progress
    {
        bool begun = false;
        Seconds elapsed{ 0.0 };
        Seconds length{ 0.0 };     //!< drawn duration of a wait
        std::size_t point = 0U;    //!< next point of follow_path
        std::vector<Track> tracks; //!< branches of a parallel, one each
    };

    //! Actions played one after the other: the event, or a branch of a
    //! parallel. Its frames are empty once it is done.
    struct Track
    {
        std::vector<Frame> frames;
        Progress progress;
    };

    struct EventState
    {
        StoryEvent const* spec = nullptr;
        std::size_t actor = 0U; //!< index in m_actors, or NONE
        std::optional<Condition> start;
        std::optional<Condition> stop_when;
        EventPhase phase = EventPhase::Waiting;
        bool armed = false;    //!< start became true; waits for after/actor
        bool previous = false; //!< start held at the last step
        bool forced = false;   //!< a start action: no wait for after
        std::uint32_t starts = 0U;
        std::uint32_t completions = 0U;
        std::uint32_t failures = 0U;
        std::uint32_t cancellations = 0U;
        //! Draws of its waits and branches: its own stream, so that an
        //! event added or changed does not change the draws of the others.
        Random random;
        Seconds delay_left{ 0.0 };
        Track track;
    };

    //! What the queries see of an event during a step.
    struct EventView
    {
        EventPhase phase = EventPhase::Waiting;
        std::uint32_t starts = 0U;
        std::uint32_t completions = 0U;
        std::uint32_t failures = 0U;
        std::uint32_t cancellations = 0U;
    };

    struct ActorState
    {
        std::string id;
        ActorDesc const* spec = nullptr;
        Radians heading{ 0.0 };
        LinearVelocity speed{ 0.0 }; //!< m/s this step
        bool shown = true;
        std::string role; //!< clip role this step
        bool loop = true;
        std::size_t owner = NONE; //!< event playing it
        Seconds speaking_until{ -1.0 };
        std::string expression;
        double expression_weight = 0.0;
        Seconds expression_until{ -1.0 };
        bool face_set = false; //!< the view was told the expression
        //! Where it goes this step; written to the world at the end of the
        //! step, so that the other events read the poses of the instant.
        std::optional<Vector3> moved;
        bool taken = false; //!< an event took it in this step
    };

    //! What the queries see of an actor during a step.
    struct ActorView
    {
        LinearVelocity speed{ 0.0 };
        bool shown = true;
        bool speaking = false;
        Radians heading{ 0.0 };
        std::string expression;
        double expression_weight = 0.0;
    };

    //! How an event ends, for its counters.
    enum class Ending : std::uint8_t
    {
        Done,
        Failed,
        Cancelled
    };

    using Outcome = StoryOutcome;

    static constexpr std::size_t NONE = static_cast<std::size_t>(-1);

    void bindCustom(StoryAction const& p_action,
                    StoryEvent const& p_event,
                    std::vector<CustomStoryAction> const& p_custom,
                    std::string const& p_where);
    [[nodiscard]] std::size_t eventIndex(std::string_view p_event) const;
    [[nodiscard]] std::size_t actorIndex(std::string_view p_actor) const;
    [[nodiscard]] bool holds(Condition const& p_condition) const;
    [[nodiscard]] Vector3 where(StoryWorld const& p_world,
                                StoryTarget const& p_target) const;
    [[nodiscard]] Vector3 placeOf(StoryWorld const& p_world,
                                  StoryPlace const& p_place) const;
    [[nodiscard]] Vector3 positionOf(StoryWorld const& p_world,
                                     ActorState const& p_actor) const;
    void
    place(StoryWorld& p_world, ActorState& p_actor, Vector3 const& p_at) const;
    [[nodiscard]] std::size_t indexOf(EventState const& p_event) const;
    [[nodiscard]] EventView viewOf(std::size_t p_event) const;
    [[nodiscard]] ActorView viewOf(ActorState const& p_actor) const;
    void freeze();
    void take(EventState& p_event);
    void fire(EventState& p_event);
    void finish(EventState& p_event, Ending p_ending, std::string const& p_how);
    void advance(StoryWorld& p_world, EventState& p_event, Seconds p_dt);
    [[nodiscard]] Outcome run(StoryWorld& p_world,
                              EventState& p_event,
                              Track& p_track,
                              Seconds p_dt,
                              std::string& p_failed);
    [[nodiscard]] Outcome together(StoryWorld& p_world,
                                   EventState& p_event,
                                   Progress& p_progress,
                                   StoryAction const& p_action,
                                   Seconds p_dt,
                                   std::string& p_failed);
    [[nodiscard]] Outcome play(StoryWorld& p_world,
                               EventState& p_event,
                               Progress& p_progress,
                               StoryAction const& p_action,
                               Seconds p_dt);
    //! One step of one action (Story.cpp).
    struct Turn;
    [[nodiscard]] Outcome playWalkTo(Turn const& p_turn);
    [[nodiscard]] Outcome playFollowPath(Turn const& p_turn);
    [[nodiscard]] Outcome playFollow(Turn const& p_turn);
    [[nodiscard]] Outcome playTurnTo(Turn const& p_turn);
    [[nodiscard]] Outcome playWait(Turn const& p_turn);
    [[nodiscard]] Outcome playSay(Turn const& p_turn);
    //! What a view shows of an actor: a clip, a face, where and if it is there.
    [[nodiscard]] Outcome playLook(Turn const& p_turn);
    [[nodiscard]] Outcome playCustom(Turn const& p_turn);
    //! Chooses the sentence of a @c say and says it.
    void say(Turn const& p_turn);
    //! Walks at the pace of the action.
    //! @return True once there.
    [[nodiscard]] bool
    go(Turn const& p_turn, Vector3 const& p_goal, Length p_stop);
    //! Turns towards a point, without moving.
    void face(Turn const& p_turn, Vector3 const& p_goal);
    void startEvents(StoryAction const& p_action);
    void stopEvents(EventState& p_event, StoryAction const& p_action);
    [[nodiscard]] unsigned channelsOf(StoryAction const& p_action) const;
    [[nodiscard]] unsigned
    channelsOf(std::vector<StoryAction> const& p_actions) const;
    void checkParallel(StoryAction const& p_action, std::string const& p_where);
    void quiet(std::vector<StoryAction> const& p_actions);
    [[nodiscard]] bool walk(StoryWorld& p_world,
                            ActorState& p_actor,
                            Vector3 const& p_goal,
                            Length p_stop,
                            LinearVelocity p_speed,
                            Seconds p_dt) const;
    bool turn(ActorState& p_actor, Radians p_heading, Seconds p_dt) const;
    void show(StoryWorld& p_world);
    void note(Seconds p_time, std::string const& p_line);

    StorySpec const& m_spec;
    std::vector<EventState> m_events;
    std::vector<ActorState> m_actors;
    std::map<std::string, double, std::less<>> m_variables;
    std::vector<Utterance> m_utterances;
    std::vector<std::string> m_log;
    //! Conditions of wait_until and follow, compiled once.
    std::map<StoryAction const*, Condition> m_waits;
    //! What plays each custom action.
    std::map<StoryAction const*, CustomStoryAction const*> m_custom;
    //! Says that do not turn to whom they speak: a branch beside them moves
    //! the body.
    std::set<StoryAction const*> m_quiet;
    //! Metrics of this step, for the conditions.
    Metrics m_metrics;
    //! Time of the world this step.
    Seconds m_now{ 0.0 };
    //! True during step: the queries read the views below.
    bool m_frozen = false;
    //! The story at the end of the previous step, read by the queries.
    std::vector<EventView> m_seen_events;
    std::vector<ActorView> m_seen_actors;
    std::map<std::string, double, std::less<>> m_seen_variables;
    std::size_t m_seen_utterances = 0U;
    //! Events to start in this step, in the order they take their actor.
    std::vector<std::size_t> m_starting;
    //! Events that a stop action of another event cancels at the end of
    //! the step.
    std::vector<std::pair<std::size_t, std::size_t>> m_stops;
};

} // namespace robotik
