// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file Story.hpp
/// Plays the story of a scenario: moves the actors of the world (people,
/// vehicles) as the events of the @c story: section say, in simulated time.
///
/// The @ref Mission owns one and steps it with the world, before the
/// scenario logic: the actors are part of what the world does by itself,
/// like the @c simulate side of a scenario logic. No skill commands an
/// actor, and an actor never commands a robot. Conditions read the state
/// of the story with the queries @c (event_done e), @c (said who id),
/// @c (story_var name)... (doc/reference/story-file.md).
///
/// @par Contract
/// - Promises: the same seed gives the same story, step for step; it runs
///   headless (without a view, the actors are points that move).
/// - Expects: built after the scenario logic added its queries and metrics;
///   reset after the cell placed the actors.
/// - Errors: a condition that does not compile, or a keyword no scenario
///   logic added, throws @c std::invalid_argument at construction (the cell
///   turns it into a load error); a timeout fails the event, not the run.
#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Common/Condition.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Mission/Story/StorySpec.hpp"

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

class Mission;
class RoboticCell;
class SceneView;
struct CellDesc;

// ****************************************************************************
/// What one step of an action did.
// ****************************************************************************
enum class StoryOutcome : std::uint8_t
{
    Busy,   ///< Not finished: the event plays it again at the next step.
    Done,   ///< Finished: the next action starts in the same step.
    Failed, ///< Gave up: the event fails, as with a timeout.
};

// ****************************************************************************
/// An action of the story written in C++: a keyword the story file may use
/// as it uses @c walk_to or @c say.
///
/// Why: the built-in actions move and voice people. A conveyor that jams, a
/// door that opens, a part dropped on a belt belong to one project: the
/// plugin of that project adds the keyword, and the core stays agnostic of
/// it. When: in @ref ScenarioLogic::setup, with
/// @ref Mission::addStoryAction. How: at load, @ref check reads the options;
/// at each step of the action, @ref play acts on the world and answers
/// @ref StoryOutcome.
///
/// @code
/// // DualArm: (jam: 3) stops the belt for 3 s.
/// p_mission.addStoryAction({
///     .keyword = "jam",
///     .check = [](robotik::ConfigNode const& p_options) -> robotik::Result<void>
///     { return p_options.asNumber() ? robotik::success() : robotik::failure("jam takes a time (s)"); },
///     .play = [this](robotik::CustomStoryAction::Step const& p_step)
///     {
///         m_conveyor.jam(p_step.elapsed < robotik::Seconds(*p_step.options.asNumber()));
///         return m_conveyor.jammed() ? robotik::StoryOutcome::Busy : robotik::StoryOutcome::Done;
///     } });
/// @endcode
///
/// Guarantees: @ref play sees the cell as the @c simulate side of a scenario
/// logic does (the truth, the entities, the physics): what the world does by
/// itself, never a skill nor a belief. Limits: the keyword cannot be one of
/// @ref STORY_KEYWORDS; no @c timeout key is read for it (compare
/// @ref Step::elapsed); the action keeps no state of its own between runs
/// but @ref Step::first and @ref Step::elapsed.
// ****************************************************************************
struct CustomStoryAction
{
    // ------------------------------------------------------------------------
    /// What @ref play receives at each step.
    // ------------------------------------------------------------------------
    struct Step
    {
        /// The world: truth, entities, physics.
        RoboticCell& cell;
        /// What the file wrote under the keyword.
        ConfigNode const& options;
        /// The actor of the event; empty for an event of the world.
        std::string const& actor;
        /// Since the action began, this step included.
        Seconds elapsed;
        /// Time of this step.
        Seconds dt;
        /// True at the first step of this run of the action.
        bool first;
    };

    /// The YAML keyword (@c jam).
    std::string keyword;
    /// The event must have an @c actor: (the action moves or voices it).
    bool needs_actor = false;
    /// Checks the options at load; null: any options.
    std::function<Result<void>(ConfigNode const&)> check;
    /// Plays one step.
    std::function<StoryOutcome(Step const&)> play;
};

// ****************************************************************************
/// A sentence said by an actor or a robot: what a microphone would hear.
/// The story keeps them all, in order.
// ****************************************************************************
struct Utterance
{
    /// When it started (simulated s).
    Seconds time{ 0.0 };
    /// Who said it: an entity id.
    std::string speaker;
    /// Id of the sentence, for @c (said speaker id).
    std::string id;
    /// The words.
    std::string text;
    /// Whom it was said to, or empty.
    std::string to;
};

// ****************************************************************************
/// Where an event of the story is.
// ****************************************************************************
enum class EventPhase : std::uint8_t
{
    Waiting,   ///< Its start condition has not become true (or not again).
    Pending,   ///< Started, but its actor plays another event.
    Delaying,  ///< Started, waiting its @c delay.
    Running,   ///< Playing its actions.
    Finished,  ///< Done as many times as @c repeat allows.
};

// ****************************************************************************
/// Plays the events of a story on the actors of the world.
///
/// Why: a scenario of a robot among people needs the people to do the same
/// thing at each run (a test), or a drawn variant of it (an experiment
/// with seeds), without writing C++. When: the scenario has a @c story:
/// section. How: at each step, each event checks its start condition,
/// then plays its current action; a move walks on arcs at the speed of its
/// gait and tells the view which clip to play.
///
/// @code
/// // Mission::step, after the physics:
/// m_story->step(*this, p_dt);
/// // a test:
/// EXPECT_EQ(cell.requireQuery("event_done", { "arrive" }), 1.0);
/// @endcode
///
/// Limits: no path planning (an actor walks straight, through walls and
/// robots); one event per actor at a time (its @c parallel and @c race branches play
/// together, on different channels: body, voice, face).
// ****************************************************************************
class Story
{
public:

    // ------------------------------------------------------------------------
    /// Compiles the conditions of the story.
    /// @param p_spec The story; kept by reference (the cell owns it).
    /// @param p_world The world, for the actors.
    /// @param p_compile Compiles a condition with the vocabulary of the cell.
    /// @param p_custom The actions the scenario logic added; kept by
    ///   reference (the mission owns them).
    /// @throws std::invalid_argument naming the event of a wrong condition,
    ///   of an unknown keyword, or of options @c check refused.
    // ------------------------------------------------------------------------
    Story(StorySpec const& p_spec,
          CellDesc const& p_world,
          std::function<Result<Condition>(std::string_view)> const& p_compile,
          std::vector<CustomStoryAction> const& p_custom);

    // ------------------------------------------------------------------------
    /// Back to the start: events waiting, variables at their first value,
    /// no sentence said. The actors are where the cell placed them.
    /// @param p_cell The cell, already reset.
    /// @param p_view What draws the actors, or null.
    /// @param p_seed Seed of the drawn times and branches.
    // ------------------------------------------------------------------------
    void reset(Mission& p_cell, SceneView* p_view, Seed p_seed);

    // ------------------------------------------------------------------------
    /// Plays one step of every event and moves the actors.
    /// @param p_cell The cell: poses of the targets, conditions.
    /// @param p_view What draws the actors, or null (headless).
    /// @param p_dt Simulated time of the step.
    // ------------------------------------------------------------------------
    void step(Mission& p_cell, SceneView* p_view, Seconds p_dt);

    // ------------------------------------------------------------------------
    /// Adds a sentence said by another speaker than an actor: a robot,
    /// through its @ref Speaker. Events and assertions see it as a sentence
    /// of an actor (@c (said robot hello)), and the log tells it.
    /// @param p_cell The mission, for the clock of the log.
    /// @param p_utterance The sentence; its @c speaker is an entity id.
    // ------------------------------------------------------------------------
    void addUtterance(Mission const& p_cell, Utterance p_utterance);

    /// @return Every sentence said since the reset, in order.
    [[nodiscard]] std::vector<Utterance> const& utterances() const
    {
        return m_utterances;
    }

    /// @return What happened, one line each ("2.40 s arrive: started").
    [[nodiscard]] std::vector<std::string> const& log() const
    {
        return m_log;
    }

    // --- Answers of the queries ---------------------------------------------

    /// @return Phase of an event; throws std::invalid_argument when unknown.
    [[nodiscard]] EventPhase requirePhase(std::string_view p_event) const;
    /// @return Times the event started; throws when unknown.
    [[nodiscard]] std::uint32_t requireStarts(std::string_view p_event) const;
    /// @return Times the event played all its actions; throws when unknown.
    [[nodiscard]] std::uint32_t requireCompletions(std::string_view p_event) const;
    /// @return Times an action of the event passed its timeout.
    [[nodiscard]] std::uint32_t requireFailures(std::string_view p_event) const;
    /// @return Times the event was cancelled (stop_when, stop, interrupt).
    [[nodiscard]] std::uint32_t requireCancellations(std::string_view p_event) const;
    /// @return Value of a story variable; throws when unknown.
    [[nodiscard]] double requireVariable(std::string_view p_name) const;
    /// @return True when @p_speaker said the sentence @p_id.
    [[nodiscard]] bool said(std::string_view p_speaker, std::string_view p_id) const;
    /// @return Speed of an actor now (m/s); throws when it is no actor.
    [[nodiscard]] double requireSpeed(std::string_view p_actor) const;
    /// @return True while an actor is in the world (see the show action).
    [[nodiscard]] bool requireShown(std::string_view p_actor) const;
    /// @return True while an actor speaks.
    [[nodiscard]] bool requireSpeaking(std::string_view p_actor) const;
    /// @return Heading of an actor about Z (rad).
    [[nodiscard]] double requireHeading(std::string_view p_actor) const;
    /// @return True when @p_id names an actor.
    [[nodiscard]] bool isActor(std::string_view p_id) const;
    /// @return True when @p_name is a place of the story.
    [[nodiscard]] bool isPlace(std::string_view p_name) const;
    /// @return Weight of a face expression of an actor, 0 when not shown.
    [[nodiscard]] double expression(std::string_view p_actor, std::string_view p_name) const;
    /// @return Point of a place; throws when unknown.
    [[nodiscard]] Vector3 requirePlace(std::string_view p_name) const;

private:

    /// One level of actions being played (a branch of choose adds one).
    struct Frame
    {
        std::vector<StoryAction> const* actions = nullptr;
        std::size_t next = 0U;
    };

    struct Track;

    /// What the current action of a track keeps between steps.
    struct Progress
    {
        bool begun = false;
        Seconds elapsed{ 0.0 };
        double length = 0.0;      ///< drawn duration of a wait
        std::size_t point = 0U;   ///< next point of follow_path
        std::vector<Track> tracks; ///< branches of a parallel, one each
    };

    /// Actions played one after the other: the event, or a branch of a
    /// parallel. Its frames are empty once it is done.
    struct Track
    {
        std::vector<Frame> frames;
        Progress progress;
    };

    struct EventState
    {
        StoryEvent const* spec = nullptr;
        std::size_t actor = 0U; ///< index in m_actors, or NONE
        std::optional<Condition> start;
        std::optional<Condition> stop_when;
        EventPhase phase = EventPhase::Waiting;
        bool armed = false;        ///< start became true; waits for after/actor
        bool previous = false;     ///< start held at the last step
        bool forced = false;       ///< a start action: no wait for after
        std::uint32_t starts = 0U;
        std::uint32_t completions = 0U;
        std::uint32_t failures = 0U;
        std::uint32_t cancellations = 0U;
        /// Draws of its waits and branches: its own stream, so that an
        /// event added or changed does not change the draws of the others.
        Random random;
        Seconds delay_left{ 0.0 };
        Track track;
    };

    struct ActorState
    {
        std::string id;
        ActorDesc const* spec = nullptr;
        double heading = 0.0;
        double speed = 0.0;      ///< m/s this step
        bool shown = true;
        std::string role;        ///< clip role this step
        bool loop = true;
        std::size_t owner = NONE; ///< event playing it
        Seconds speaking_until{ -1.0 };
        std::string expression;
        double expression_weight = 0.0;
        Seconds expression_until{ -1.0 };
        bool face_set = false;   ///< the view was told the expression
    };

    /// How an event ends, for its counters.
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
    [[nodiscard]] bool holds(Condition const& p_condition, Mission const& p_cell) const;
    [[nodiscard]] Vector3 where(Mission const& p_cell, StoryTarget const& p_target) const;
    [[nodiscard]] Vector3 positionOf(Mission& p_cell, ActorState const& p_actor) const;
    void place(Mission& p_cell, ActorState& p_actor, Vector3 const& p_at) const;
    void fire(Mission& p_cell, EventState& p_event);
    void finish(Mission& p_cell,
                EventState& p_event,
                Ending p_ending,
                std::string const& p_how);
    void advance(Mission& p_cell, EventState& p_event, Seconds p_dt);
    [[nodiscard]] Outcome run(Mission& p_cell,
                              EventState& p_event,
                              Track& p_track,
                              Seconds p_dt,
                              std::string& p_failed);
    [[nodiscard]] Outcome together(Mission& p_cell,
                                   EventState& p_event,
                                   Progress& p_progress,
                                   StoryAction const& p_action,
                                   Seconds p_dt,
                                   std::string& p_failed);
    [[nodiscard]] Outcome play(Mission& p_cell,
                               EventState& p_event,
                               Progress& p_progress,
                               StoryAction const& p_action,
                               Seconds p_dt);
    [[nodiscard]] unsigned channelsOf(StoryAction const& p_action) const;
    [[nodiscard]] unsigned channelsOf(std::vector<StoryAction> const& p_actions) const;
    void checkParallel(StoryAction const& p_action, std::string const& p_where);
    void quiet(std::vector<StoryAction> const& p_actions);
    [[nodiscard]] bool walk(Mission& p_cell,
                            ActorState& p_actor,
                            Vector3 const& p_goal,
                            double p_stop,
                            double p_speed,
                            Seconds p_dt) const;
    bool turn(ActorState& p_actor, double p_heading, Seconds p_dt) const;
    void show(Mission& p_cell, SceneView* p_view);
    void note(Mission const& p_cell, std::string const& p_line);

    StorySpec const& m_spec;
    std::vector<EventState> m_events;
    std::vector<ActorState> m_actors;
    std::map<std::string, double, std::less<>> m_variables;
    std::vector<Utterance> m_utterances;
    std::vector<std::string> m_log;
    /// Conditions of wait_until and follow, compiled once.
    std::map<StoryAction const*, Condition> m_waits;
    /// What plays each custom action.
    std::map<StoryAction const*, CustomStoryAction const*> m_custom;
    /// Says that do not turn to whom they speak: a branch beside them moves
    /// the body.
    std::set<StoryAction const*> m_quiet;
    /// Metrics of this step, for the conditions.
    Metrics m_metrics;
    /// Time of the cell this step.
    Seconds m_now{ 0.0 };
    /// What draws the actors this step, or null.
    SceneView* m_view = nullptr;
};

} // namespace robotik
