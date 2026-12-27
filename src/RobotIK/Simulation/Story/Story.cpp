// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Story/Story.hpp"

#include "RobotIK/Simulation/Cell/CellDesc.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <numbers>
#include <ranges>
#include <sstream>
#include <stdexcept>

namespace robotik
{

//! The slowest an actor goes while it turns, as a part of its speed: never
//! zero, or the legs stop and the body slides round.
static constexpr double SLOWEST = 0.45;
//! Close enough to a point of a path (m).
static constexpr double PATH_TOLERANCE = 0.15;
//! Where walk_to stops near a place or a point (m), without a distance.
static constexpr double PLACE_STOP = 0.1;
//! A follower beside its target walks again when this far from its spot (m).
static constexpr double BESIDE_MARGIN_M = 0.3;
//! A follower behind its target walks again when this much farther than its
//! distance (m).
static constexpr double FOLLOW_MARGIN_M = 0.25;
//! Where walk_to stops near an entity (m), without a distance: a polite
//! distance from a person or a robot.
static constexpr double ENTITY_STOP = 0.8;
//! Facing a heading, within this angle (rad).
static constexpr double FACING = 0.03;
//! Words said in one second, for a say without a duration.
static constexpr double WORDS_PER_SECOND = 2.5;
//! A play without a duration lasts this long (s).
static constexpr double PLAY_LENGTH = 2.0;
//! Most actions one event may end in one step: a story of instant actions
//! that loops cannot hang the run.
static constexpr int MOST_ACTIONS_PER_STEP = 64;

// -----------------------------------------------------------------------------
//! An angle in [-pi, pi].
static double wrap(double p_angle)
{
    return std::remainder(p_angle, 2.0 * std::numbers::pi);
}

// -----------------------------------------------------------------------------
//! Horizontal distance between two points.
//! Heading (rad) of a rotation about the vertical.
static double yawOf(Quaternion const& p_rotation)
{
    return std::atan2(
        2.0 * (p_rotation.w * p_rotation.z + p_rotation.x * p_rotation.y),
        1.0 -
            2.0 * (p_rotation.y * p_rotation.y + p_rotation.z * p_rotation.z));
}

// -----------------------------------------------------------------------------
static double flat(Vector3 const& p_a, Vector3 const& p_b)
{
    return std::hypot(p_b.x - p_a.x, p_b.y - p_a.y);
}

// -----------------------------------------------------------------------------
//! Number of words of a sentence.
static std::size_t words(std::string const& p_text)
{
    std::istringstream stream(p_text);
    return static_cast<std::size_t>(
        std::distance(std::istream_iterator<std::string>(stream),
                      std::istream_iterator<std::string>()));
}

// ----------------------------------------------------------------------------
//! The keywords a story may use: the built-in ones, then the custom ones.
static std::string knownKeywords(std::vector<CustomStoryAction> const& p_custom)
{
    std::string known;
    for (std::string_view const keyword : STORY_KEYWORDS)
    {
        known += (known.empty() ? "" : ", ") + std::string(keyword);
    }
    for (CustomStoryAction const& custom : p_custom)
    {
        known += ", " + custom.keyword;
    }
    return known;
}

// -----------------------------------------------------------------------------
Story::Story(
    StorySpec const& p_spec,
    CellDesc const& p_desc,
    std::function<Result<Condition>(std::string_view)> const& p_compile,
    std::vector<CustomStoryAction> const& p_custom)
    : m_spec(p_spec)
{
    for (EntityDesc const& entity : p_desc.entities)
    {
        if (entity.type == EntityDesc::Type::Actor)
        {
            ActorState& actor = m_actors.emplace_back();
            actor.id = entity.id;
            actor.spec = &entity.actor;
        }
    }
    auto compile = [&](std::string const& p_text, std::string const& p_where)
    {
        Result<Condition> condition = p_compile(p_text);
        if (!condition)
        {
            throw std::invalid_argument(p_where + ": " + condition.error());
        }
        return std::move(condition).value();
    };
    for (StoryEvent const& spec : m_spec.events)
    {
        EventState& event = m_events.emplace_back();
        event.spec = &spec;
        event.actor = spec.actor.empty() ? NONE : actorIndex(spec.actor);
        std::string const where = "story, event '" + spec.id + "'";
        if (!spec.start.empty())
        {
            event.start = compile(spec.start, where + ", start");
        }
        if (!spec.stop_when.empty())
        {
            event.stop_when = compile(spec.stop_when, where + ", stop_when");
        }
        // Conditions of the actions, and of the actions of their branches.
        std::vector<StoryAction const*> actions;
        for (StoryAction const& action : spec.actions)
        {
            actions.push_back(&action);
        }
        for (std::size_t i = 0; i < actions.size(); ++i)
        {
            for (StoryBranch const& branch : actions[i]->branches)
            {
                for (StoryAction const& inner : branch.actions)
                {
                    actions.push_back(&inner);
                }
            }
            if (!actions[i]->condition.empty())
            {
                m_waits.emplace(actions[i],
                                compile(actions[i]->condition,
                                        where + ", " + actions[i]->where));
            }
            if (actions[i]->type == StoryAction::Type::Custom)
            {
                bindCustom(*actions[i],
                           spec,
                           p_custom,
                           where + ", " + actions[i]->where);
            }
        }
        // After the custom actions are bound: they tell their channels.
        for (StoryAction const* action : actions)
        {
            if (action->type == StoryAction::Type::Parallel ||
                action->type == StoryAction::Type::Race)
            {
                checkParallel(*action, where + ", " + action->where);
            }
        }
    }
}

// ----------------------------------------------------------------------------
//! What an action of an actor uses: two branches of a parallel cannot use
//! the same channel.
enum Channel : unsigned
{
    BODY = 1U,  //!< moves, turns, clips, teleport, show
    VOICE = 2U, //!< say
    FACE = 4U,  //!< expression
};

// -----------------------------------------------------------------------------
//! The channels named in a message.
static std::string channelNames(unsigned p_channels)
{
    std::string names;
    for (auto const& [channel, name] : { std::pair{ BODY, "body" },
                                         std::pair{ VOICE, "voice" },
                                         std::pair{ FACE, "face" } })
    {
        if ((p_channels & channel) != 0U)
        {
            names += (names.empty() ? "" : ", ") + std::string(name);
        }
    }
    return names;
}

// -----------------------------------------------------------------------------
unsigned Story::channelsOf(StoryAction const& p_action) const
{
    using Type = StoryAction::Type;
    switch (p_action.type)
    {
        case Type::WalkTo:
        case Type::FollowPath:
        case Type::Follow:
        case Type::TurnTo:
        case Type::Play:
        case Type::Teleport:
        case Type::Show:
            return BODY;
        case Type::Say:
            return VOICE;
        case Type::Expression:
            return FACE;
        case Type::Choose:
        case Type::Parallel:
        case Type::Race:
        {
            unsigned channels = 0U;
            for (StoryBranch const& branch : p_action.branches)
            {
                channels |= channelsOf(branch.actions);
            }
            return channels;
        }
        case Type::Custom:
            return m_custom.at(&p_action)->needs_actor ? BODY : 0U;
        case Type::Wait:
        case Type::WaitUntil:
        case Type::Set:
        case Type::Add:
        case Type::Start:
        case Type::Stop:
            break;
    }
    return 0U;
}

// -----------------------------------------------------------------------------
unsigned Story::channelsOf(std::vector<StoryAction> const& p_actions) const
{
    unsigned channels = 0U;
    for (StoryAction const& action : p_actions)
    {
        channels |= channelsOf(action);
    }
    return channels;
}

// -----------------------------------------------------------------------------
void Story::checkParallel(StoryAction const& p_action,
                          std::string const& p_where)
{
    std::vector<unsigned> channels;
    for (StoryBranch const& branch : p_action.branches)
    {
        channels.push_back(channelsOf(branch.actions));
    }
    for (std::size_t a = 0; a < channels.size(); ++a)
    {
        unsigned beside = 0U;
        for (std::size_t b = 0; b < channels.size(); ++b)
        {
            if (b == a)
            {
                continue;
            }
            if (b > a && (channels[a] & channels[b]) != 0U)
            {
                throw std::invalid_argument(
                    p_where + ": branches " + std::to_string(a + 1U) + " and " +
                    std::to_string(b + 1U) + " both use the " +
                    channelNames(channels[a] & channels[b]) + " of the actor");
            }
            beside |= channels[b];
        }
        if ((beside & BODY) != 0U)
        {
            quiet(p_action.branches[a].actions);
        }
    }
}

// -----------------------------------------------------------------------------
void Story::quiet(std::vector<StoryAction> const& p_actions)
{
    for (StoryAction const& action : p_actions)
    {
        if (action.type == StoryAction::Type::Say)
        {
            m_quiet.insert(&action);
        }
        for (StoryBranch const& branch : action.branches)
        {
            quiet(branch.actions);
        }
    }
}

// ----------------------------------------------------------------------------
void Story::bindCustom(StoryAction const& p_action,
                       StoryEvent const& p_event,
                       std::vector<CustomStoryAction> const& p_custom,
                       std::string const& p_where)
{
    auto const found = std::ranges::find(
        p_custom, p_action.keyword, &CustomStoryAction::keyword);
    if (found == p_custom.end())
    {
        throw std::invalid_argument(
            p_where + ": unknown action '" + p_action.keyword +
            "' (known: " + knownKeywords(p_custom) + ")");
    }
    if (found->needs_actor && p_event.actor.empty())
    {
        throw std::invalid_argument(
            p_where + ": this action needs the 'actor:' of the event");
    }
    if (found->check)
    {
        if (Result<void> const checked = found->check(p_action.options);
            !checked)
        {
            throw std::invalid_argument(p_where + ": " + checked.error());
        }
    }
    m_custom.emplace(&p_action, &*found);
}

// ----------------------------------------------------------------------------
void Story::reset(StoryWorld& p_world, Seed p_seed)
{
    m_variables.clear();
    for (auto const& [name, value] : m_spec.variables)
    {
        m_variables[name] = value;
    }
    m_utterances.clear();
    m_log.clear();
    m_now = p_world.getTime();
    m_frozen = false;
    m_stops.clear();
    for (EventState& event : m_events)
    {
        event.phase = EventPhase::Waiting;
        // An event without a start condition starts at once.
        event.armed = !event.start.has_value();
        event.previous = false;
        event.starts = 0U;
        event.completions = 0U;
        event.failures = 0U;
        event.cancellations = 0U;
        event.random = Random(p_seed.derive("story").derive(event.spec->id));
        event.delay_left = Seconds(0.0);
        event.track = {};
    }
    for (ActorState& actor : m_actors)
    {
        actor.heading = yaw(p_world.requirePose(actor.id).rotation);
        actor.speed = LinearVelocity(0.0);
        actor.shown = true;
        actor.role.clear();
        actor.loop = true;
        actor.owner = NONE;
        actor.moved.reset();
        actor.taken = false;
        actor.speaking_until = Seconds(-1.0);
        actor.expression.clear();
        actor.expression_weight = 0.0;
        actor.expression_until = Seconds(-1.0);
        actor.face_set = false;
        p_world.setShown(actor.id, true);
        p_world.showSpeech(actor.id, {}, Length(0.0));
    }
    show(p_world);
}

// ----------------------------------------------------------------------------
void Story::addUtterance(Utterance p_utterance)
{
    note(p_utterance.time,
         p_utterance.speaker + " says '" + p_utterance.text + "'" +
             (p_utterance.to.empty() ? "" : " to " + p_utterance.to));
    m_utterances.push_back(std::move(p_utterance));
}

// -----------------------------------------------------------------------------
void Story::note(Seconds p_time, std::string const& p_line)
{
    char time[32];
    std::snprintf(time, sizeof(time), "%.2f s ", p_time.value());
    m_log.push_back(time + p_line);
}

// ----------------------------------------------------------------------------
std::size_t Story::eventIndex(std::string_view p_event) const
{
    for (std::size_t i = 0; i < m_events.size(); ++i)
    {
        if (m_events[i].spec->id == p_event)
        {
            return i;
        }
    }
    throw std::invalid_argument("the story has no event '" +
                                std::string(p_event) + "'");
}

// -----------------------------------------------------------------------------
std::size_t Story::actorIndex(std::string_view p_actor) const
{
    for (std::size_t i = 0; i < m_actors.size(); ++i)
    {
        if (m_actors[i].id == p_actor)
        {
            return i;
        }
    }
    throw std::invalid_argument("'" + std::string(p_actor) +
                                "' is no actor of the world");
}

// -----------------------------------------------------------------------------
bool Story::holds(Condition const& p_condition) const
{
    return evaluate(p_condition, m_metrics).holds;
}

// -----------------------------------------------------------------------------
Vector3 Story::where(StoryWorld const& p_world,
                     StoryTarget const& p_target) const
{
    if (p_target.point)
    {
        return *p_target.point;
    }
    if (auto const place = m_spec.places.find(p_target.reference);
        place != m_spec.places.end())
    {
        return placeOf(p_world, place->second);
    }
    return p_world.requirePose(p_target.reference).position;
}

// -----------------------------------------------------------------------------
Vector3 Story::positionOf(StoryWorld const& p_world,
                          ActorState const& p_actor) const
{
    // Its own move of this step, else where the world has it.
    return p_actor.moved ? *p_actor.moved
                         : p_world.requirePose(p_actor.id).position;
}

// -----------------------------------------------------------------------------
void Story::place(StoryWorld& p_world,
                  ActorState& p_actor,
                  Vector3 const& p_at) const
{
    // Written to the world at the end of the step (Story::step).
    static_cast<void>(p_world);
    p_actor.moved = p_at;
}

// ----------------------------------------------------------------------------
bool Story::turn(ActorState& p_actor, Radians p_heading, Seconds p_dt) const
{
    double const error = wrap((p_heading - p_actor.heading).value());
    double const step = (p_actor.spec->turn_rate * p_dt).value();
    p_actor.heading =
        Radians(wrap(p_actor.heading.value() + std::clamp(error, -step, step)));
    return std::abs(error) <= std::max(FACING, step);
}

// -----------------------------------------------------------------------------
bool Story::walk(StoryWorld& p_world,
                 ActorState& p_actor,
                 Vector3 const& p_goal,
                 Length p_stop,
                 LinearVelocity p_speed,
                 Seconds p_dt) const
{
    Vector3 here = positionOf(p_world, p_actor);
    double const distance = flat(here, p_goal);
    if (distance <= p_stop.value() + 1e-6)
    {
        return true;
    }
    ActorDesc const& spec = *p_actor.spec;
    double const wanted = std::atan2(p_goal.y - here.y, p_goal.x - here.x);
    double const error = wrap(wanted - p_actor.heading.value());
    // Slower while it still turns a lot, but never still: on an arc, the
    // turn follows the steps.
    double const speed = p_speed.value() * std::max(SLOWEST, std::cos(error));
    double rate = std::min(spec.turn_rate.value(),
                           spec.turn_radius.value() > 0.0
                               ? speed / spec.turn_radius.value()
                               : spec.turn_rate.value());
    if (distance < 2.0 * spec.turn_radius.value())
    {
        // Near the goal, a tighter turn: else it circles round a goal
        // inside its arc.
        rate = spec.turn_rate.value();
    }
    double const turn_step = rate * p_dt.value();
    p_actor.heading = Radians(wrap(p_actor.heading.value() +
                                   std::clamp(error, -turn_step, turn_step)));
    double const step =
        std::min(speed * p_dt.value(), distance - p_stop.value());
    here.x += step * std::cos(p_actor.heading.value());
    here.y += step * std::sin(p_actor.heading.value());
    place(p_world, p_actor, here);
    p_actor.speed = LinearVelocity(speed);
    return false;
}

// ----------------------------------------------------------------------------
void Story::fire(EventState& p_event)
{
    bool const delayed = p_event.spec->delay > Seconds(0.0);
    if (p_event.actor != NONE)
    {
        ActorState const& actor = m_actors[p_event.actor];
        bool const busy =
            actor.owner != NONE && actor.owner != indexOf(p_event);
        if (actor.taken || (busy && !p_event.spec->interrupt))
        {
            p_event.phase = EventPhase::Pending;
            return;
        }
        // An interrupt with a delay leaves the actor to its event during
        // the delay: it takes it when the delay ends (Story::step).
        if (!busy || !delayed)
        {
            take(p_event);
        }
    }
    p_event.armed = false;
    ++p_event.starts;
    p_event.delay_left = Seconds(p_event.spec->delay);
    p_event.phase = delayed ? EventPhase::Delaying : EventPhase::Running;
    p_event.track = Track{ { Frame{ &p_event.spec->actions, 0U } }, {} };
    note(m_now, p_event.spec->id + ": started");
}

// -----------------------------------------------------------------------------
void Story::take(EventState& p_event)
{
    ActorState& actor = m_actors[p_event.actor];
    std::size_t const self = indexOf(p_event);
    if (actor.owner != NONE && actor.owner != self)
    {
        finish(m_events[actor.owner],
               Ending::Cancelled,
               "cancelled by " + p_event.spec->id);
    }
    actor.owner = self;
    actor.taken = true;
}

// -----------------------------------------------------------------------------
std::size_t Story::indexOf(EventState const& p_event) const
{
    return static_cast<std::size_t>(&p_event - m_events.data());
}

// -----------------------------------------------------------------------------
void Story::finish(EventState& p_event,
                   Ending p_ending,
                   std::string const& p_how)
{
    switch (p_ending)
    {
        case Ending::Done:
            ++p_event.completions;
            break;
        case Ending::Failed:
            ++p_event.failures;
            break;
        case Ending::Cancelled:
            ++p_event.cancellations;
            break;
    }
    if (p_event.actor != NONE &&
        m_actors[p_event.actor].owner == indexOf(p_event))
    {
        m_actors[p_event.actor].owner = NONE;
    }
    std::uint32_t const repeat = p_event.spec->repeat;
    p_event.phase = (repeat == 0U || p_event.starts < repeat)
                        ? EventPhase::Waiting
                        : EventPhase::Finished;
    // Without a start condition, a repeated event goes again at once.
    p_event.armed = !p_event.start.has_value();
    // The track stays: finish may be called from an action deep in it (a
    // stop of its own event). The next fire builds a new one.
    note(m_now, p_event.spec->id + ": " + p_how);
}

// ----------------------------------------------------------------------------
void Story::advance(StoryWorld& p_world, EventState& p_event, Seconds p_dt)
{
    std::string failed;
    Outcome const outcome = run(p_world, p_event, p_event.track, p_dt, failed);
    if (p_event.phase != EventPhase::Running)
    {
        return; // an action stopped its own event
    }
    if (outcome == Outcome::Done)
    {
        finish(p_event, Ending::Done, "done");
    }
    else if (outcome == Outcome::Failed)
    {
        finish(p_event, Ending::Failed, "failed at " + failed);
    }
}

// -----------------------------------------------------------------------------
Story::Outcome Story::run(StoryWorld& p_world,
                          EventState& p_event,
                          Track& p_track,
                          Seconds p_dt,
                          std::string& p_failed)
{
    Seconds dt = p_dt;
    for (int i = 0; i < MOST_ACTIONS_PER_STEP; ++i)
    {
        if (p_track.frames.empty())
        {
            return Outcome::Done;
        }
        Frame& frame = p_track.frames.back();
        if (frame.next >= frame.actions->size())
        {
            p_track.frames.pop_back();
            continue;
        }
        StoryAction const& action = (*frame.actions)[frame.next];
        if (action.type == StoryAction::Type::Choose)
        {
            // Draw a branch by weight, then play it as a nested list.
            double total = 0.0;
            for (StoryBranch const& branch : action.branches)
            {
                total += branch.weight;
            }
            double draw = p_event.random.uniform(0.0, total);
            std::size_t chosen = action.branches.size() - 1U;
            for (std::size_t b = 0; b < action.branches.size(); ++b)
            {
                if (draw < action.branches[b].weight)
                {
                    chosen = b;
                    break;
                }
                draw -= action.branches[b].weight;
            }
            ++frame.next;
            note(m_now,
                 p_event.spec->id + ": chose branch " +
                     std::to_string(chosen + 1U));
            p_track.frames.push_back(
                Frame{ &action.branches[chosen].actions, 0U });
            continue;
        }
        bool const branches = action.type == StoryAction::Type::Parallel ||
                              action.type == StoryAction::Type::Race;
        Outcome const outcome =
            branches
                ? together(
                      p_world, p_event, p_track.progress, action, dt, p_failed)
                : play(p_world, p_event, p_track.progress, action, dt);
        if (p_event.phase != EventPhase::Running || outcome == Outcome::Busy)
        {
            return Outcome::Busy;
        }
        if (outcome == Outcome::Failed)
        {
            if (p_failed.empty())
            {
                p_failed = action.where;
            }
            return Outcome::Failed;
        }
        ++p_track.frames.back().next;
        p_track.progress = {};
        // The time of this step was used by the action that ended.
        dt = Seconds(0.0);
    }
    return Outcome::Busy;
}

// -----------------------------------------------------------------------------
Story::Outcome Story::together(StoryWorld& p_world,
                               EventState& p_event,
                               Progress& p_progress,
                               StoryAction const& p_action,
                               Seconds p_dt,
                               std::string& p_failed)
{
    if (!p_progress.begun)
    {
        p_progress.begun = true;
        for (StoryBranch const& branch : p_action.branches)
        {
            p_progress.tracks.push_back(
                Track{ { Frame{ &branch.actions, 0U } }, {} });
        }
    }
    bool const race = p_action.type == StoryAction::Type::Race;
    bool done = true;
    for (std::size_t b = 0; b < p_progress.tracks.size(); ++b)
    {
        Track& track = p_progress.tracks[b];
        if (track.frames.empty())
        {
            continue; // this branch of a parallel is done
        }
        Outcome const outcome = run(p_world, p_event, track, p_dt, p_failed);
        if (p_event.phase != EventPhase::Running)
        {
            return Outcome::Busy;
        }
        if (race && outcome != Outcome::Busy)
        {
            // The first branch that ends wins; the others are dropped with
            // the progress of this action. In a tie, the first in the list.
            note(m_now,
                 p_event.spec->id + ": race won by branch " +
                     std::to_string(b + 1U) +
                     (outcome == Outcome::Failed ? " (failed)" : ""));
            return outcome;
        }
        if (outcome == Outcome::Failed)
        {
            return Outcome::Failed;
        }
        done = done && outcome == Outcome::Done;
    }
    return done ? Outcome::Done : Outcome::Busy;
}

// ****************************************************************************
//! One step of one action: what each player of an action needs.
// ****************************************************************************
struct Story::Turn
{
    StoryWorld& world;
    EventState& event;
    Progress& progress;
    StoryAction const& action;
    Seconds dt;
    ActorState* actor; //!< Null for an event of the world.
    bool first;        //!< First step of the action.
    bool late;         //!< Its timeout is over.

    // -------------------------------------------------------------------------
    //! @return @c Done once a time is over, @c Busy before.
    [[nodiscard]] Outcome until(Seconds p_length) const
    {
        return progress.elapsed >= p_length ? Outcome::Done : Outcome::Busy;
    }

    // -------------------------------------------------------------------------
    //! @return A move that is not finished: it may last too long.
    [[nodiscard]] Outcome going() const
    {
        return late ? Outcome::Failed : Outcome::Busy;
    }
};

// ----------------------------------------------------------------------------
Story::Outcome Story::play(StoryWorld& p_world,
                           EventState& p_event,
                           Progress& p_progress,
                           StoryAction const& p_action,
                           Seconds p_dt)
{
    bool const first = !p_progress.begun;
    p_progress.begun = true;
    p_progress.elapsed += p_dt;
    Turn const turn{ .world = p_world,
                     .event = p_event,
                     .progress = p_progress,
                     .action = p_action,
                     .dt = p_dt,
                     .actor = p_event.actor == NONE ? nullptr
                                                    : &m_actors[p_event.actor],
                     .first = first,
                     .late = p_action.timeout > Seconds(0.0) &&
                             p_progress.elapsed > p_action.timeout };
    using Type = StoryAction::Type;
    switch (p_action.type)
    {
        case Type::WalkTo:
            return playWalkTo(turn);
        case Type::FollowPath:
            return playFollowPath(turn);
        case Type::Follow:
            return playFollow(turn);
        case Type::TurnTo:
            return playTurnTo(turn);
        case Type::Wait:
            return playWait(turn);
        case Type::WaitUntil:
            return holds(m_waits.at(&p_action)) ? Outcome::Done : turn.going();
        case Type::Say:
            return playSay(turn);
        case Type::Play:
        case Type::Expression:
        case Type::Teleport:
        case Type::Show:
            return playLook(turn);
        case Type::Set:
            m_variables[p_action.name] = p_action.value;
            return Outcome::Done;
        case Type::Add:
            m_variables[p_action.name] += p_action.value;
            return Outcome::Done;
        case Type::Start:
            startEvents(p_action);
            return Outcome::Done;
        case Type::Stop:
            stopEvents(p_event, p_action);
            return Outcome::Done;
        case Type::Choose:
        case Type::Parallel:
        case Type::Race:
            break; // played by run
        case Type::Custom:
            return playCustom(turn);
    }
    return Outcome::Done;
}

// ----------------------------------------------------------------------------
bool Story::go(Turn const& p_turn, Vector3 const& p_goal, Length p_stop)
{
    ActorState& actor = *p_turn.actor;
    StoryAction const& action = p_turn.action;
    bool const runs = action.gait == Gait::Run;
    LinearVelocity const speed = action.speed.value_or(
        runs ? actor.spec->run_speed : actor.spec->walk_speed);
    return walk(p_turn.world, actor, p_goal, p_stop, speed, p_turn.dt);
}

// ----------------------------------------------------------------------------
void Story::face(Turn const& p_turn, Vector3 const& p_goal)
{
    ActorState& actor = *p_turn.actor;
    Vector3 const here = positionOf(p_turn.world, actor);
    turn(actor,
         Radians(std::atan2(p_goal.y - here.y, p_goal.x - here.x)),
         p_turn.dt);
    place(p_turn.world, actor, here);
}

// -----------------------------------------------------------------------------
//! The clip of a gait.
static char const* clipOf(Gait p_gait)
{
    return p_gait == Gait::Run ? "run" : "walk";
}

// ----------------------------------------------------------------------------
Story::Outcome Story::playWalkTo(Turn const& p_turn)
{
    StoryTarget const& target = p_turn.action.targets.front();
    bool const entity = !target.point && !isPlace(target.reference);
    Length const stop = p_turn.action.distance > Length(0.0)
                            ? p_turn.action.distance
                            : Length(entity ? ENTITY_STOP : PLACE_STOP);
    if (go(p_turn, where(p_turn.world, target), stop))
    {
        return Outcome::Done;
    }
    p_turn.actor->role = clipOf(p_turn.action.gait);
    return p_turn.going();
}

// ----------------------------------------------------------------------------
Story::Outcome Story::playFollowPath(Turn const& p_turn)
{
    std::vector<StoryTarget> const& points = p_turn.action.targets;
    std::size_t& point = p_turn.progress.point;
    if (go(p_turn, where(p_turn.world, points[point]), Length(PATH_TOLERANCE)))
    {
        bool const last = point == points.size() - 1U;
        if (last && !p_turn.action.loop)
        {
            return Outcome::Done;
        }
        point = last ? 0U : point + 1U;
    }
    p_turn.actor->role = clipOf(p_turn.action.gait);
    return p_turn.going();
}

// ----------------------------------------------------------------------------
Story::Outcome Story::playFollow(Turn const& p_turn)
{
    auto const until = m_waits.find(&p_turn.action);
    if ((until != m_waits.end() && holds(until->second)) || p_turn.late)
    {
        return Outcome::Done;
    }
    StoryAction const& action = p_turn.action;
    StoryTarget const& target = action.targets.front();
    Vector3 goal = where(p_turn.world, target);
    // It goes when the goal is a margin farther than the distance, and stops
    // at the distance: it does not start and stop at each step.
    // progress.point says it walks.
    double margin = action.distance.value() + FOLLOW_MARGIN_M;
    Length stop = action.distance;
    std::optional<Radians> heading;
    if (action.beside != 0)
    {
        // At the side of the target, looking where it looks: a point beside
        // it, reached and kept as a walk_to.
        heading =
            isActor(target.reference)
                ? requireHeading(target.reference)
                : Radians(yawOf(
                      p_turn.world.requirePose(target.reference).rotation));
        double const side = action.beside * action.distance.value();
        goal.x -= side * std::sin(heading->value());
        goal.y += side * std::cos(heading->value());
        margin = BESIDE_MARGIN_M;
        stop = Length(PLACE_STOP);
    }
    ActorState& actor = *p_turn.actor;
    std::size_t& walking = p_turn.progress.point;
    if (flat(positionOf(p_turn.world, actor), goal) > margin)
    {
        walking = 1U;
    }
    if (walking == 1U && !go(p_turn, goal, stop))
    {
        actor.role = clipOf(action.gait);
        return Outcome::Busy;
    }
    walking = 0U;
    if (heading)
    {
        turn(actor, *heading, p_turn.dt);
        place(p_turn.world, actor, positionOf(p_turn.world, actor));
    }
    else
    {
        face(p_turn, goal);
    }
    return Outcome::Busy;
}

// ----------------------------------------------------------------------------
Story::Outcome Story::playTurnTo(Turn const& p_turn)
{
    ActorState& actor = *p_turn.actor;
    Vector3 const here = positionOf(p_turn.world, actor);
    std::optional<Radians> heading = p_turn.action.heading;
    if (!heading)
    {
        Vector3 const goal = where(p_turn.world, p_turn.action.targets.front());
        heading = Radians(std::atan2(goal.y - here.y, goal.x - here.x));
    }
    bool const facing = turn(actor, *heading, p_turn.dt);
    place(p_turn.world, actor, here);
    return facing ? Outcome::Done : Outcome::Busy;
}

// ----------------------------------------------------------------------------
Story::Outcome Story::playWait(Turn const& p_turn)
{
    StoryAction const& action = p_turn.action;
    if (p_turn.first)
    {
        p_turn.progress.length =
            action.duration_max > Seconds(0.0)
                ? Seconds(p_turn.event.random.uniform(
                      action.duration.value(), action.duration_max.value()))
                : action.duration;
    }
    return p_turn.until(p_turn.progress.length);
}

// ----------------------------------------------------------------------------
void Story::say(Turn const& p_turn)
{
    StoryAction const& action = p_turn.action;
    ActorState& actor = *p_turn.actor;
    // One of the sentences, drawn by the stream of the event.
    std::string text = action.text;
    if (!action.texts.empty())
    {
        double const draw = p_turn.event.random.uniform(
            0.0, static_cast<double>(action.texts.size()));
        text = action.texts[std::min(static_cast<std::size_t>(draw),
                                     action.texts.size() - 1U)];
    }
    p_turn.progress.length =
        action.duration > Seconds(0.0)
            ? action.duration
            : Seconds(std::max(
                  1.0, static_cast<double>(words(text)) / WORDS_PER_SECOND));
    note(m_now,
         actor.id + " says '" + text + "'" +
             (action.to.empty() ? "" : " to " + action.to));
    p_turn.world.showSpeech(
        actor.id, text, Length(actor.spec->height + Length(0.25)));
    m_utterances.push_back({ m_now,
                             actor.id,
                             action.name,
                             std::move(text),
                             action.to,
                             action.tells,
                             action.asks });
    actor.speaking_until = m_now + p_turn.progress.length;
}

// ----------------------------------------------------------------------------
Story::Outcome Story::playSay(Turn const& p_turn)
{
    if (p_turn.first)
    {
        say(p_turn);
    }
    // Beside a branch that moves the body, it only speaks.
    std::string const& to = p_turn.action.to;
    if (!to.empty() && !m_quiet.contains(&p_turn.action))
    {
        face(p_turn, where(p_turn.world, StoryTarget{ to, std::nullopt }));
    }
    if (p_turn.actor->role.empty())
    {
        p_turn.actor->role = "talk"; // a move beside it keeps its clip
    }
    return p_turn.until(p_turn.progress.length);
}

// ----------------------------------------------------------------------------
Story::Outcome Story::playLook(Turn const& p_turn)
{
    StoryAction const& action = p_turn.action;
    ActorState& actor = *p_turn.actor;
    bool const lasts = action.duration > Seconds(0.0);
    using Type = StoryAction::Type;
    if (action.type == Type::Play)
    {
        actor.role = action.name;
        actor.loop = action.loop;
        return p_turn.until(lasts ? action.duration : Seconds(PLAY_LENGTH));
    }
    if (action.type == Type::Expression)
    {
        actor.expression = action.name;
        actor.expression_weight = action.value;
        actor.expression_until =
            lasts ? m_now + action.duration : Seconds(-1.0);
        actor.face_set = false;
    }
    else if (action.type == Type::Teleport)
    {
        actor.heading = yaw(action.pose.rotation);
        place(p_turn.world, actor, action.pose.position);
    }
    else
    {
        actor.shown = action.value > 0.0;
        p_turn.world.setShown(actor.id, actor.shown);
        note(m_now, actor.id + (actor.shown ? " enters" : " leaves"));
    }
    return Outcome::Done;
}

// ----------------------------------------------------------------------------
Story::Outcome Story::playCustom(Turn const& p_turn)
{
    static std::string const NOBODY;
    return m_custom.at(&p_turn.action)
        ->play(CustomStoryAction::Step{
            p_turn.world,
            p_turn.action.options,
            p_turn.actor != nullptr ? p_turn.actor->id : NOBODY,
            p_turn.progress.elapsed,
            p_turn.dt,
            p_turn.first });
}

// ----------------------------------------------------------------------------
void Story::startEvents(StoryAction const& p_action)
{
    for (std::string const& id : p_action.events)
    {
        EventState& event = m_events[eventIndex(id)];
        if (event.phase == EventPhase::Waiting)
        {
            event.armed = true;
            event.forced = true;
        }
    }
}

// ----------------------------------------------------------------------------
void Story::stopEvents(EventState& p_event, StoryAction const& p_action)
{
    for (std::string const& id : p_action.events)
    {
        std::size_t const target = eventIndex(id);
        if (target != indexOf(p_event))
        {
            // Another event: at the end of the step, so that it plays this
            // step whatever its place in the file.
            m_stops.emplace_back(indexOf(p_event), target);
            continue;
        }
        if (p_event.phase == EventPhase::Running ||
            p_event.phase == EventPhase::Delaying)
        {
            finish(
                p_event, Ending::Cancelled, "cancelled by " + p_event.spec->id);
        }
        p_event.armed = false;
    }
}

// ----------------------------------------------------------------------------
void Story::step(StoryWorld& p_world, Seconds p_dt)
{
    // The queries read the story of the end of the previous step, until
    // the end of this one.
    freeze();
    struct Thaw
    {
        bool& frozen;
        // -----------------------------------------------------------------------------
        ~Thaw()
        {
            frozen = false;
        }
    } const thaw{ m_frozen };

    m_now = p_world.getTime();
    m_metrics = p_world.getMetrics();
    for (ActorState& actor : m_actors)
    {
        actor.speed = LinearVelocity(0.0);
        actor.role.clear();
        actor.loop = true;
        actor.taken = false;
    }

    // 1. Decide every start on the same state.
    m_starting.clear();
    for (std::size_t i = 0; i < m_events.size(); ++i)
    {
        EventState& event = m_events[i];
        if (event.phase == EventPhase::Pending)
        {
            m_starting.push_back(i);
            continue;
        }
        if (event.phase != EventPhase::Waiting)
        {
            continue;
        }
        bool const now = !event.start || holds(*event.start);
        if (now && !event.previous)
        {
            event.armed = true;
        }
        event.previous = now;
        bool after = true;
        for (std::string const& id : event.spec->after)
        {
            after = after && m_events[eventIndex(id)].completions > 0U;
        }
        if (event.armed && (after || event.forced))
        {
            m_starting.push_back(i);
        }
    }

    // 2. Settle who takes an actor: interrupt first, then the file order.
    std::ranges::stable_partition(
        m_starting,
        [this](std::size_t p_index) noexcept
        { return m_events[p_index].spec->interrupt; });
    for (std::size_t const index : m_starting)
    {
        EventState& event = m_events[index];
        event.forced = false;
        fire(event);
    }

    // 3. Play.
    for (std::size_t i = 0; i < m_events.size(); ++i)
    {
        EventState& event = m_events[i];
        if (event.phase == EventPhase::Delaying)
        {
            event.delay_left -= p_dt;
            if (event.delay_left.value() > 0.0)
            {
                continue;
            }
            if (event.actor != NONE && m_actors[event.actor].owner != i)
            {
                // An interrupt that waited its delay takes its actor now,
                // unless another event took it in this step.
                if (m_actors[event.actor].taken)
                {
                    continue;
                }
                take(event);
            }
            event.phase = EventPhase::Running;
        }
        if (event.phase == EventPhase::Running)
        {
            if (event.stop_when && holds(*event.stop_when))
            {
                finish(event, Ending::Cancelled, "cancelled by its stop_when");
                continue;
            }
            advance(p_world, event, p_dt);
        }
    }

    // 4. What the step changed becomes visible.
    for (auto const& [stopper, target] : m_stops)
    {
        EventState& event = m_events[target];
        if (event.phase == EventPhase::Running ||
            event.phase == EventPhase::Delaying ||
            event.phase == EventPhase::Pending)
        {
            finish(event,
                   Ending::Cancelled,
                   "cancelled by " + m_events[stopper].spec->id);
        }
        event.armed = false;
    }
    m_stops.clear();
    for (ActorState& actor : m_actors)
    {
        if (actor.moved)
        {
            p_world.placeActor(actor.id, *actor.moved, actor.heading);
            actor.moved.reset();
        }
    }
    show(p_world);
}

// -----------------------------------------------------------------------------
void Story::freeze()
{
    m_seen_events.resize(m_events.size());
    for (std::size_t i = 0; i < m_events.size(); ++i)
    {
        m_seen_events[i] = viewOf(i);
    }
    m_seen_actors.resize(m_actors.size());
    for (std::size_t i = 0; i < m_actors.size(); ++i)
    {
        m_seen_actors[i] = viewOf(m_actors[i]);
    }
    m_seen_variables = m_variables;
    m_seen_utterances = m_utterances.size();
    m_frozen = true;
}

// -----------------------------------------------------------------------------
Story::EventView Story::viewOf(std::size_t p_event) const
{
    EventState const& event = m_events[p_event];
    return EventView{ event.phase,
                      event.starts,
                      event.completions,
                      event.failures,
                      event.cancellations };
}

// -----------------------------------------------------------------------------
Story::ActorView Story::viewOf(ActorState const& p_actor) const
{
    return ActorView{
        p_actor.speed,   p_actor.shown,      m_now < p_actor.speaking_until,
        p_actor.heading, p_actor.expression, p_actor.expression_weight
    };
}

// ----------------------------------------------------------------------------
void Story::show(StoryWorld& p_world)
{
    for (ActorState& actor : m_actors)
    {
        bool const speaking = m_now < actor.speaking_until;
        if (actor.speaking_until.value() >= 0.0 && !speaking)
        {
            actor.speaking_until = Seconds(-1.0);
            p_world.showSpeech(actor.id, {}, Length(0.0));
        }
        if (actor.expression_until.value() >= 0.0 &&
            m_now >= actor.expression_until)
        {
            actor.expression_until = Seconds(-1.0);
            actor.expression_weight = 0.0;
            actor.face_set = false;
        }
        std::string role = actor.role;
        if (role.empty())
        {
            role = speaking ? "talk" : "idle";
        }
        // A role without a clip in the actor plays the clip of that name.
        auto const clip = actor.spec->clips.find(role);
        std::string const name =
            clip != actor.spec->clips.end() ? clip->second : role;
        bool const moving = role == "walk" || role == "run";
        p_world.animateActor(
            actor.id,
            name,
            Seconds(actor.spec->fade),
            actor.loop,
            LinearVelocity(moving ? actor.speed : LinearVelocity(0.0)));
        if (!actor.face_set && !actor.expression.empty())
        {
            p_world.setExpression(
                actor.id, actor.expression, actor.expression_weight);
            actor.face_set = true;
        }
    }
}

// --- Answers of the queries -------------------------------------------------

// -----------------------------------------------------------------------------
EventPhase Story::requirePhase(std::string_view p_event) const
{
    std::size_t const index = eventIndex(p_event);
    return (m_frozen ? m_seen_events[index] : viewOf(index)).phase;
}

// -----------------------------------------------------------------------------
std::uint32_t Story::requireStarts(std::string_view p_event) const
{
    std::size_t const index = eventIndex(p_event);
    return (m_frozen ? m_seen_events[index] : viewOf(index)).starts;
}

// -----------------------------------------------------------------------------
std::uint32_t Story::requireCompletions(std::string_view p_event) const
{
    std::size_t const index = eventIndex(p_event);
    return (m_frozen ? m_seen_events[index] : viewOf(index)).completions;
}

// -----------------------------------------------------------------------------
std::uint32_t Story::requireFailures(std::string_view p_event) const
{
    std::size_t const index = eventIndex(p_event);
    return (m_frozen ? m_seen_events[index] : viewOf(index)).failures;
}

// -----------------------------------------------------------------------------
std::uint32_t Story::requireCancellations(std::string_view p_event) const
{
    std::size_t const index = eventIndex(p_event);
    return (m_frozen ? m_seen_events[index] : viewOf(index)).cancellations;
}

// -----------------------------------------------------------------------------
double Story::requireVariable(std::string_view p_name) const
{
    auto const& variables = m_frozen ? m_seen_variables : m_variables;
    auto const found = variables.find(p_name);
    if (found == variables.end())
    {
        throw std::invalid_argument("the story has no variable '" +
                                    std::string(p_name) + "'");
    }
    return found->second;
}

// -----------------------------------------------------------------------------
bool Story::said(std::string_view p_speaker, std::string_view p_id) const
{
    std::size_t const count =
        m_frozen ? m_seen_utterances : m_utterances.size();
    return std::ranges::any_of(
        m_utterances | std::views::take(count),
        [&](Utterance const& p_utterance) noexcept
        { return p_utterance.speaker == p_speaker && p_utterance.id == p_id; });
}

// -----------------------------------------------------------------------------
bool Story::told(std::string_view p_speaker, std::string_view p_slot) const
{
    std::size_t const count =
        m_frozen ? m_seen_utterances : m_utterances.size();
    return std::ranges::any_of(m_utterances | std::views::take(count),
                               [&](Utterance const& p_utterance)
                               {
                                   return p_utterance.speaker == p_speaker &&
                                          p_utterance.tells.contains(p_slot);
                               });
}

// -----------------------------------------------------------------------------
bool Story::asked(std::string_view p_speaker, std::string_view p_slot) const
{
    std::size_t const count =
        m_frozen ? m_seen_utterances : m_utterances.size();
    return std::ranges::any_of(m_utterances | std::views::take(count),
                               [&](Utterance const& p_utterance)
                               {
                                   return p_utterance.speaker == p_speaker &&
                                          std::ranges::find(p_utterance.asks,
                                                            p_slot) !=
                                              p_utterance.asks.end();
                               });
}

// -----------------------------------------------------------------------------
LinearVelocity Story::requireSpeed(std::string_view p_actor) const
{
    std::size_t const index = actorIndex(p_actor);
    return m_frozen ? m_seen_actors[index].speed : m_actors[index].speed;
}

// -----------------------------------------------------------------------------
bool Story::requireShown(std::string_view p_actor) const
{
    std::size_t const index = actorIndex(p_actor);
    return m_frozen ? m_seen_actors[index].shown : m_actors[index].shown;
}

// -----------------------------------------------------------------------------
bool Story::requireSpeaking(std::string_view p_actor) const
{
    std::size_t const index = actorIndex(p_actor);
    return m_frozen ? m_seen_actors[index].speaking
                    : m_now < m_actors[index].speaking_until;
}

// -----------------------------------------------------------------------------
Radians Story::requireHeading(std::string_view p_actor) const
{
    std::size_t const index = actorIndex(p_actor);
    return m_frozen ? m_seen_actors[index].heading : m_actors[index].heading;
}

// -----------------------------------------------------------------------------
bool Story::isActor(std::string_view p_id) const
{
    return std::ranges::any_of(m_actors,
                               [&](ActorState const& p_actor) noexcept
                               { return p_actor.id == p_id; });
}

// -----------------------------------------------------------------------------
bool Story::isPlace(std::string_view p_name) const
{
    return m_spec.places.contains(p_name);
}

// -----------------------------------------------------------------------------
double Story::expression(std::string_view p_actor,
                         std::string_view p_name) const
{
    std::size_t const index = actorIndex(p_actor);
    ActorView const actor =
        m_frozen ? m_seen_actors[index] : viewOf(m_actors[index]);
    return actor.expression == p_name ? actor.expression_weight : 0.0;
}

// -----------------------------------------------------------------------------
Vector3 Story::requirePlace(StoryWorld const& p_world,
                            std::string_view p_name) const
{
    auto const found = m_spec.places.find(p_name);
    if (found == m_spec.places.end())
    {
        throw std::invalid_argument("the story has no place '" +
                                    std::string(p_name) + "'");
    }
    return placeOf(p_world, found->second);
}

// -----------------------------------------------------------------------------
Vector3 Story::placeOf(StoryWorld const& p_world,
                       StoryPlace const& p_place) const
{
    return placePoint(
        p_place, p_place.of.empty() ? Pose{} : p_world.requirePose(p_place.of));
}

// ----------------------------------------------------------------------------
Vector3 placePoint(StoryPlace const& p_place, Pose const& p_of)
{
    if (p_place.of.empty())
    {
        return p_place.point;
    }
    double const heading = yawOf(p_of.rotation);
    double const cosine = std::cos(heading);
    double const sine = std::sin(heading);
    return Vector3(
        p_of.position.x + cosine * p_place.point.x - sine * p_place.point.y,
        p_of.position.y + sine * p_place.point.x + cosine * p_place.point.y,
        p_place.point.z);
}

} // namespace robotik
