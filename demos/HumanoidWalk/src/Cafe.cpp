// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Cafe.hpp"
#include "CupColours.hpp"

#include "onnx/YoloxDetector.hpp"

#include "Compages/World/Import/UrdfLoader.hpp"
#include "Compages/World/World.hpp"
#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Story/Story.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

using namespace robotik;

//! Centre of a carried cup in the pelvis frame (m): in front of the torso.
static const Vector3 HOLDER{ 0.32, 0.0, 0.19 };
//! Centre of the tray in the pelvis frame (m): the cup stands on its top.
static const Vector3 TRAY{ 0.24, 0.0, 0.1075 };
//! The robot is at a stop within this distance (m) and yaw error (rad).
static constexpr double POSITION_M = 0.22;
static constexpr double HEADING_RAD = 0.24;
//! The pelvis stops this far (m) before the centre of a surface.
static constexpr double APPROACH_M = 0.64;
//! Height of a cup centre above the top of a surface (m): half a 14 cm cup.
static constexpr double CUP_HALF_HEIGHT_M = 0.07;
//! A cup seen by the camera: time to see it put down (s), and time an
//! inspection looks for it before it fails (s).
static constexpr double SEEN_PUT_DOWN_S = 3.0;
static constexpr double INSPECT_S = 4.0;
//! A fresh sighting farther than this from the surface inspected: the cup
//! is elsewhere, the inspection ends at once (m).
static constexpr double ELSEWHERE_M = 0.5;
//! Time the robot looks at a surface to see what is on it, whatever it is, and
//! time this look stays fresh (s).
static constexpr double WATCH_S = 3.0;
static constexpr double WATCHED_S = 5.0;
//! Where a cup taken away by a person goes: out of the house, out of view.
static robotik::Vector3 const AWAY{ 30.0, 30.0, 0.05 };

// -----------------------------------------------------------------------------
//! Signed shortest turn in radians.
static double turn(double p_angle)
{
    return std::remainder(p_angle, 2.0 * std::numbers::pi);
}

// -----------------------------------------------------------------------------
//! A stop includes the direction to face for service.
static bool at(Pose const& p_base, Cafe::Stop const& p_stop)
{
    auto const delta = p_stop.position - p_base.position;
    return std::hypot(delta.x, delta.y) < POSITION_M &&
           std::abs(turn(p_stop.heading - yaw(p_base.rotation).value())) <
               HEADING_RAD;
}

// -----------------------------------------------------------------------------
//! A point of the beliefs in the world frame, as the robot believes it.
static Vector3 toWorld(CellContext const& p_context, Vector3 const& p_belief)
{
    return isInBaseFrame(p_context)
               ? onlyRobot(p_context).base().pose * p_belief
               : p_belief;
}

// -----------------------------------------------------------------------------
//! A point of the pelvis frame in the frame of the beliefs.
static Vector3 fromPelvis(CellContext const& p_context, Vector3 const& p_point)
{
    return isInBaseFrame(p_context)
               ? p_point
               : onlyRobot(p_context).base().pose * p_point;
}

// -----------------------------------------------------------------------------
//! A point of the world frame in the frame of the beliefs.
static Vector3 fromWorld(CellContext const& p_context, Vector3 const& p_point)
{
    return isInBaseFrame(p_context)
               ? onlyRobot(p_context).base().pose.inverse() * p_point
               : p_point;
}

// -----------------------------------------------------------------------------
//! The robot has one tray, at HOLDER in the pelvis frame.
static Truth heldOnTray(CellContext const& p_context, WorldObject const* p_cup)
{
    if (!p_cup)
    {
        return Truth::Unknown;
    }
    Vector3 const in_pelvis =
        isInBaseFrame(p_context)
            ? p_cup->position
            : onlyRobot(p_context).base().pose.inverse() * p_cup->position;
    return truth(norm(in_pelvis - HOLDER) < 0.06);
}

// -----------------------------------------------------------------------------
//! Compare the cup centre with the service point on the table.
static Truth on(CellContext const& p_context,
                WorldObject const* p_cup,
                Cafe::Stop const& p_stop)
{
    if (!p_cup)
    {
        return Truth::Unknown;
    }
    auto const delta = toWorld(p_context, p_cup->position) - p_stop.surface;
    return truth(std::hypot(delta.x, delta.y) < 0.20 &&
                 std::abs(delta.z) < 0.02);
}

// -----------------------------------------------------------------------------
//! A scene prop stores a float pose in the Z-up frame.
static void moveProp(compages::world::Entity p_prop,
                     Vector3 const& p_point,
                     Quaternion const& p_rotation)
{
    if (p_prop)
    {
        p_prop.position({ static_cast<float>(p_point.x),
                          static_cast<float>(p_point.y),
                          static_cast<float>(p_point.z) });
        p_prop.rotation({ static_cast<float>(p_rotation.w),
                          static_cast<float>(p_rotation.x),
                          static_cast<float>(p_rotation.y),
                          static_cast<float>(p_rotation.z) });
    }
}

// ****************************************************************************
//! Turn, advance in a straight line, then face the service surface.
class Cafe::WalkTo final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    WalkTo(Cafe& p_cafe, Stop& p_stop) : m_cafe(p_cafe), m_stop(p_stop) {}

    // -----------------------------------------------------------------------------
    void reset() override
    {
        m_phase = Phase::Turn;
        m_elapsed = m_stable = 0.0;
    }

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override
    {
        using namespace robotik;
        m_cafe.drive(p_context, p_dt);
        auto& command = m_cafe.m_command;
        command = {};
        m_elapsed += p_dt.value();
        if (!m_cafe.m_carry.empty() &&
            heldOnTray(p_context, m_cafe.carriedCup(p_context)) !=
                Truth::True)
        {
            return fail("cup_lost", "The cup left the holder");
        }
        if (m_cafe.m_state == WalkDrive::State::NoImu)
        {
            return fail("no_imu_reading", "The IMU gives no valid reading");
        }
        if (m_cafe.m_state == WalkDrive::State::Fallen)
        {
            return fail("fallen", "The robot fell during the walk");
        }
        if (m_elapsed > 38.0)
        {
            return fail("missed_stop",
                        "The robot did not reach the stop in 38 s");
        }
        auto const& base = p_context.robot.base();
        auto const delta = m_stop.position - base.pose.position;
        double const distance = std::hypot(delta.x, delta.y);
        double const heading = yaw(base.pose.rotation).value();
        double const bearing = turn(std::atan2(delta.y, delta.x) - heading);
        double const facing = turn(m_stop.heading - heading);
        if (m_phase == Phase::Turn && std::abs(bearing) < 0.10)
        {
            m_phase = Phase::Advance;
        }
        if (m_phase != Phase::Face && distance < 0.145)
        {
            m_phase = Phase::Face;
        }
        if (m_phase == Phase::Face)
        {
            if (distance > POSITION_M)
            {
                m_phase = Phase::Turn;
                m_stable = 0.0;
                return Status::RUNNING;
            }
            command.yaw =
                AngularVelocity(std::clamp(2.0 * facing, -0.48, 0.48));
            if (std::abs(facing) < 0.14)
            {
                command = {};
                m_stable += p_dt.value();
                if (m_stable >= 0.45)
                {
                    m_stop.visited = true;
                    m_cafe.m_max_error = std::max(m_cafe.m_max_error, distance);
                    m_cafe.m_max_heading =
                        std::max(m_cafe.m_max_heading, std::abs(facing));
                    return Status::SUCCESS;
                }
            }
            else
            {
                m_stable = 0.0;
            }
        }
        else
        {
            command.yaw =
                AngularVelocity(std::clamp(2.0 * bearing, -0.48, 0.48));
            if (m_phase == Phase::Advance && std::abs(bearing) < 0.35)
            {
                command.forward =
                    LinearVelocity(std::min(0.45, 1.05 * distance));
            }
        }
        return Status::RUNNING;
    }

    // -----------------------------------------------------------------------------
    void cancel(robotik::RobotContext&) override
    {
        m_cafe.m_command = {};
    }

private:

    enum class Phase
    {
        Turn,
        Advance,
        Face
    };
    Cafe& m_cafe;
    Stop& m_stop;
    Phase m_phase = Phase::Turn;
    double m_elapsed = 0.0;
    double m_stable = 0.0;
};

// ****************************************************************************
//! Ask the simulated holder to take or release the cup. Wait for confirmation.
class Cafe::Transfer final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    Transfer(Cafe& p_cafe,
             Stop const& p_stop,
             std::string_view p_cup,
             bool p_take)
        : m_cafe(p_cafe), m_stop(p_stop), m_cup(p_cup), m_take(p_take)
    {
    }

    // -----------------------------------------------------------------------------
    void reset() override
    {
        m_elapsed = 0.0;
    }

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override
    {
        using namespace robotik;
        m_cafe.drive(p_context, p_dt);
        if (m_cafe.hasFault())
        {
            return fail("balance_lost",
                        "The robot cannot balance during the transfer");
        }
        if (!at(p_context.robot.base().pose, m_stop))
        {
            return fail("out_of_reach", "The robot left the service position");
        }
        // Resolve the name once. Beliefs can grow, so keep an index.
        auto const objects = p_context.beliefs.objects();
        if (m_elapsed <= 0.0)
        {
            auto const* measured = m_cafe.findCup(p_context, m_cup);
            if (!measured)
            {
                return fail("missing_cup", "No observation of the cup");
            }
            m_slot = static_cast<std::size_t>(measured - objects.data());
        }
        if (m_slot >= objects.size() || objects[m_slot].name != m_cup)
        {
            return fail("missing_cup", "The cup disappeared");
        }
        auto const* cup = &objects[m_slot];
        bool const sensed = m_cafe.isSensed(m_cup);
        Truth const held = sensed ? m_cafe.holds(p_context, m_cup)
                                  : heldOnTray(p_context, cup);
        // A cup put down is seen there again before it counts.
        Truth const rests = on(
            p_context, sensed ? m_cafe.findCup(p_context, m_cup) : cup, m_stop);
        if (m_elapsed <= 0.0)
        {
            if ((m_take ? rests : held) != Truth::True)
            {
                return fail("missing_cup", "The cup is out of reach");
            }
            if (m_take)
            {
                m_cafe.m_slot = m_slot;
            }
            m_cafe.m_carry = m_take ? m_cup : std::string_view{};
            m_cafe.m_release = m_take ? std::string_view{} : m_cup;
            m_cafe.m_drop = m_take ? nullptr : &m_stop;
            if (sensed && !m_take)
            {
                // The robot knows where it puts the cup, not that it is
                // there: an expected place (a prior), until the camera sees
                // it there; a jump too large for the gate otherwise.
                p_context.beliefs.add(std::string(m_cup),
                                      fromWorld(p_context, m_stop.surface),
                                      cup->size);
            }
        }
        m_elapsed += p_dt.value();
        if (m_elapsed > (sensed && !m_take ? SEEN_PUT_DOWN_S : 1.5))
        {
            return fail("transfer_failed", "The cup did not reach its target");
        }
        return m_elapsed >= 0.5 && (m_take ? held : rests) == Truth::True
                   ? Status::SUCCESS
                   : Status::RUNNING;
    }

private:

    Cafe& m_cafe;
    Stop const& m_stop;
    std::string_view m_cup;
    bool m_take;
    std::size_t m_slot = 0;
    double m_elapsed = 0.0;
};

// ****************************************************************************
//! Stand at a stop and look at its surface until the camera sees the cup on
//! it. The PDDL effect (on cup place) is then a fresh observation; a cup
//! that is not there makes the step fail, and the planner plans again.
//! A failure writes what the robot learnt in its memory: it looked there
//! (looked_<cup>_<place>), and it doubts where the cup is (doubt_<cup>):
//! the planner then searches the other surfaces (action search, the same
//! skill under the name Search). A fresh sighting of the cup elsewhere ends
//! the step at once: the robot does not wait for a cup it sees on another
//! table.
class Cafe::Inspect final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    Inspect(Cafe& p_cafe, Stop const& p_stop, std::string_view p_cup)
        : m_cafe(p_cafe), m_stop(p_stop), m_cup(p_cup)
    {
    }

    // -----------------------------------------------------------------------------
    void reset() override
    {
        m_start = Seconds(-1.0);
    }

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override
    {
        using namespace robotik;
        m_cafe.drive(p_context, p_dt);
        if (m_cafe.hasFault())
        {
            return fail("balance_lost",
                        "The robot cannot balance during the inspection");
        }
        if (!at(p_context.robot.base().pose, m_stop))
        {
            return fail("out_of_reach", "The robot left the stop");
        }
        if (m_start.value() < 0.0)
        {
            m_start = p_context.time;
        }
        auto const* cup = p_context.beliefs.find(m_cup);
        bool const fresh =
            cup != nullptr && observed(*cup) && cup->seen >= m_start;
        if (fresh && on(p_context, cup, m_stop) == Truth::True)
        {
            return Status::SUCCESS;
        }
        if (fresh)
        {
            Vector3 const delta =
                toWorld(p_context, cup->position) - m_stop.surface;
            if (std::hypot(delta.x, delta.y) > ELSEWHERE_M)
            {
                ruleOut(p_context);
                return fail("cup_elsewhere",
                            "The camera sees the cup on another surface");
            }
        }
        if (p_context.time - m_start > Seconds(INSPECT_S))
        {
            ruleOut(p_context);
            return fail("cup_not_seen",
                        "The camera did not see the cup on the surface");
        }
        return Status::RUNNING;
    }

private:

    // -----------------------------------------------------------------------------
    //! The cup is not on this surface: remember it, and doubt the place
    //! told by the scenario.
    void ruleOut(robotik::RobotContext& p_context) const
    {
        p_context.beliefs.remember(
            "looked_" + std::string(m_cup) + "_" + m_stop.name, 1.0);
        p_context.beliefs.remember("doubt_" + std::string(m_cup), 1.0);
    }

    Cafe& m_cafe;
    Stop const& m_stop;
    std::string_view m_cup;
    //! Time of the first tick: only what is seen after counts.
    Seconds m_start{ -1.0 };
};

// ****************************************************************************
//! Stand at a stop and look at its surface for a moment, without a cup in
//! mind: the camera then tells which cups are there. It answers "which cup is
//! on table2?", where Inspect answers "is the espresso on table2?".
// ****************************************************************************
class Cafe::Watch final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    Watch(Cafe& p_cafe, Stop const& p_stop) : m_cafe(p_cafe), m_stop(p_stop) {}

    // -----------------------------------------------------------------------------
    void reset() override
    {
        m_elapsed = 0.0;
    }

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override
    {
        m_cafe.drive(p_context, p_dt);
        if (m_cafe.hasFault())
        {
            return fail("balance_lost", "The robot cannot balance");
        }
        if (!at(p_context.robot.base().pose, m_stop))
        {
            return fail("out_of_reach", "The robot left the stop");
        }
        m_elapsed += p_dt.value();
        if (m_elapsed < WATCH_S)
        {
            return robotik::Status::RUNNING;
        }
        p_context.beliefs.remember("watched_" + m_stop.name,
                                   p_context.time.value());
        return robotik::Status::SUCCESS;
    }

private:

    Cafe& m_cafe;
    Stop const& m_stop;
    double m_elapsed = 0.0;
};

// -----------------------------------------------------------------------------
//! Index the stops and distinguish sensed cups from known props.
void Cafe::readLayout(robotik::Simulation& p_simulation)
{
    using namespace robotik;
    auto const& layout = p_simulation.cell().desc();
    for (auto const& entity : layout.entities)
    {
        if (entity.kind == "cup")
        {
            m_cups.push_back(entity.id);
            if (perceptionOf(p_simulation, entity.id) ==
                PerceptionFidelity::Sensed)
            {
                m_sensed.push_back(entity.id);
            }
        }
        if (entity.kind != "place")
        {
            continue;
        }
        double const angle = yaw(entity.pose.rotation).value();
        auto const centre = entity.pose.position;
        bool const station = entity.id == "station";
        auto const offset = station ? Vector3::ZERO
                                    : Vector3(APPROACH_M * std::cos(angle),
                                              APPROACH_M * std::sin(angle),
                                              0.0);
        auto const height = entity.shape ? entity.shape->size.z * 0.5 : 0.0;
        m_stops.push_back(
            { entity.id,
              centre - offset,
              angle,
              centre + Vector3(0, 0, height + CUP_HALF_HEIGHT_M) });
    }
}

// -----------------------------------------------------------------------------
//! Bind the named actions after all stops have stable addresses.
void Cafe::addSkills(robotik::Simulation& p_simulation,
                     robotik::SkillSpec p_spec)
{
    using namespace robotik;
    auto& skills = p_simulation.mission().skills();
    auto const add = [&](char const* p_name, SkillMaker p_maker)
    {
        p_spec.name = p_name;
        skills.add(p_spec, std::move(p_maker));
    };
    add("WalkTo(?place)",
        [this](Args p_args) -> std::unique_ptr<Skill>
        {
            Stop* const stop = findStop(p_args[0]);
            return stop == nullptr ? nullptr
                                   : std::make_unique<WalkTo>(*this, *stop);
        });
    for (auto const& [name, take] :
         { std::pair{ "PickUp(?cup, ?place)", true },
           std::pair{ "Place(?cup, ?place)", false } })
    {
        add(name,
            [this, take](Args p_args) -> std::unique_ptr<Skill>
            {
                Stop const* const stop = findSurface(p_args[1]);
                auto const cup = std::ranges::find(m_cups, p_args[0]);
                return stop == nullptr || cup == m_cups.end()
                           ? nullptr
                           : std::make_unique<Transfer>(
                                 *this, *stop, *cup, take);
            });
    }
    // The same look, once where the scenario said, once everywhere else.
    for (char const* const name :
         { "Inspect(?cup, ?place)", "Search(?cup, ?place)" })
    {
        add(name,
            [this](Args p_args) -> std::unique_ptr<Skill>
            {
                Stop const* const stop = findSurface(p_args[1]);
                auto const cup = std::ranges::find(m_cups, p_args[0]);
                return stop == nullptr || cup == m_cups.end()
                           ? nullptr
                           : std::make_unique<Inspect>(*this, *stop, *cup);
            });
    }

    add("Watch(?place)",
        [this](Args p_args) -> std::unique_ptr<Skill>
        {
            Stop const* const stop = findSurface(p_args[0]);
            return stop == nullptr ? nullptr
                                   : std::make_unique<Watch>(*this, *stop);
        });
}

// -----------------------------------------------------------------------------
//! Attach visual models without changing the prop geometry.
void Cafe::dressCups(robotik::Simulation& p_simulation)
{
    using namespace robotik;
    // The look of a cup: a mesh of a pack hung on its prop, as data of the
    // world (any view draws it; headless, nothing is read but the URDF).
    auto& cell = p_simulation.cell();
    ConfigNode const& looks = p_simulation.parameters().at("cup_looks");
    for (auto const& cup : m_cups)
    {
        std::string const model = looks.text(cup);
        if (model.empty())
        {
            continue;
        }
        auto const urdf = require(cell.desc().assets.resolveModel(model));
        auto look = compages::world::loadUrdf(cell.world(), urdf);
        if (!look)
        {
            throw std::runtime_error(look.error());
        }
        // The root of a URDF turns Z up into Y up; the prop is Z up already.
        look.value()
            .parent(cell.entity(cup))
            .position({ 0.0F, 0.0F, 0.0F })
            .rotation({ 1.0F, 0.0F, 0.0F, 0.0F });
    }
}

// -----------------------------------------------------------------------------
//! Relate physical observations to the predicates of the service domain.
void Cafe::addPlanning(robotik::Simulation& p_simulation)
{
    using namespace robotik;
    auto& domain = p_simulation.mission().planning();
    domain.observe("ready",
                   [this](CellContext const&, Args) noexcept
                   { return ready && !hasFault(); });
    domain.observe("at",
                   [this](CellContext const& p_context, Args p_args)
                   {
                       return at(onlyRobot(p_context).base().pose,
                                 requireStop(p_args[0]));
                   });
    domain.observe("visited",
                   [this](CellContext const&, Args p_args)
                   { return requireStop(p_args[0]).visited; });
    domain.observe("empty",
                   [this](CellContext const& p_context, Args)
                   {
                       for (auto const& cup : m_cups)
                       {
                           Truth const held = holds(p_context, cup);
                           if (held != Truth::False)
                           {
                               return held == Truth::True ? Truth::False
                                                          : Truth::Unknown;
                           }
                       }
                       return Truth::True;
                   });
    domain.observe("holding",
                   [this](CellContext const& p_context, Args p_args)
                   { return holds(p_context, p_args[0]); });
    domain.observe("on",
                   [this](CellContext const& p_context, Args p_args)
                   {
                       return on(p_context,
                                 findCup(p_context, p_args[0]),
                                 requireStop(p_args[1]));
                   });
    // "A coffee at the first table, please."
    domain.offer("on");
    // The other actions run the skill of the same name.
    domain.bind("walk", { "WalkTo({1})" });
}

// -----------------------------------------------------------------------------
//! Only the vision domain tracks searches and accepts location corrections.
void Cafe::addSearch(robotik::Simulation& p_simulation)
{
    using namespace robotik;
    auto& domain = p_simulation.mission().planning();
    domain.observe("looked",
                   [](CellContext const& p_context, Args p_args)
                   {
                       return p_context.beliefs
                                  .recall("looked_" + p_args[0] + "_" +
                                          p_args[1])
                                  .value_or(0.0) > 0.0;
                   });
    domain.observe("doubt",
                   [](CellContext const& p_context, Args p_args)
                   {
                       return p_context.beliefs.recall("doubt_" + p_args[0])
                                  .value_or(0.0) > 0.0;
                   });
    domain.observe("watched",
                   [](CellContext const& p_context, Args p_args)
                   {
                       std::optional<double> const when =
                           p_context.beliefs.recall("watched_" + p_args[0]);
                       return when &&
                              p_context.time.value() - *when < WATCHED_S;
                   });
    // "The cup of table2": go and see which one it is.
    domain.look("on", "(watched {1})");
    // A person may tell where a cup is. The robot then trusts this place
    // again, even when it looked there before.
    domain.ask("expected",
               "I cannot find the {0}. Where is it?",
               [](Beliefs& p_beliefs, Args p_args)
               {
                   p_beliefs.remember(
                       "looked_" + p_args[0] + "_" + p_args[1], 0.0);
               });
}

// -----------------------------------------------------------------------------
void Cafe::setup(robotik::Simulation& p_simulation,
                 robotik::SkillSpec p_spec,
                 WalkDrive& p_drive)
{
    m_drive = &p_drive;

    // Skills keep references into the layout. Finish growing it first.
    readLayout(p_simulation);
    addSkills(p_simulation, std::move(p_spec));
    dressCups(p_simulation);
    addEyes(p_simulation);
    addMoves(p_simulation);

    // Known props need no search history.
    addPlanning(p_simulation);
    if (!m_sensed.empty())
    {
        addSearch(p_simulation);
    }
}

// -----------------------------------------------------------------------------
void Cafe::addMoves(robotik::Simulation& p_simulation)
{
    using namespace robotik;
    // A person moves a cup: (move_cup: { cup: espresso, to: table2 }), or
    // takes it away (to: away). Only the truth moves: the robot learns it
    // with its camera, or not at all.
    p_simulation.addStoryAction(
        { .keyword = "move_cup",
          .check = [this](ConfigNode const& p_options) -> Result<void>
          {
              std::string cup;
              std::string to;
              ROBOTIK_TRY(
                  p_options.read("move_cup", { { "cup", cup }, { "to", to } }));
              if (std::ranges::find(m_cups, cup) == m_cups.end())
              {
                  return failure("move_cup: '" + cup + "' is not a cup");
              }
              bool const known = std::ranges::any_of(
                  m_stops,
                  [&to](Stop const& p_stop)
                  { return p_stop.name == to && p_stop.name != "station"; });
              if (to != "away" && !known)
              {
                  return failure("move_cup: 'to' is a surface or away, not '" +
                                 to + "'");
              }
              return success();
          },
          .play =
              [this](CustomStoryAction::Step const& p_step)
          {
              std::string const cup = p_step.options.text("cup");
              std::string const to = p_step.options.text("to");
              auto const name = std::ranges::find(m_cups, cup);
              m_moves.push_back(
                  { *name, to == "away" ? AWAY : requireStop(to).surface });
              return StoryOutcome::Done;
          } });
}

// -----------------------------------------------------------------------------
void Cafe::addEyes(robotik::Simulation& p_simulation)
{
    if (m_sensed.empty())
    {
        return;
    }
    using namespace robotik;
    // The reference colour of each cup: parameters.cup_colours, red, green
    // and blue in [0, 1] (the glaze of its mug).
    std::vector<CupColours::Colour> colours;
    ConfigNode const& table = p_simulation.parameters().at("cup_colours");
    for (auto const& cup : m_sensed)
    {
        std::vector<double> rgb;
        for (ConfigNode const& item : table.at(cup).items())
        {
            rgb.push_back(item.asNumber().value_or(-1.0));
        }
        if (rgb.size() != 3U)
        {
            throw std::invalid_argument("parameters.cup_colours." + cup +
                                        ": three numbers (red, green, blue) "
                                        "are needed for a sensed cup");
        }
        colours.push_back({ cup, CupColours::hueOf(rgb[0], rgb[1], rgb[2]) });
    }
    AssetResolver const& assets = p_simulation.cell().desc().assets;
    robotik::onnx::YoloxDetector::Settings eyes;
    eyes.classes = { "cup" };
    PerceptionPipeline& pipeline = p_simulation.mission().perception();
    pipeline.add<robotik::onnx::YoloxDetector>(
        require(assets.resolveModel("robotik.limx.object_detector")), eyes);
    pipeline.add<CupColours>(std::move(colours));
    pipeline.add<DepthEstimator>(3);
}

// -----------------------------------------------------------------------------
bool Cafe::isSensed(std::string_view p_cup) const
{
    return std::ranges::find(m_sensed, p_cup) != m_sensed.end();
}

// -----------------------------------------------------------------------------
robotik::WorldObject const* Cafe::findCup(robotik::CellContext const& p_context,
                                          std::string_view p_name) const
{
    auto const* cup = p_context.beliefs.find(p_name);
    if (cup == nullptr)
    {
        return nullptr;
    }
    // The planner may use the layout before the first measurement, but not
    // for a cup the camera has to find.
    bool const layout = p_context.time.value() <= 0.0 && !isSensed(p_name);
    return observed(*cup) || layout ? cup : nullptr;
}

// -----------------------------------------------------------------------------
robotik::Truth Cafe::holds(robotik::CellContext const& p_context,
                           std::string_view p_cup) const
{
    if (isSensed(p_cup))
    {
        return robotik::truth(m_carry == p_cup);
    }
    return heldOnTray(p_context, findCup(p_context, p_cup));
}

// -----------------------------------------------------------------------------
Cafe::Stop* Cafe::findStop(std::string_view p_name)
{
    auto const found = std::ranges::find(m_stops, p_name, &Stop::name);
    return found == m_stops.end() ? nullptr : &*found;
}

// -----------------------------------------------------------------------------
Cafe::Stop const* Cafe::findSurface(std::string_view p_name)
{
    return p_name == "station" ? nullptr : findStop(p_name);
}

// -----------------------------------------------------------------------------
Cafe::Stop const& Cafe::requireStop(std::string_view p_name) const
{
    auto const found = std::ranges::find(m_stops, p_name, &Stop::name);
    if (found == m_stops.end())
    {
        throw std::logic_error("Unknown cafe stop " + std::string(p_name));
    }
    return *found;
}

// -----------------------------------------------------------------------------
void Cafe::reset()
{
    m_driven = false;
    ready = false;
    m_state = WalkDrive::State::Running;
    m_carry = m_release = {};
    m_command = {};
    m_drop = nullptr;
    m_max_error = m_max_heading = 0.0;
    m_sightings = 0.0;
    m_counted = robotik::Seconds(-1.0);
    m_moves.clear();
    for (auto& stop : m_stops)
    {
        stop.visited = false;
    }
}

// -----------------------------------------------------------------------------
void Cafe::drive(robotik::RobotContext& p_context, robotik::Seconds p_dt)
{
    m_driven = true;
    if (!hasFault())
    {
        m_state = m_drive->update(p_context, p_dt, m_command);
    }
}

// -----------------------------------------------------------------------------
// The active skill owns the joints. Between actions, keep the same clock
// and observation history while the robot balances with zero speed.
void Cafe::balance(robotik::RobotContext& p_context, robotik::Seconds p_dt)
{
    // The robot knows that a cup it took rides on its tray: the belief
    // follows the tray (BeliefSource::Carried), so it is never left where
    // it was taken. A cup of the truth gets its position from the mock.
    if (!m_carry.empty() && isSensed(m_carry))
    {
        p_context.beliefs.place(m_carry,
                                fromPelvis(p_context, HOLDER),
                                p_context.time,
                                robotik::BeliefSource::Carried);
    }
    if (ready && !m_driven)
    {
        m_command = {};
        drive(p_context, p_dt);
    }
    m_driven = false;
}

// -----------------------------------------------------------------------------
robotik::WorldObject const*
Cafe::carriedCup(robotik::RobotContext const& p_context) const
{
    auto const objects = p_context.beliefs.objects();
    if (m_slot >= objects.size() || objects[m_slot].name != m_carry ||
        !observed(objects[m_slot]))
    {
        return nullptr;
    }
    return &objects[m_slot];
}

// -----------------------------------------------------------------------------
void Cafe::simulate(robotik::SimulatedCell& p_cell)
{
    // A person moved a cup (story): not the one on the tray.
    for (Move const& move : m_moves)
    {
        if (move.cup != m_carry)
        {
            moveProp(p_cell.entity(move.cup), move.to, robotik::Quaternion{});
        }
    }
    m_moves.clear();
    auto const& base = p_cell.runtime().trueBase().pose;
    moveProp(p_cell.entity("tray"), base * TRAY, base.rotation);
    if (m_drop)
    {
        moveProp(
            p_cell.entity(m_release), m_drop->surface, robotik::Quaternion{});
        m_drop = nullptr;
    }
    else if (!m_carry.empty())
    {
        moveProp(p_cell.entity(m_carry), base * HOLDER, base.rotation);
    }
}

// -----------------------------------------------------------------------------
void Cafe::observe(robotik::Simulation const& p_simulation)
{
    robotik::Detections const& seen =
        p_simulation.mission().perception().detections();
    if (m_sensed.empty() || seen.stamp <= m_counted)
    {
        return;
    }
    m_counted = seen.stamp;
    for (robotik::Detection const& detection : seen.items)
    {
        if (isSensed(detection.label))
        {
            m_sightings += 1.0;
        }
    }
}

// -----------------------------------------------------------------------------
void Cafe::measure(robotik::Metrics& p_metrics) const
{
    p_metrics.set("vision.cup_sightings", m_sightings);
    p_metrics.set("navigation.arrival_error", m_max_error);
    p_metrics.set("navigation.heading_error", m_max_heading);
    p_metrics.set("navigation.visited",
                  static_cast<double>(std::count_if(
                      m_stops.begin(),
                      m_stops.end(),
                      [](Stop const& p_stop)
                      { return p_stop.visited && p_stop.name != "station"; })));
    p_metrics.set("navigation.fault", hasFault() ? 1.0 : 0.0);
}
