// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Cafe.hpp"

#include "Compages/World/Import/UrdfLoader.hpp"
#include "Compages/World/World.hpp"
#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Simulation/Assets/Config.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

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
//! The planner can use the layout before the first measurement.
static WorldObject const* observation(CellContext const& p_context,
                                      std::string_view p_name)
{
    auto const* cup = p_context.beliefs.find(p_name);
    return cup && (observed(*cup) || p_context.time.value() <= 0.0) ? cup
                                                                    : nullptr;
}

// -----------------------------------------------------------------------------
//! The robot has one tray. The belief frame is the pelvis.
static Truth heldOnTray(WorldObject const* p_cup)
{
    return p_cup ? truth(norm(p_cup->position - HOLDER) < 0.06)
                 : Truth::Unknown;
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
    auto const delta =
        onlyRobot(p_context).getBase().pose * p_cup->position - p_stop.surface;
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
            heldOnTray(m_cafe.getCarriedCup(p_context)) != Truth::True)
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
        auto const& base = p_context.robot.getBase();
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
        if (!at(p_context.robot.getBase().pose, m_stop))
        {
            return fail("out_of_reach", "The robot left the service position");
        }
        // Resolve the name once. Beliefs can grow, so keep an index.
        auto const objects = p_context.beliefs.objects();
        if (m_elapsed <= 0.0)
        {
            auto const* measured = observation(p_context, m_cup);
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
        Truth const held = heldOnTray(cup);
        Truth const rests = on(p_context, cup, m_stop);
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
        }
        m_elapsed += p_dt.value();
        if (m_elapsed > 1.5)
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

// -----------------------------------------------------------------------------
void Cafe::setup(robotik::SimulatedMission& p_mission,
                 robotik::SkillSpec p_spec,
                 WalkDrive& p_drive)
{
    m_drive = &p_drive;
    using namespace robotik;
    auto const& layout = p_mission.cell().getDesc();
    for (auto const& entity : layout.entities)
    {
        if (entity.kind == "cup")
        {
            m_cups.push_back(entity.id);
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
        m_stops.push_back({ entity.id,
                            centre - offset,
                            angle,
                            centre + Vector3(0, 0, height + CUP_HALF_HEIGHT_M) });
    }
    // Finish the vector before the skills take references to its elements.
    for (auto& stop : m_stops)
    {
        p_spec.name = "WalkTo(" + stop.name + ")";
        p_mission.skills().add<WalkTo>(p_spec, *this, stop);
        if (stop.name != "station")
        {
            for (auto const& cup : m_cups)
            {
                auto const args = "(" + cup + ", " + stop.name + ")";
                p_spec.name = "PickUp" + args;
                p_mission.skills().add<Transfer>(
                    p_spec, *this, stop, cup, true);
                p_spec.name = "Place" + args;
                p_mission.skills().add<Transfer>(
                    p_spec, *this, stop, cup, false);
            }
        }
    }

    // The look of a cup: a mesh of a pack hung on its prop, as data of the
    // world (any view draws it; headless, nothing is read but the URDF).
    auto& cell = p_mission.cell();
    ConfigNode const& looks = p_mission.getParameters().at("cup_looks");
    for (auto const& cup : m_cups)
    {
        std::string const model = looks.text(cup);
        if (model.empty())
        {
            continue;
        }
        auto const urdf = require(cell.getDesc().assets.resolveModel(model));
        auto look = compages::world::loadUrdf(cell.getWorld(), urdf);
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

    auto& domain = p_mission.planning();
    domain.observe("ready",
                   [this](CellContext const&, Args) noexcept
                   { return truth(ready && !hasFault()); });
    domain.observe("at",
                   [this](CellContext const& p_context, Args p_args)
                   {
                       return truth(at(onlyRobot(p_context).getBase().pose,
                                       requireStop(p_args[0])));
                   });
    domain.observe("visited",
                   [this](CellContext const&, Args p_args)
                   { return truth(requireStop(p_args[0]).visited); });
    domain.observe(
        "empty",
        [this](CellContext const& p_context, Args)
        {
            for (auto const& cup : m_cups)
            {
                Truth const held = heldOnTray(observation(p_context, cup));
                if (held != Truth::False)
                {
                    return held == Truth::True ? Truth::False : Truth::Unknown;
                }
            }
            return Truth::True;
        });
    domain.observe("holding",
                   [](CellContext const& p_context, Args p_args)
                   { return heldOnTray(observation(p_context, p_args[0])); });
    domain.observe("on",
                   [this](CellContext const& p_context, Args p_args)
                   {
                       return on(p_context,
                                 observation(p_context, p_args[0]),
                                 requireStop(p_args[1]));
                   });
    domain.bind("stand", { "Stand" });
    domain.bind("walk", { "WalkTo({1})" });
    domain.bind("pickup", { "PickUp({0}, {1})" });
    domain.bind("place", { "Place({0}, {1})" });
}

// -----------------------------------------------------------------------------
Cafe::Stop const& Cafe::requireStop(std::string_view p_name) const
{
    auto const it = std::find_if(m_stops.begin(),
                                 m_stops.end(),
                                 [p_name](Stop const& p_stop)
                                 { return p_stop.name == p_name; });
    if (it == m_stops.end())
    {
        throw std::logic_error("Unknown cafe stop " + std::string(p_name));
    }
    return *it;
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
    if (ready && !m_driven)
    {
        m_command = {};
        drive(p_context, p_dt);
    }
    m_driven = false;
}

// -----------------------------------------------------------------------------
robotik::WorldObject const*
Cafe::getCarriedCup(robotik::RobotContext const& p_context) const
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
void Cafe::simulate(robotik::RoboticCell& p_cell)
{
    auto const& base = p_cell.runtime().getTrueBase().pose;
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
void Cafe::measure(robotik::Metrics& p_metrics) const
{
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
