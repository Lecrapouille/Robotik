// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PerceptionMock.hpp"

#include "RobotIK/Robot/Sensors/Microphone.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <algorithm>
#include <map>
#include <string>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
Pose trueBeliefFrame(SimulatedCell const& p_cell, Mission const& p_mission)
{
    return p_cell.runtimes().size() == 1U &&
                   isInBaseFrame(p_mission.cellContext())
               ? p_cell.runtime().trueBase().pose
               : Pose{ Vector3::ZERO, Quaternion{} };
}

// -----------------------------------------------------------------------------
PerceptionMock::PerceptionMock(SimulatedCell& p_cell, Mission& p_mission)
    : m_cell(p_cell),
      m_mission(p_mission),
      // Beliefs that a scenario logic adds itself follow the default level.
      m_any_sensed(fidelityOf(p_mission.spec().perception, "") ==
                   PerceptionFidelity::Sensed)
{
    for (EntityDesc const& entity : m_cell.desc().entities)
    {
        if (entity.type != EntityDesc::Type::Prop &&
            entity.type != EntityDesc::Type::Actor)
        {
            continue;
        }
        PerceptionFidelity const level =
            fidelityOf(m_mission.spec().perception, entity.id);
        m_levels[entity.id] = level;
        m_needed = m_needed || level != PerceptionFidelity::Sensed;
        m_any_sensed = m_any_sensed || level == PerceptionFidelity::Sensed;
    }
}

// -----------------------------------------------------------------------------
void PerceptionMock::reset(Seed p_seed)
{
    m_random = Random(p_seed.derive("perception"));
    Pose const to_base = trueBeliefFrame(m_cell, m_mission).inverse();
    for (EntityDesc const& entity : m_cell.desc().entities)
    {
        if (entity.type == EntityDesc::Type::Prop)
        {
            m_mission.beliefs().add(
                entity.id,
                to_base * m_cell.requireDescribedPose(entity.id).position,
                entity.shape->size,
                entity.kind);
        }
    }
}

// -----------------------------------------------------------------------------
//! True when something can still see: no sensor at all, or one of some
//! robot works.
static bool canSee(SimulatedCell& p_cell)
{
    bool any = false;
    bool sees = false;
    for (std::unique_ptr<RobotRuntime> const& robot : p_cell.runtimes())
    {
        SensorSet const& sensors = robot->sensors();
        for (std::size_t i = 0; i < sensors.countDevices(); ++i)
        {
            any = true;
            sees = sees || sensors.isAvailable(i);
        }
    }
    return sees || !any;
}

// -----------------------------------------------------------------------------
void PerceptionMock::placeAll()
{
    if (!canSee(m_cell))
    {
        return;
    }
    Pose const to_base = trueBeliefFrame(m_cell, m_mission).inverse();
    for (EntityDesc const& entity : m_cell.desc().entities)
    {
        if (entity.type == EntityDesc::Type::Prop)
        {
            m_mission.beliefs().place(
                entity.id,
                to_base * m_cell.requirePose(entity.id).position,
                m_cell.time());
        }
    }
}

// -----------------------------------------------------------------------------
void PerceptionMock::update(Story const* p_story)
{
    // Same rule as the cameras: something must still be able to see.
    if (!m_needed || !canSee(m_cell))
    {
        return;
    }
    Pose const to_base = trueBeliefFrame(m_cell, m_mission).inverse();
    TruthNoise const& noise = m_mission.spec().perception.noise;
    for (EntityDesc const& entity : m_cell.desc().entities)
    {
        auto const found = m_levels.find(entity.id);
        PerceptionFidelity const level = found != m_levels.end()
                                             ? found->second
                                             : PerceptionFidelity::Sensed;
        bool const actor = entity.type == EntityDesc::Type::Actor;
        if (level == PerceptionFidelity::Sensed ||
            (entity.type != EntityDesc::Type::Prop && !actor))
        {
            continue;
        }
        // A hidden actor has left the scene: nobody can see it.
        if (actor &&
            (p_story == nullptr || !p_story->requireActor(entity.id).shown))
        {
            continue;
        }
        Vector3 at = m_cell.requirePose(entity.id).position;
        bool const noisy = level == PerceptionFidelity::NoisyTruth;
        if (noisy)
        {
            // In range of a robot, not missed, with noise.
            bool const near = std::ranges::any_of(
                std::as_const(m_cell).runtimes(),
                [&](RobotRuntime const* p_robot)
                {
                    return norm(at - p_robot->trueBase().pose.position) <=
                           noise.range.value();
                });
            if (!near || m_random.chance(noise.dropout))
            {
                continue;
            }
            at.x = m_random.normal(at.x, noise.sigma.value());
            at.y = m_random.normal(at.y, noise.sigma.value());
            at.z = m_random.normal(at.z, noise.sigma.value());
        }
        BeliefSource const source =
            noisy ? BeliefSource::NoisyTruth : BeliefSource::Truth;
        Seconds const now = m_cell.time();
        if (actor)
        {
            m_mission.beliefs().observePerson(
                entity.id, to_base * at, 1.0F, now, source);
        }
        else
        {
            m_mission.beliefs().place(entity.id, to_base * at, now, source);
        }
    }
}

// -----------------------------------------------------------------------------
PerceptionFidelity perceptionOf(Simulation const& p_simulation,
                                std::string_view p_id)
{
    SimulatedCell const& cell = p_simulation.cell();
    EntityDesc const* entity = findEntity(cell.desc(), p_id);
    if (entity == nullptr || (entity->type != EntityDesc::Type::Prop &&
                              entity->type != EntityDesc::Type::Actor))
    {
        return PerceptionFidelity::Sensed;
    }
    return fidelityOf(p_simulation.mission().spec().perception, p_id);
}

// -----------------------------------------------------------------------------
bool hasPerceptionMock(Simulation const& p_simulation)
{
    for (EntityDesc const& entity : p_simulation.cell().desc().entities)
    {
        if (perceptionOf(p_simulation, entity.id) != PerceptionFidelity::Sensed)
        {
            return true;
        }
    }
    return false;
}

// -----------------------------------------------------------------------------
std::string perceptionSummary(Simulation const& p_simulation)
{
    // The level of most props, then the exceptions: "truth, red_cube: sensed".
    MissionSpec const& spec = p_simulation.mission().spec();
    SimulatedCell const& cell = p_simulation.cell();
    std::map<PerceptionFidelity, int> count;
    for (EntityDesc const& entity : cell.desc().entities)
    {
        if (entity.type == EntityDesc::Type::Prop ||
            entity.type == EntityDesc::Type::Actor)
        {
            ++count[perceptionOf(p_simulation, entity.id)];
        }
    }
    if (count.empty())
    {
        return toString(spec.perception.fidelity);
    }
    // Ties go to the default level of the description.
    PerceptionFidelity main = spec.perception.fidelity;
    for (auto const& [level, n] : count)
    {
        main = n > count[main] ? level : main;
    }
    std::string text = toString(main);
    // In the order of the world file, as before.
    for (EntityDesc const& entity : cell.desc().entities)
    {
        if ((entity.type == EntityDesc::Type::Prop ||
             entity.type == EntityDesc::Type::Actor) &&
            perceptionOf(p_simulation, entity.id) != main)
        {
            text += ", " + entity.id + ": " +
                    toString(perceptionOf(p_simulation, entity.id));
        }
    }
    // A microphone hears the words of the story: a mock of the recognizer,
    // and of the understanding with the hearing "meaning".
    for (RobotRuntime const* runtime : cell.runtimes())
    {
        if (runtime->sensors().findFirst<Microphone>() != nullptr)
        {
            text += spec.hearing == HearingFidelity::Meaning
                        ? ", microphones: perfect transcript and meaning"
                        : ", microphones: perfect transcript";
            break;
        }
    }
    return text;
}

} // namespace robotik
