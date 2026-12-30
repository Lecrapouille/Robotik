// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Learning/ScenarioEnvironment.hpp"

#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <algorithm>
#include <cmath>

namespace robotik
{

// -----------------------------------------------------------------------------
//! The actions command the joints directly, outside the skills. When the
//! scenario has a controller (behavior tree, planner, GRAFCET), a skill it
//! runs that reserves the resource of a joint alone would refuse them: an
//! error, with the names. A skill that only the plugin registers, and no
//! controller runs, holds nothing.
static Result<void> refuseHeldJoints(Mission const& p_mission,
                                     Robot const& p_robot)
{
    Diagnostics const now = p_mission.diagnostics();
    if (now.planner == nullptr && now.grafcet == nullptr && now.tree == nullptr)
    {
        return {};
    }
    JointSet const& joints = p_robot.joints();
    SkillScheduler const& skills = p_mission.skills();
    if (joints.arbiter() != &skills.resources())
    {
        return {};
    }
    std::vector<SkillSpec> specs(skills.templates().begin(),
                                 skills.templates().end());
    for (SkillId id = 0; id < skills.size(); ++id)
    {
        specs.push_back(skills.description(id));
    }
    for (SkillSpec const& spec : specs)
    {
        for (ResourceRequirement const& need : spec.resources)
        {
            if (need.access != Access::Exclusive)
            {
                continue;
            }
            for (JointId joint = 0; joint < joints.countJoints(); ++joint)
            {
                auto const guards = joints.guards(joint);
                if (std::ranges::find(guards, need.id) != guards.end())
                {
                    return failure("the controller of the scenario runs "
                                   "skills, and the skill '" +
                                   spec.name + "' reserves '" +
                                   skills.resources().name(need.id) +
                                   "', which drives the joint '" +
                                   std::string(joints.name(joint)) +
                                   "' that the actions of the pool command: "
                                   "give a scenario whose "
                                   "controller does not move this robot (as a "
                                   ".rl.yaml file)");
                }
            }
        }
    }
    return {};
}

// -----------------------------------------------------------------------------
Result<std::unique_ptr<ScenarioEnvironment>>
ScenarioEnvironment::open(std::unique_ptr<Simulation> p_opened, Spec p_spec)
{
    if (!p_opened)
    {
        return failure("the environment needs a simulation");
    }
    if (!(p_spec.control.value() > 0.0) || !(p_spec.physics.value() > 0.0))
    {
        return failure("the control and physics periods must be positive");
    }
    if (p_spec.weights.size() != p_spec.rewards.size())
    {
        return failure("one weight per reward condition is needed: " +
                       std::to_string(p_spec.rewards.size()) + " conditions, " +
                       std::to_string(p_spec.weights.size()) + " weights");
    }
    RoboticCell& team = p_opened->mission().cell();
    Robot* robot = nullptr;
    if (p_spec.robot.empty())
    {
        if (team.robots().size() != 1U)
        {
            return failure("the scenario has " +
                           std::to_string(team.robots().size()) +
                           " robots: name the one the actions drive");
        }
        robot = &team.robot();
    }
    else
    {
        robot = team.findRobot(p_spec.robot);
        if (robot == nullptr)
        {
            return failure("no robot '" + p_spec.robot + "' in the scenario");
        }
    }
    ROBOTIK_TRY(refuseHeldJoints(p_opened->mission(), *robot));
    return std::unique_ptr<ScenarioEnvironment>(new ScenarioEnvironment(
        std::move(p_opened), std::move(p_spec), *robot));
}

// -----------------------------------------------------------------------------
ScenarioEnvironment::ScenarioEnvironment(std::unique_ptr<Simulation> p_opened,
                                         Spec p_spec,
                                         Robot& p_robot)
    : m_spec(std::move(p_spec)),
      m_opened(std::move(p_opened)),
      m_robot(&p_robot),
      m_joints(p_robot.joints().countJoints()),
      m_substeps(
          std::max(1,
                   static_cast<int>(std::lround(m_spec.control.value() /
                                                m_spec.physics.value()))))
{
}

// -----------------------------------------------------------------------------
std::size_t ScenarioEnvironment::observationSize() const
{
    return 2U * m_joints + m_spec.observations.size();
}

// -----------------------------------------------------------------------------
std::size_t ScenarioEnvironment::actionSize() const
{
    return m_joints;
}

// -----------------------------------------------------------------------------
void ScenarioEnvironment::reset(Seed p_seed, std::span<float> p_observation)
{
    m_opened->reset(p_seed);
    m_steps = 0;
    observe(p_observation);
}

// -----------------------------------------------------------------------------
StepResult ScenarioEnvironment::step(std::span<float const> p_action,
                                     std::span<float> p_observation)
{
    Simulation& simulation = *m_opened;
    JointSet& joints = m_robot->joints();
    for (JointId i = 0; i < m_joints; ++i)
    {
        joints.moveTo(i, static_cast<double>(p_action[i]));
    }
    for (int k = 0; k < m_substeps && !simulation.finished(); ++k)
    {
        simulation.step(m_spec.physics);
    }
    ++m_steps;
    observe(p_observation);

    StepResult result;
    double reward = 0.0;
    for (std::size_t r = 0; r < m_spec.rewards.size(); ++r)
    {
        Evaluation const e = simulation.evaluate(m_spec.rewards[r]);
        reward += m_spec.weights[r] * (e.known ? e.value : 0.0);
    }
    if (simulation.finished())
    {
        bool const passed = simulation.passed();
        reward += passed ? m_spec.success : m_spec.failure;
        result.end = passed ? EpisodeEnd::Success : EpisodeEnd::Failure;
    }
    else if (m_spec.max_steps > 0U && m_steps >= m_spec.max_steps)
    {
        result.end = EpisodeEnd::TimeLimit;
    }
    result.reward = static_cast<float>(reward);
    return result;
}

// -----------------------------------------------------------------------------
void ScenarioEnvironment::observe(std::span<float> p_observation)
{
    JointSet const& joints = m_robot->joints();
    auto const positions = joints.positions();
    auto const velocities = joints.velocities();
    for (std::size_t i = 0; i < m_joints; ++i)
    {
        p_observation[i] = static_cast<float>(positions[i]);
        p_observation[m_joints + i] = static_cast<float>(velocities[i]);
    }
    for (std::size_t o = 0; o < m_spec.observations.size(); ++o)
    {
        Evaluation const e =
            m_opened->evaluate(m_spec.observations[o]);
        p_observation[2U * m_joints + o] =
            static_cast<float>(e.known ? e.value : 0.0);
    }
}

} // namespace robotik
