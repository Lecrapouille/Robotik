// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Learning/ScenarioEnvironment.hpp"

#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Common/Condition.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "runtime/Robot/JointInternals.hpp"

#include <algorithm>
#include <limits>
#include <utility>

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
    if (JointInternals::arbiter(joints) != &skills.resources())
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
                auto const guards = JointInternals::guards(joints, joint);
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
//! Compiles the conditions of a list, all at once: a typo stops the open.
static Result<std::vector<Condition>>
compileAll(std::vector<std::string> const& p_texts,
           ConditionVocabulary const& p_vocabulary)
{
    std::vector<Condition> conditions;
    conditions.reserve(p_texts.size());
    for (std::string const& text : p_texts)
    {
        ROBOTIK_TRY_LET(condition, compileCondition(text, p_vocabulary));
        conditions.push_back(std::move(condition));
    }
    return conditions;
}

// -----------------------------------------------------------------------------
//! The value of a condition now; 0 while it is unknown.
static double valueOf(Condition const& p_condition, Metrics const& p_metrics)
{
    Evaluation const found = evaluate(p_condition, p_metrics);
    return found.known ? found.value : 0.0;
}

// ****************************************************************************
//! The joints of the robot, their speeds, then the observed conditions.
// ****************************************************************************
class JointsAndConditions final: public ObservationBuilder
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_robot The robot read; the simulation owns it.
    //! @param p_names The texts of @p p_conditions, for the space.
    //! @param p_conditions The conditions read after the joints.
    JointsAndConditions(Robot const& p_robot,
                        std::vector<std::string> p_names,
                        std::vector<Condition> p_conditions)
        : m_robot(p_robot),
          m_names(std::move(p_names)),
          m_conditions(std::move(p_conditions))
    {
    }

    // -----------------------------------------------------------------------------
    //! The conditions read the truth: they are marked as privileged.
    [[nodiscard]] Space space() const override
    {
        float const any = std::numeric_limits<float>::infinity();
        JointSet const& joints = m_robot.joints();
        Space space;
        for (char const* const what : { ".position", ".velocity" })
        {
            for (JointId id = 0; id < joints.countJoints(); ++id)
            {
                space.add(std::string(joints.name(id)) + what, -any, any);
            }
        }
        for (std::string const& name : m_names)
        {
            space.add(name, -any, any, {}, true);
        }
        return space;
    }

    // -----------------------------------------------------------------------------
    //! Writes one float per dimension of @ref space.
    void observe(Simulation const& p_simulation,
                 EpisodeClock const& /*p_clock*/,
                 std::span<float> p_observation) override
    {
        auto out = p_observation.begin();
        JointSet const& joints = m_robot.joints();
        for (double const position : joints.positions())
        {
            *out++ = static_cast<float>(position);
        }
        for (double const velocity : joints.velocities())
        {
            *out++ = static_cast<float>(velocity);
        }
        if (m_conditions.empty())
        {
            return;
        }
        // One measure of the scenario, shared by every condition.
        p_simulation.measure(m_metrics);
        for (Condition const& condition : m_conditions)
        {
            *out++ = static_cast<float>(valueOf(condition, m_metrics));
        }
    }

private:

    Robot const& m_robot;
    std::vector<std::string> m_names;
    std::vector<Condition> m_conditions;
    //! Kept from step to step: its strings are not allocated again.
    Metrics m_metrics;
};

// ****************************************************************************
//! The action is the target of each joint.
// ****************************************************************************
class JointTargets final: public ActionAdapter
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_robot The robot driven; the simulation owns it.
    explicit JointTargets(Robot& p_robot) : m_robot(p_robot) {}

    // -----------------------------------------------------------------------------
    //! One dimension per joint.
    [[nodiscard]] Space space() const override
    {
        float const any = std::numeric_limits<float>::infinity();
        JointSet const& joints = m_robot.joints();
        Space space;
        for (JointId id = 0; id < joints.countJoints(); ++id)
        {
            space.add(std::string(joints.name(id)), -any, any);
        }
        return space;
    }

    // -----------------------------------------------------------------------------
    //! Sends the targets; the joints refuse them when a skill holds them.
    void apply(std::span<float const> p_action,
               Simulation& /*p_simulation*/) override
    {
        JointSet& joints = m_robot.joints();
        for (JointId id = 0; id < joints.countJoints(); ++id)
        {
            joints.moveTo(id, static_cast<double>(p_action[id]));
        }
    }

private:

    Robot& m_robot;
};

// ****************************************************************************
//! The weighted sum of the reward conditions, then the verdict of the scenario.
// ****************************************************************************
class ConditionsAndVerdict final: public RewardEvaluator
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_conditions One per weight of @p p_task.
    //! @param p_task The weights, and what the end of the scenario is worth.
    ConditionsAndVerdict(std::vector<Condition> p_conditions,
                         ScenarioTask const& p_task)
        : m_conditions(std::move(p_conditions)),
          m_weights(p_task.weights),
          m_success(p_task.success),
          m_failure(p_task.failure)
    {
    }

    // -----------------------------------------------------------------------------
    //! Scores the step; the episode ends with the scenario.
    [[nodiscard]] StepResult evaluate(Simulation const& p_simulation) override
    {
        double reward = 0.0;
        if (!m_conditions.empty())
        {
            p_simulation.measure(m_metrics);
        }
        for (std::size_t i = 0; i < m_conditions.size(); ++i)
        {
            reward += m_weights[i] * valueOf(m_conditions[i], m_metrics);
        }
        StepResult result;
        if (p_simulation.finished())
        {
            bool const passed = p_simulation.passed();
            reward += passed ? m_success : m_failure;
            result.end = passed ? EpisodeEnd::Success : EpisodeEnd::Failure;
        }
        result.reward = static_cast<float>(reward);
        return result;
    }

private:

    std::vector<Condition> m_conditions;
    std::vector<double> m_weights;
    double m_success;
    double m_failure;
    //! Kept from step to step: its strings are not allocated again.
    Metrics m_metrics;
};

// -----------------------------------------------------------------------------
//! The robot a task names, or the only one.
static Result<Robot*> robotOf(RoboticCell& p_cell, std::string const& p_name)
{
    if (!p_name.empty())
    {
        RobotRuntime* const named = p_cell.findRuntime(p_name);
        if (named == nullptr)
        {
            return failure("no robot '" + p_name + "' in the scenario");
        }
        return &named->robot();
    }
    if (p_cell.robots().size() != 1U)
    {
        return failure("the scenario has " +
                       std::to_string(p_cell.robots().size()) +
                       " robots: name the one the actions drive");
    }
    return &p_cell.robot();
}

// -----------------------------------------------------------------------------
Result<std::unique_ptr<SimulationEnvironment>>
openScenarioEnvironment(std::unique_ptr<Simulation> p_opened,
                        ScenarioTask const& p_task)
{
    if (!p_opened)
    {
        return failure("the environment needs a simulation");
    }
    if (p_task.weights.size() != p_task.rewards.size())
    {
        return failure("one weight per reward condition is needed: " +
                       std::to_string(p_task.rewards.size()) + " conditions, " +
                       std::to_string(p_task.weights.size()) + " weights");
    }
    ROBOTIK_TRY_LET(robot, robotOf(p_opened->cell(), p_task.robot));
    ROBOTIK_TRY(refuseHeldJoints(p_opened->mission(), *robot));
    ConditionVocabulary const vocabulary = p_opened->vocabulary();
    ROBOTIK_TRY_LET(
        observed,
        within("observation", compileAll(p_task.observations, vocabulary)));
    ROBOTIK_TRY_LET(rewarded,
                    within("reward", compileAll(p_task.rewards, vocabulary)));

    SimulationEnvironment::Parts parts;
    parts.observation = std::make_unique<JointsAndConditions>(
        *robot, p_task.observations, std::move(observed));
    parts.action = std::make_unique<JointTargets>(*robot);
    parts.reward =
        std::make_unique<ConditionsAndVerdict>(std::move(rewarded), p_task);
    return SimulationEnvironment::open(
        std::move(p_opened), std::move(parts), p_task.timing);
}

} // namespace robotik
