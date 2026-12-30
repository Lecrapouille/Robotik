// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "ConveyorScenario.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Planning/Observers.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <algorithm>
#include <array>
#include <memory>
#include <utility>

namespace dual_arm
{

//! Height of the cup over a part before and after the grasp (m).
static constexpr double HOVER = 0.08;
//! Keep the cup within 2 cm of the part so it can take hold. Do not lower it
//! further: the cup could push the part through its tray floor.
static constexpr double CONTACT = 0.012;
//! Height of the cup over the walls of a bin when it drops a part (m).
static constexpr double OVER_BIN = 0.12;
//! Height of a part (m): an arm waits over its pick zone at the height it
//! takes the next part from, HOVER above its top.
static constexpr double PART_HEIGHT = 0.04;

// -----------------------------------------------------------------------------
void ConveyorScenario::setup(robotik::Simulation& p_simulation)
{
    // The story may jam the belt: (jam: 3) stops it for 3 s, then frees it.
    p_simulation.addStoryAction(
        { .keyword = "jam",
          .check =
              [](robotik::ConfigNode const& p_options) -> robotik::Result<void>
          {
              std::optional<double> const time = p_options.asNumber();
              if (!time || !(*time > 0.0))
              {
                  return robotik::failure("jam takes a positive time (s), e.g. 'jam: 3'");
              }
              return robotik::success();
          },
          .play =
              [this](robotik::CustomStoryAction::Step const& p_step)
          {
              bool const jammed = p_step.elapsed < robotik::Seconds(*p_step.options.asNumber());
              m_conveyor.jam(jammed);
              return jammed ? robotik::StoryOutcome::Busy : robotik::StoryOutcome::Done;
          } });

    // The belt is a resource of the cell, next to the arms and the cups.
    robotik::SimulatedCell& cell = p_simulation.cell();
    p_simulation.mission().skills().add(
        { .name = "Convey(?part, ?feeder, ?zone)",
          .resources = { { cell.resources().add(Conveyor::RESOURCE) } },
          .priority = robotik::priority::TASK },
        [this](robotik::Args p_args)
        {
            return std::make_unique<ConveySkill>(
                m_conveyor, p_args[0], p_args[1], p_args[2]);
        });
    for (robotik::Robot const* robot : cell.robots())
    {
        addArmSkills(p_simulation.mission().skills(), *robot);
    }
    addPlanning(p_simulation.mission().planning());
}

// -----------------------------------------------------------------------------
void ConveyorScenario::addArmSkills(robotik::SkillScheduler& p_skills,
                                 robotik::Robot const& p_robot)
{
    // "left.Hover(p1)": one family per robot, named after its id.
    std::string const scope = p_robot.id() + ".";
    robotik::addGripperSkills(p_skills,
                              p_robot,
                              { .prefix = scope,
                                .hover = robotik::Length(HOVER),
                                .contact = robotik::Length(CONTACT),
                                .priority = robotik::priority::TASK });
    robotik::ActuatorSet const& actuators = p_robot.actuators();
    robotik::ResourceId const arm =
        actuators.requireFirstResource<robotik::JointGroup>();
    // Over a bin to drop a part; back over a pick zone, where the next arrives.
    for (auto const& [name, height] :
         { std::pair{ "Over(?bin)", OVER_BIN },
           std::pair{ "Ready(?zone)", PART_HEIGHT + HOVER } })
    {
        p_skills.add({ .name = scope + name,
                       .resources = { { arm } },
                       .priority = robotik::priority::TASK,
                       .robot = p_robot.id() },
                     [height](robotik::Args p_args)
                     {
                         return std::make_unique<robotik::AboveSkill>(
                             p_args[0], robotik::Length(height));
                     });
    }
}

// -----------------------------------------------------------------------------
void ConveyorScenario::addPlanning(robotik::PlanningDomain& p_domain)
{
    // --- State, on the shared beliefs and what each arm measures -----------
    p_domain.observe("free", robotik::observers::isHandEmpty);
    p_domain.observe("holding", robotik::observers::isHolding);
    p_domain.observe("at", robotik::observers::isInside);
    p_domain.observe(
        "zone_free",
        [](robotik::CellContext const& p_context, robotik::Args p_args)
        {
            return std::ranges::none_of(
                p_context.beliefs.objects(),
                [&](robotik::WorldObject const& p_object)
                {
                    std::array const at{ p_object.name, p_args[0] };
                    return p_object.kind == "part" &&
                           robotik::observers::isInside(p_context, at) ==
                               robotik::Truth::True;
                });
        });

    // --- Actions, as skills of each robot ----------------------------------
    p_domain.bind("pick",
                  { "{0}.Hover({1})",
                    "{0}.Reach({1})",
                    "{0}.Grasp({1})",
                    "{0}.Hover({1})" });
    p_domain.bind("place",
                  { "{0}.Over({2})", "{0}.Release", "{0}.Ready({3})" });
}

// -----------------------------------------------------------------------------
void ConveyorScenario::reset(robotik::Simulation& /*p_simulation*/,
                             robotik::Seed /*p_seed*/)
{
    m_conveyor.reset();
    m_overlap = 0.0;
}

// -----------------------------------------------------------------------------
void ConveyorScenario::simulate(robotik::SimulatedCell& p_cell,
                             robotik::Seconds p_dt)
{
    m_conveyor.simulate(p_cell, p_dt);
}

// -----------------------------------------------------------------------------
void ConveyorScenario::observe(robotik::Simulation const& p_simulation,
                               robotik::Seconds p_dt)
{
    // Both arms busy: a skill of each robot is running.
    robotik::SkillScheduler const& skills = p_simulation.mission().skills();
    std::vector<std::string> busy;
    for (robotik::SkillId id = 0; id < skills.size(); ++id)
    {
        std::string const& robot = skills.description(id).robot;
        if (!robot.empty() &&
            skills.state(id) == robotik::SkillState::Running &&
            std::ranges::find(busy, robot) == busy.end())
        {
            busy.push_back(robot);
        }
    }
    if (busy.size() >= 2U && !p_simulation.mission().controllerStopped())
    {
        m_overlap += p_dt.value();
    }
}

// -----------------------------------------------------------------------------
void ConveyorScenario::measure(robotik::Simulation const& /*p_simulation*/,
                               robotik::Metrics& p_metrics) const
{
    p_metrics.set("dual_arm.overlap", m_overlap);
}

} // namespace dual_arm
