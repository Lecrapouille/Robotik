// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "ConveyorLogic.hpp"

#include "ArmSkills.hpp"

#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Autonomy/Perception/WorldModel.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Autonomy/RobotContext.hpp"
#include "RobotIK/Mission/Mission.hpp"

#include <algorithm>
#include <cmath>

namespace dual_arm
{

/// Height of the cup over a part before and after the grasp (m).
static constexpr double HOVER = 0.08;
/// Keep the cup within 2 cm of the part so it can take hold. Do not lower it
/// further: the cup could push the part through its tray floor.
static constexpr double CONTACT = 0.012;
/// Height of the cup over the walls of a bin when it drops a part (m).
static constexpr double OVER_BIN = 0.12;
/// Height of a part (m): an arm waits over its pick zone at the height it
/// takes the next part from, HOVER above its top.
static constexpr double PART_HEIGHT = 0.04;
static constexpr int PRIORITY = 100;

// -----------------------------------------------------------------------------
/// A skill named @p_name on robot @p_robot holding @p_resources.
static robotik::SkillSpec
describe(std::string p_name,
         std::string p_robot,
         std::vector<robotik::ResourceRequirement> p_resources)
{
    robotik::SkillSpec description;
    description.name = std::move(p_name);
    description.robot = std::move(p_robot);
    description.resources = std::move(p_resources);
    description.priority = PRIORITY;
    return description;
}

// -----------------------------------------------------------------------------
void ConveyorLogic::setup(robotik::Mission& p_mission,
                          robotik::SceneView* /*p_view*/)
{
    for (robotik::EntityDesc const& entity :
         p_mission.cell().getDesc().entities)
    {
        if (entity.kind == "part")
        {
            m_parts.push_back(entity.id);
        }
        else if (entity.kind == "feeder")
        {
            m_feeders.push_back(entity.id);
        }
        else if (entity.kind == "zone")
        {
            m_zones.push_back(entity.id);
        }
        else if (entity.kind == "bin")
        {
            m_bins.push_back(entity.id);
        }
    }

    // The story may jam the belt: (jam: 3) stops it for 3 s, then frees it.
    p_mission.addStoryAction(
        { .keyword = "jam",
          .check = [](robotik::ConfigNode const& p_options) -> robotik::Result<void>
          {
              std::optional<double> const time = p_options.asNumber();
              if (!time || !(*time > 0.0))
              {
                  return robotik::failure("jam takes a positive time (s), e.g. 'jam: 3'");
              }
              return robotik::success();
          },
          .play = [this](robotik::CustomStoryAction::Step const& p_step)
          {
              bool const jammed = p_step.elapsed < robotik::Seconds(*p_step.options.asNumber());
              m_conveyor.jam(jammed);
              return jammed ? robotik::StoryOutcome::Busy : robotik::StoryOutcome::Done;
          } });

    // The belt is a resource of the cell, next to the arms and the cups.
    robotik::ResourceManager& resources = p_mission.cell().runtime().getResources();
    std::vector<robotik::ResourceRequirement> const belt = {
        { resources.add(Conveyor::RESOURCE), robotik::Access::Exclusive }
    };
    for (std::string const& part : m_parts)
    {
        for (std::string const& feeder : m_feeders)
        {
            for (std::string const& zone : m_zones)
            {
                p_mission.skills().add<ConveySkill>(
                    describe("Convey(" + part + ", " + feeder + ", " + zone +
                                 ")",
                             {},
                             belt),
                    m_conveyor,
                    part,
                    feeder,
                    zone);
            }
        }
    }
    for (std::unique_ptr<robotik::RobotRuntime> const& runtime :
         p_mission.cell().runtimes())
    {
        addArmSkills(p_mission, runtime->robot());
    }
    addPlanning(p_mission);
}

// -----------------------------------------------------------------------------
void ConveyorLogic::addArmSkills(robotik::Mission& p_mission,
                                 robotik::Robot const& p_robot)
{
    robotik::ResourceManager const& resources = p_robot.getResources();
    robotik::ActuatorSet const& actuators = p_robot.getActuators();
    std::vector<robotik::ResourceRequirement> arm;
    if (auto const* group = actuators.findFirst<robotik::JointGroup>())
    {
        arm.push_back(resources.require(group->getName()));
    }
    std::vector<robotik::ResourceRequirement> cup;
    if (auto const* vacuum = actuators.findFirst<robotik::VacuumGripper>())
    {
        cup.push_back(resources.require(vacuum->getName()));
    }

    // "left.Hover(p1)": one family per robot, named after its id.
    std::string const& id = p_robot.getId();
    std::string const scope = id + ".";
    robotik::SkillScheduler& skills = p_mission.skills();
    skills.add<ReleaseSkill>(describe(scope + "Release", id, cup));
    for (std::string const& part : m_parts)
    {
        skills.add<HoverSkill>(describe(scope + "Hover(" + part + ")", id, arm),
                               part,
                               robotik::Length(HOVER));
        skills.add<HoverSkill>(describe(scope + "Reach(" + part + ")", id, arm),
                               part,
                               robotik::Length(CONTACT));
        robotik::SkillSpec grasp =
            describe(scope + "Grasp(" + part + ")", id, cup);
        grasp.wait = false;
        skills.add<GraspSkill>(std::move(grasp), part);
    }
    for (std::string const& bin : m_bins)
    {
        skills.add<HoverSkill>(describe(scope + "Over(" + bin + ")", id, arm),
                               bin,
                               robotik::Length(OVER_BIN));
    }
    // Back over a pick zone, where the next part arrives.
    for (std::string const& zone : m_zones)
    {
        skills.add<HoverSkill>(describe(scope + "Ready(" + zone + ")", id, arm),
                               zone,
                               robotik::Length(PART_HEIGHT + HOVER));
    }
}

// -----------------------------------------------------------------------------
/// True when the believed centre of @p_object lies in the footprint
/// of @p_place (shared beliefs: same frame for both).
static bool onFootprint(robotik::WorldObject const& p_object,
                        robotik::WorldObject const& p_place)
{
    return std::abs(p_object.position.x - p_place.position.x) <
               0.5 * p_place.size.x &&
           std::abs(p_object.position.y - p_place.position.y) <
               0.5 * p_place.size.y;
}

// -----------------------------------------------------------------------------
/// An arm of the cell holds @p_part.
static bool heldByAnyone(robotik::RobotContext const& p_context,
                         std::string const& p_part)
{
    if (heldObject(p_context.robot) == p_part)
    {
        return true;
    }
    for (robotik::Robot const* robot : p_context.team)
    {
        if (heldObject(*robot) == p_part)
        {
            return true;
        }
    }
    return false;
}

// -----------------------------------------------------------------------------
/// (at part place) on the beliefs: on its footprint, not held. A
/// part not seen yet is where the world file says (the prior).
static robotik::Truth resting(robotik::RobotContext const& p_context,
                              std::string const& p_part,
                              std::string const& p_place)
{
    robotik::WorldObject const* part = p_context.world_model.find(p_part);
    robotik::WorldObject const* place = p_context.world_model.find(p_place);
    if (part == nullptr || place == nullptr)
    {
        return robotik::Truth::Unknown;
    }
    if (heldByAnyone(p_context, p_part))
    {
        return robotik::Truth::False;
    }
    return robotik::truth(onFootprint(*part, *place));
}

// -----------------------------------------------------------------------------
void ConveyorLogic::addPlanning(robotik::Mission& p_mission)
{
    using robotik::Args;
    using robotik::RobotContext;
    using robotik::Truth;

    robotik::PlanningDomain& domain = p_mission.planning();

    // --- State, on the shared beliefs and what each arm measures -----------
    domain.observe("free",
                   [](RobotContext const& p_context, Args p_args)
                   {
                       robotik::Robot const* arm =
                           robotik::findTeammate(p_context, p_args[0]);
                       if (arm == nullptr)
                       {
                           return Truth::Unknown;
                       }
                       // The vacuum, not the label: an arm without a cup
                       // holds nothing.
                       robotik::VacuumGripper const* cup = cupOf(*arm);
                       return robotik::truth(cup == nullptr ||
                                             !cup->isHolding());
                   });
    domain.observe(
        "holding",
        [](RobotContext const& p_context, Args p_args)
        {
            robotik::Robot const* arm = robotik::findTeammate(p_context, p_args[0]);
            return arm == nullptr
                       ? Truth::Unknown
                       : robotik::truth(heldObject(*arm) == p_args[1]);
        });
    domain.observe("at",
                   [](RobotContext const& p_context, Args p_args)
                   { return resting(p_context, p_args[0], p_args[1]); });
    domain.observe("zone_free",
                   [this](RobotContext const& p_context, Args p_args)
                   {
                       for (std::string const& part : m_parts)
                       {
                           if (resting(p_context, part, p_args[0]) ==
                               Truth::True)
                           {
                               return Truth::False;
                           }
                       }
                       return Truth::True;
                   });

    // --- Actions, as skills of each robot ----------------------------------
    domain.bind("convey", { "Convey({0}, {1}, {2})" });
    domain.bind("pick",
                { "{0}.Hover({1})",
                  "{0}.Reach({1})",
                  "{0}.Grasp({1})",
                  "{0}.Hover({1})" });
    domain.bind("place", { "{0}.Over({2})", "{0}.Release", "{0}.Ready({3})" });
}

// -----------------------------------------------------------------------------
void ConveyorLogic::reset(robotik::Mission& /*p_mission*/,
                          robotik::Seed /*p_seed*/)
{
    m_conveyor.reset();
    m_overlap = 0.0;
}

// -----------------------------------------------------------------------------
void ConveyorLogic::simulate(robotik::RoboticCell& p_cell,
                             robotik::Seconds p_dt)
{
    m_conveyor.simulate(p_cell, p_dt);
}

// -----------------------------------------------------------------------------
void ConveyorLogic::observe(robotik::Mission const& p_mission,
                            robotik::Seconds p_dt)
{
    // Both arms busy: a skill of each robot is running.
    robotik::SkillScheduler const& skills = p_mission.skills();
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
    if (busy.size() >= 2U && !p_mission.controllerStopped())
    {
        m_overlap += p_dt.value();
    }
}

// -----------------------------------------------------------------------------
void ConveyorLogic::measure(robotik::Mission const& /*p_mission*/,
                            robotik::Metrics& p_metrics) const
{
    p_metrics.set("dual_arm.overlap", m_overlap);
}

} // namespace dual_arm
