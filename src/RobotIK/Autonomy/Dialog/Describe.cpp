// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Dialog/Describe.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Hal/Clock.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace robotik
{

//! A person coming faster than this toward the robot is "coming" (m/s).
static constexpr double COMING_SPEED = 0.25;
//! Left or right of the robot beyond this side offset (m).
static constexpr double SIDE_M = 0.05;

// -----------------------------------------------------------------------------
//! @return @p p_value with @p p_decimals decimals.
static std::string number(double p_value, int p_decimals)
{
    char text[32];
    std::snprintf(text, sizeof(text), "%.*f", p_decimals, p_value);
    return text;
}

// -----------------------------------------------------------------------------
//! @return Where a point is for the robot: "0.45 m away, to the left". In
//!   the frame of the beliefs: the base of a robot alone (x ahead, y to the
//!   left), else the world.
static std::string where(Vector3 const& p_position, bool p_base_frame)
{
    if (!p_base_frame)
    {
        return "at x=" + number(p_position.x, 2) + " m, y=" +
               number(p_position.y, 2) + " m of the cell";
    }
    double const distance = std::hypot(p_position.x, p_position.y);
    std::string side = "ahead";
    if (p_position.y > SIDE_M)
    {
        side = "to the left";
    }
    else if (p_position.y < -SIDE_M)
    {
        side = "to the right";
    }
    if (p_position.x < 0.0)
    {
        side = "behind" + std::string(side == "ahead" ? "" : ", " + side);
    }
    return number(distance, 2) + " m away, " + side;
}

// -----------------------------------------------------------------------------
//! @return "cube, called the red cube or red one" for an entity.
static std::string named(DescribeInput const& p_input, std::string const& p_id)
{
    std::string out;
    for (auto const& [id, kind] : p_input.entities)
    {
        if (id == p_id && !kind.empty())
        {
            out = kind;
        }
    }
    if (p_input.words != nullptr)
    {
        auto const found = p_input.words->find(p_id);
        if (found != p_input.words->end() && !found->second.empty())
        {
            out += out.empty() ? "called " : ", called ";
            for (std::size_t i = 0U; i < found->second.size(); ++i)
            {
                out += (i == 0U ? "\"" : " or \"") + found->second[i] + "\"";
            }
        }
    }
    return out.empty() ? "" : " (" + out + ")";
}

// -----------------------------------------------------------------------------
//! Writes the objects of the beliefs, the observed ones first.
static void objects(DescribeInput const& p_input, std::string& p_out)
{
    std::vector<WorldObject const*> list;
    for (WorldObject const& object : p_input.context.beliefs.objects())
    {
        list.push_back(&object);
    }
    if (list.empty())
    {
        return;
    }
    std::stable_sort(list.begin(),
                     list.end(),
                     [](WorldObject const* p_a, WorldObject const* p_b)
                     { return observed(*p_a) && !observed(*p_b); });
    bool const base =
        p_input.context.team.size() == 1U && isInBaseFrame(p_input.context);
    p_out += "Objects:\n";
    std::size_t count = 0U;
    for (WorldObject const* object : list)
    {
        if (count++ == p_input.max_objects)
        {
            p_out += "- ... " + std::to_string(list.size() - p_input.max_objects) +
                     " more\n";
            break;
        }
        p_out += "- " + object->name + named(p_input, object->name) + ": ";
        if (observed(*object))
        {
            double const age =
                std::max(0.0, (p_input.context.time - object->seen).value());
            p_out += "seen " + number(age, 1) + " s ago, " +
                     where(object->position, base);
        }
        else
        {
            p_out += "not seen yet; expected " + where(object->position, base);
        }
        p_out += "\n";
    }
}

// -----------------------------------------------------------------------------
//! Writes the people of the beliefs.
static void people(DescribeInput const& p_input, std::string& p_out)
{
    auto const persons = p_input.context.beliefs.persons();
    if (persons.empty())
    {
        return;
    }
    bool const base =
        p_input.context.team.size() == 1U && isInBaseFrame(p_input.context);
    p_out += "People:\n";
    for (WorldPerson const& person : persons)
    {
        p_out += "- " + person.name + ": " + where(person.position, base);
        if (base &&
            approachSpeed(person, Vector3::ZERO).value() > COMING_SPEED)
        {
            p_out += ", coming toward you";
        }
        double const age =
            std::max(0.0, (p_input.context.time - person.seen).value());
        p_out += " (seen " + number(age, 1) + " s ago)\n";
    }
}

// -----------------------------------------------------------------------------
//! Writes the atoms the observers say true, with the comment of their
//! predicate.
static void facts(DescribeInput const& p_input, std::string& p_out)
{
    if (p_input.planning == nullptr || p_input.domain == nullptr ||
        p_input.objects == nullptr)
    {
        return;
    }
    std::vector<std::string> lines;
    for (auto const& [name, observer] : p_input.planning->observers())
    {
        auto const predicate = p_input.domain->predicates.find(name);
        if (predicate == p_input.domain->predicates.end())
        {
            continue;
        }
        // Every tuple of objects of the types of the arguments.
        std::vector<std::vector<std::string> const*> choices;
        bool empty = false;
        for (std::string const& type : predicate->second.types)
        {
            auto const found = p_input.objects->find(type);
            if (found == p_input.objects->end() || found->second.empty())
            {
                empty = true;
                break;
            }
            choices.push_back(&found->second);
        }
        if (empty)
        {
            continue;
        }
        std::vector<std::size_t> index(choices.size(), 0U);
        std::string const comment = predicate->second.comment.empty()
                                        ? ""
                                        : ": " + predicate->second.comment;
        while (lines.size() <= p_input.max_facts)
        {
            std::vector<std::string> args;
            for (std::size_t i = 0U; i < choices.size(); ++i)
            {
                args.push_back((*choices[i])[index[i]]);
            }
            if (observer(p_input.context, args) == Truth::True)
            {
                lines.push_back("- " + toPddl(Atom{ name, args }) + comment);
            }
            // Next tuple, as an odometer.
            std::size_t digit = 0U;
            while (digit < index.size() &&
                   ++index[digit] == choices[digit]->size())
            {
                index[digit++] = 0U;
            }
            if (digit == index.size())
            {
                break;
            }
        }
    }
    for (ToldFact const& told : p_input.context.beliefs.getTold())
    {
        lines.push_back("- " + toPddl(Atom{ told.predicate, told.args }) +
                        " (told by " + told.speaker + ")");
    }
    if (lines.empty())
    {
        return;
    }
    p_out += "Facts:\n";
    for (std::size_t i = 0U; i < lines.size() && i < p_input.max_facts; ++i)
    {
        p_out += lines[i] + "\n";
    }
}

// -----------------------------------------------------------------------------
//! Writes the goal, the plan and the skills.
static void activity(DescribeInput const& p_input, std::string& p_out)
{
    std::string text;
    if (PlanExecutor const* planner = p_input.planner)
    {
        PlannerSpec const& spec = planner->spec();
        std::string goal = spec.goal_pddl;
        for (Literal const& literal : spec.goal)
        {
            goal += (goal.empty() ? "" : " and ") + toPddl(literal);
        }
        if (!goal.empty())
        {
            text += "- goal " + goal + ": " + toString(planner->state()) + "\n";
        }
        std::vector<GroundAction> const& plan = planner->plan();
        for (std::size_t i = 0U; i < plan.size(); ++i)
        {
            std::string const status =
                planner->running(i)
                    ? "running"
                    : (i < planner->steps().size()
                           ? toString(planner->steps()[i])
                           : "pending");
            text += "  " + std::to_string(i + 1U) + ". " + toPddl(plan[i]) +
                    ": " + status + "\n";
        }
    }
    if (SkillScheduler const* skills = p_input.skills)
    {
        std::string running;
        for (SkillId id = 0U; id < skills->size(); ++id)
        {
            if (skills->state(id) == SkillState::Running)
            {
                running += (running.empty() ? "" : ", ") + skills->name(id);
            }
        }
        if (!running.empty())
        {
            text += "- running: " + running + "\n";
        }
        std::vector<std::string> ended;
        for (auto it = skills->trace().rbegin();
             it != skills->trace().rend() && ended.size() < p_input.max_events;
             ++it)
        {
            if (it->state != SkillState::Succeeded &&
                it->state != SkillState::Failed &&
                it->state != SkillState::Cancelled)
            {
                continue;
            }
            std::string line = "- " + skills->name(it->skill) + " " +
                               toString(it->state) + " at " +
                               number(it->end.value(), 1) + " s";
            if (!it->failure.why.empty())
            {
                line += ": " + it->failure.why;
            }
            ended.push_back(line);
        }
        for (auto it = ended.rbegin(); it != ended.rend(); ++it)
        {
            text += *it + "\n";
        }
    }
    if (!text.empty())
    {
        p_out += "Activity:\n" + text;
    }
}

// -----------------------------------------------------------------------------
std::string describe(DescribeInput const& p_input)
{
    std::string out = "Hour: " + formatTimeOfDay(p_input.context.time_of_day) +
                      " (" + number(p_input.context.time.value(), 1) +
                      " s since the start).\n";
    objects(p_input, out);
    people(p_input, out);
    facts(p_input, out);
    activity(p_input, out);
    return out;
}

} // namespace robotik
