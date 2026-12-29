// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PainterSkills.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include <numbers>

namespace painter
{

// -----------------------------------------------------------------------------
//! Advances along a polyline, one MoveTCP step at a time.
static robotik::Status follow(std::vector<robotik::Pose> const& p_path,
                              std::size_t& p_index,
                              robotik::MoveTCPSkill& p_move,
                              robotik::RobotContext& p_context,
                              robotik::Seconds p_dt)
{
    if (p_index >= p_path.size())
    {
        return robotik::Status::SUCCESS;
    }
    // A brush passes through the points of a stroke; it stops at the last.
    double const speed = p_index + 1U < p_path.size()
                             ? std::numeric_limits<double>::infinity()
                             : robotik::SETTLED_SPEED;
    p_move.setSettlingSpeed(robotik::AngularVelocity(speed),
                            robotik::LinearVelocity(speed));
    robotik::Status const status = p_move.tick(p_context, p_dt);
    if (status == robotik::Status::RUNNING)
    {
        return status;
    }
    if (status == robotik::Status::FAILURE)
    {
        return status;
    }
    ++p_index;
    if (p_index >= p_path.size())
    {
        return robotik::Status::SUCCESS;
    }
    p_move.setGoal(p_path[p_index]);
    return robotik::Status::RUNNING;
}

//! One stroke of the painter: dip, mark or rinse.
enum class Gesture
{
    Dip,
    Mark,
    Rinse,
};

//! Behavior-tree leaf that plays one painter gesture.
class GestureNode final: public bt::CallbackLeaf
{
public:

    // -----------------------------------------------------------------------------
    GestureNode(robotik::SkillScheduler& p_scheduler,
                robotik::SkillId p_id,
                Gesture p_gesture)
        : CallbackLeaf([]() noexcept { return bt::Status::FAILURE; }),
          m_scheduler(p_scheduler),
          m_id(p_id),
          m_gesture(p_gesture)
    {
    }

    // -----------------------------------------------------------------------------
    void fillConfig(bt::NodeConfig& p_config) const override
    {
        GestureNode* self = const_cast<GestureNode*>(this);
        p_config.callback = [self]() { return self->onTick(); };
        p_config.on_reset = [self]()
        {
            if (self->m_run != robotik::NO_RUN)
            {
                self->m_scheduler.cancel(self->m_run);
                self->m_run = robotik::NO_RUN;
            }
        };
    }

private:

    // -----------------------------------------------------------------------------
    bt::Status onTick()
    {
        if (m_run == robotik::NO_RUN)
        {
            if (m_gesture != Gesture::Rinse)
            {
                auto const color = blackboard()
                                       ? blackboard()->get<std::string>("color")
                                       : std::nullopt;
                if (!color || color->empty())
                {
                    return bt::Status::FAILURE;
                }
                if (m_gesture == Gesture::Dip)
                {
                    dynamic_cast<DipSkill&>(m_scheduler.skill(m_id))
                        .use(*color);
                }
                else
                {
                    dynamic_cast<MarkSkill&>(m_scheduler.skill(m_id))
                        .use(*color);
                }
            }
            m_run = m_scheduler.request(m_id);
            return bt::Status::RUNNING;
        }
        switch (m_scheduler.state(m_run))
        {
            case robotik::SkillState::Idle:
            case robotik::SkillState::Waiting:
            case robotik::SkillState::Running:
            case robotik::SkillState::Stopping:
                return bt::Status::RUNNING;
            case robotik::SkillState::Succeeded:
                m_run = robotik::NO_RUN;
                return bt::Status::SUCCESS;
            case robotik::SkillState::Failed:
            case robotik::SkillState::Cancelled:
                m_run = robotik::NO_RUN;
                return bt::Status::FAILURE;
        }
        return bt::Status::FAILURE;
    }

    robotik::SkillScheduler& m_scheduler;
    robotik::SkillId m_id = robotik::NO_SKILL;
    Gesture m_gesture = Gesture::Dip;
    //! Ticket of the run this node asked for, or NO_RUN.
    robotik::RunId m_run{};
};

// -----------------------------------------------------------------------------
DipSkill::DipSkill(Stroke& p_stroke) : m_stroke(&p_stroke) {}

// -----------------------------------------------------------------------------
void DipSkill::use(std::string p_color)
{
    m_color = std::move(p_color);
}

// -----------------------------------------------------------------------------
void DipSkill::reset()
{
    m_path.clear();
    m_index = 0;
    m_ready = false;
    m_move.reset();
    m_stroke->painting = false;
}

// -----------------------------------------------------------------------------
robotik::Status DipSkill::tick(robotik::RobotContext& p_context,
                               robotik::Seconds p_dt)
{
    if (!m_ready)
    {
        robotik::WorldObject const* pot = p_context.beliefs.find(m_color);
        if (pot == nullptr)
        {
            return fail("unknown_object", m_color + " is not in the beliefs");
        }
        robotik::Quaternion const down = brushDown();
        double const top = robotik::top(*pot).value();
        m_path = {
            { { pot->position.x, pot->position.y, top + 0.20 }, down },
            { { pot->position.x, pot->position.y, top - 0.01 }, down },
            { { pot->position.x, pot->position.y, top + 0.20 }, down },
        };
        m_move = robotik::MoveTCPSkill(
            {},
            m_path.front(),
            robotik::JointTolerance{ .angle = robotik::Radians(2e-2) });
        m_ready = true;
    }
    robotik::Status const status =
        follow(m_path, m_index, m_move, p_context, p_dt);
    if (status == robotik::Status::FAILURE)
    {
        return fail(m_move.failure());
    }
    if (status == robotik::Status::SUCCESS)
    {
        m_stroke->brush = m_color;
    }
    return status;
}

// -----------------------------------------------------------------------------
void DipSkill::cancel(robotik::RobotContext& p_context)
{
    m_stroke->painting = false;
    m_move.cancel(p_context);
}

// -----------------------------------------------------------------------------
MarkSkill::MarkSkill(Stroke& p_stroke, Strokes p_strokes, Settings p_settings)
    : m_stroke(&p_stroke),
      m_strokes(std::move(p_strokes)),
      m_settings(p_settings)
{
}

// -----------------------------------------------------------------------------
void MarkSkill::use(std::string p_color)
{
    m_color = std::move(p_color);
    m_stroke->color = m_color;
}

// -----------------------------------------------------------------------------
void MarkSkill::reset()
{
    m_path.clear();
    m_index = 0;
    m_ready = false;
    m_move.reset();
    m_stroke->painting = false;
}

// -----------------------------------------------------------------------------
//! Always include the endpoint, even for a rotation in place.
static std::size_t segmentSteps(double p_length, double p_step)
{
    if (!(p_step > 0.0))
    {
        return 1U;
    }
    auto const count = static_cast<std::size_t>(std::ceil(p_length / p_step));
    return std::max<std::size_t>(1U, count);
}

// -----------------------------------------------------------------------------
//! Expand the stroke once and prime the first move.
void MarkSkill::prepareStroke(std::vector<robotik::Pose> const& p_points)
{
    // Straight lines in Cartesian space: cut each segment into small
    // steps, each one solved by IK.
    m_path.assign(1U, p_points.front());
    for (std::size_t i = 1; i < p_points.size(); ++i)
    {
        robotik::Vector3 const from = p_points[i - 1].position;
        robotik::Vector3 const to = p_points[i].position;
        double const length = (to - from).norm();
        auto const steps = segmentSteps(length, m_settings.step.value());
        for (std::size_t k = 1; k <= steps; ++k)
        {
            double const t =
                static_cast<double>(k) / static_cast<double>(steps);
            m_path.push_back(robotik::Pose{ from + (to - from) * t,
                                            p_points[i].rotation });
        }
        // The approach and retreat waypoints bound the painted interval.
        if (i == 1U)
        {
            m_paint_begin = m_path.size() - steps;
        }
        if (i + 2U == p_points.size())
        {
            m_paint_end = m_path.size() - 1U;
        }
    }
    m_move = robotik::MoveTCPSkill(
        {},
        m_path.front(),
        robotik::JointTolerance{ .angle = m_settings.tolerance });
    m_stroke->color = m_color;
    m_ready = true;
}

// -----------------------------------------------------------------------------
robotik::Status MarkSkill::tick(robotik::RobotContext& p_context,
                                robotik::Seconds p_dt)
{
    if (!m_ready)
    {
        auto const stroke = m_strokes.find(m_color);
        if (stroke == m_strokes.end() || stroke->second.size() < 3U)
        {
            return fail("no_stroke", "no stroke of " + m_color + " to paint");
        }
        prepareStroke(stroke->second);
    }
    // The first point approaches, the last one leaves: the brush paints in
    // between.
    m_stroke->painting = m_index >= m_paint_begin && m_index <= m_paint_end;
    robotik::Status const status =
        follow(m_path, m_index, m_move, p_context, p_dt);
    if (status != robotik::Status::RUNNING)
    {
        m_stroke->painting = false;
    }
    if (status == robotik::Status::FAILURE)
    {
        return fail(m_move.failure());
    }
    if (status == robotik::Status::SUCCESS)
    {
        m_stroke->painted.insert(m_color);
    }
    return status;
}

// -----------------------------------------------------------------------------
void MarkSkill::cancel(robotik::RobotContext& p_context)
{
    m_stroke->painting = false;
    m_move.cancel(p_context);
}

// -----------------------------------------------------------------------------
RinseSkill::RinseSkill(Stroke& p_stroke) : m_stroke(&p_stroke) {}

// -----------------------------------------------------------------------------
void RinseSkill::reset()
{
    m_path.clear();
    m_index = 0;
    m_ready = false;
    m_move.reset();
    m_stroke->painting = false;
}

// -----------------------------------------------------------------------------
robotik::Status RinseSkill::tick(robotik::RobotContext& p_context,
                                 robotik::Seconds p_dt)
{
    if (!m_ready)
    {
        robotik::WorldObject const* water = p_context.beliefs.find("water");
        if (water == nullptr)
        {
            return fail("unknown_object", "water is not in the beliefs");
        }
        robotik::Quaternion const down = brushDown();
        double const x = water->position.x;
        double const y = water->position.y;
        double const wet = top(*water).value() - 0.01;
        m_path.push_back({ { x, y, top(*water).value() + 0.18 }, down });
        constexpr int STEPS = 8;
        for (int turn = 0; turn < 2; ++turn)
        {
            for (int i = 0; i < STEPS; ++i)
            {
                double const angle =
                    (turn * STEPS + i) * (2.0 * std::numbers::pi / STEPS);
                m_path.push_back({ { x + 0.02 * std::cos(angle),
                                     y + 0.02 * std::sin(angle),
                                     wet },
                                   down });
            }
        }
        m_path.push_back({ { x, y, top(*water).value() + 0.18 }, down });
        m_move = robotik::MoveTCPSkill(
            {},
            m_path.front(),
            robotik::JointTolerance{ .angle = robotik::Radians(2e-2) });
        m_ready = true;
    }
    robotik::Status const status =
        follow(m_path, m_index, m_move, p_context, p_dt);
    if (status == robotik::Status::FAILURE)
    {
        return fail(m_move.failure());
    }
    if (status == robotik::Status::SUCCESS)
    {
        m_stroke->brush.clear();
    }
    return status;
}

// -----------------------------------------------------------------------------
void RinseSkill::cancel(robotik::RobotContext& p_context)
{
    m_move.cancel(p_context);
}

// -----------------------------------------------------------------------------
void registerNodes(bt::NodeFactory& p_factory,
                   robotik::SkillScheduler& p_scheduler)
{
    auto bind = [&](char const* p_node, char const* p_skill, Gesture p_gesture)
    {
        p_factory.registerNode(
            p_node,
            [&p_scheduler, name = std::string(p_skill), p_gesture]()
            {
                return std::make_unique<GestureNode>(
                    p_scheduler, p_scheduler.find(name), p_gesture);
            });
    };
    bind("Dip", "dip", Gesture::Dip);
    bind("Mark", "mark", Gesture::Mark);
    bind("Rinse", "rinse", Gesture::Rinse);
}

} // namespace painter
