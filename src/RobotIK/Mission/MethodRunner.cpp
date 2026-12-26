// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "MethodRunner.hpp"

#include "TreeFile.hpp"

#include "RobotIK/Autonomy/BeliefQueries.hpp"
#include "RobotIK/Autonomy/Planning/PlanningEngine.hpp"
#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"

#include <stdexcept>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
MethodRunner::MethodRunner(Parts p_parts) : m_parts(std::move(p_parts)) {}

// -----------------------------------------------------------------------------
MethodRunner::~MethodRunner() = default;

// -----------------------------------------------------------------------------
void MethodRunner::prepare()
{
    if (!m_parts.spec.controller.planner)
    {
        return;
    }
    PlannerSpec spec = *m_parts.spec.controller.planner;
    if (spec.goal.empty())
    {
        spec.method = PlannerMethod::Search; // The others start from a goal.
    }
    m_judge = makePlan(spec);
}

// -----------------------------------------------------------------------------
std::unique_ptr<PlanExecutor> MethodRunner::makePlan(PlannerSpec const& p_spec)
{
    bool const same_domain = m_engine && m_engine_domain == p_spec.domain;
    if (!same_domain)
    {
        m_engine = makeKairosPlanner();
        m_engine_domain = p_spec.domain;
    }
    // The rules were checked against the domain.
    if (!same_domain || m_rule_files != p_spec.rules)
    {
        m_rules.reset();
    }
    auto plan = std::make_unique<PlanExecutor>(p_spec,
                                               m_parts.entities,
                                               m_parts.planning,
                                               m_parts.spec.id,
                                               m_parts.factory,
                                               m_parts.skills,
                                               m_engine,
                                               m_rules);
    plan->clock(m_parts.clock);
    plan->maxAge(m_parts.spec.perception.max_age);
    m_rules = plan->getRules();
    m_rule_files = p_spec.rules;
    return plan;
}

// -----------------------------------------------------------------------------
std::unique_ptr<bt::Tree>
MethodRunner::makeTree(std::filesystem::path const& p_file,
                       Arguments const& p_arguments,
                       bool p_strict)
{
    // The conditions written as text read the beliefs of the team.
    CellContext const& context = m_parts.context;
    BeliefThresholds thresholds;
    thresholds.max_age = m_parts.spec.perception.max_age;
    Result<std::unique_ptr<bt::Tree>> loaded = loadTreeFile(
        p_file,
        { .factory = m_parts.factory,
          .skills = m_parts.skills,
          .vocabulary = beliefVocabulary(context, thresholds),
          .metrics = [&context] { return beliefMetrics(context); } },
        p_arguments,
        p_strict);
    if (!loaded)
    {
        throw std::runtime_error(loaded.error());
    }
    std::unique_ptr<bt::Tree> tree = loaded.take();
    tree->clock(m_parts.clock);
    return tree;
}

// -----------------------------------------------------------------------------
std::unique_ptr<GrafcetController>
MethodRunner::makeGrafcet(GrafcetSpec const& p_spec)
{
    auto loaded =
        GrafcetController::load(p_spec,
                                m_parts.skills,
                                m_parts.planning,
                                m_judge ? &m_judge->getKnowledge() : nullptr);
    if (!loaded)
    {
        throw std::runtime_error("GRAFCET: " + loaded.error());
    }
    return loaded.take();
}

// -----------------------------------------------------------------------------
void MethodRunner::runPlan(std::unique_ptr<PlanExecutor> p_plan)
{
    drop();
    p_plan->reset(m_seed);
    m_plan = std::move(p_plan);
}

// -----------------------------------------------------------------------------
void MethodRunner::runTree(std::unique_ptr<bt::Tree> p_tree)
{
    drop();
    m_tree = std::move(p_tree);
}

// -----------------------------------------------------------------------------
void MethodRunner::runGrafcet(std::unique_ptr<GrafcetController> p_grafcet)
{
    drop();
    m_grafcet = std::move(p_grafcet);
}

// -----------------------------------------------------------------------------
Status MethodRunner::tick()
{
    return m_paused    ? Status::IDLE
           : m_plan    ? m_plan->tick(m_parts.context)
           : m_tree    ? toStatus(m_tree->tick())
           : m_grafcet ? m_grafcet->tick(m_parts.context)
                       : Status::IDLE;
}

// -----------------------------------------------------------------------------
void MethodRunner::drop()
{
    m_plan.reset(); // It cancels its skills.
    if (m_tree)
    {
        m_tree->halt();
        m_tree.reset();
    }
    if (m_grafcet)
    {
        m_grafcet->cancel();
        m_grafcet.reset();
    }
}

// -----------------------------------------------------------------------------
void MethodRunner::pause()
{
    m_paused = true;
    if (m_plan)
    {
        m_plan->cancel();
    }
    if (m_tree)
    {
        m_tree->halt();
    }
    if (m_grafcet)
    {
        m_grafcet->cancel();
    }
}

// -----------------------------------------------------------------------------
void MethodRunner::reset(Seed p_seed)
{
    m_seed = p_seed;
    m_paused = false;
    if (m_plan)
    {
        m_plan->reset(p_seed);
    }
    if (m_grafcet)
    {
        m_grafcet->reset();
    }
}

// -----------------------------------------------------------------------------
bt::Tree const* MethodRunner::getTree() const
{
    return m_plan ? m_plan->tree() : m_tree.get();
}

// -----------------------------------------------------------------------------
Knowledge const* MethodRunner::getKnowledge() const
{
    return m_plan    ? &m_plan->getKnowledge()
           : m_judge ? &m_judge->getKnowledge()
                     : nullptr;
}

// -----------------------------------------------------------------------------
void MethodRunner::measure(Metrics& p_metrics) const
{
    if (m_plan)
    {
        p_metrics.set("planner.plans",
                      static_cast<double>(m_plan->history().size()));
        p_metrics.set("planner.replans",
                      static_cast<double>(m_plan->replans()));
        p_metrics.set("planner.steps",
                      static_cast<double>(m_plan->plan().size()));
        p_metrics.set("planner.done", static_cast<double>(m_plan->done()));
    }
    if (m_grafcet)
    {
        p_metrics.set("grafcet.firings",
                      static_cast<double>(m_grafcet->countFirings()));
    }
}

} // namespace robotik
