// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "MethodRunner.hpp"

#include "TreeFile.hpp"

#include "RobotIK/Autonomy/BeliefQueries.hpp"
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
void MethodRunner::prepare(Knowledge const* p_knowledge)
{
    m_knowledge = p_knowledge;
    if (p_knowledge != nullptr && hasGoals(m_parts.spec))
    {
        m_planner = std::make_unique<PlanExecutor>(m_parts.spec.planner,
                                                   *p_knowledge,
                                                   m_parts.planning,
                                                   m_parts.factory,
                                                   m_parts.skills);
    }
}

// -----------------------------------------------------------------------------
TreeNames MethodRunner::getTreeNames() const
{
    // The conditions written as text read the beliefs of the team.
    CellContext const& context = m_parts.context;
    BeliefThresholds thresholds;
    thresholds.max_age = m_parts.spec.perception.max_age;
    return { .factory = m_parts.factory,
             .skills = m_parts.skills,
             .vocabulary = beliefVocabulary(context, thresholds),
             .metrics = [&context] { return beliefMetrics(context); } };
}

// -----------------------------------------------------------------------------
void MethodRunner::checkTree(std::filesystem::path const& p_file,
                             std::span<Arguments const> p_arguments)
{
    if (Result<void> const checked =
            checkTreeFile(p_file, getTreeNames(), p_arguments);
        !checked)
    {
        throw std::runtime_error(checked.error());
    }
}

// -----------------------------------------------------------------------------
std::unique_ptr<bt::Tree>
MethodRunner::makeTree(std::filesystem::path const& p_file,
                       Arguments const& p_arguments,
                       bool p_strict)
{
    std::unique_ptr<bt::Tree> tree = robotik::require(
        loadTreeFile(p_file, getTreeNames(), p_arguments, p_strict));
    tree->clock(m_parts.clock);
    return tree;
}

// -----------------------------------------------------------------------------
std::unique_ptr<GrafcetController>
MethodRunner::makeGrafcet(GrafcetSpec const& p_spec)
{
    auto loaded = GrafcetController::load(
        p_spec, m_parts.skills, m_parts.planning, m_knowledge);
    if (!loaded)
    {
        throw std::runtime_error("GRAFCET: " + loaded.error());
    }
    return loaded.take();
}

// -----------------------------------------------------------------------------
Result<void> MethodRunner::runPlan(Goal const& p_goal)
{
    drop();
    return m_planner->start(p_goal, m_seed);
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
           : m_tree    ? toStatus(m_tree->tick())
           : m_grafcet ? m_grafcet->tick(m_parts.context)
           : m_planner ? m_planner->tick(m_parts.context)
                       : Status::IDLE;
}

// -----------------------------------------------------------------------------
void MethodRunner::drop()
{
    if (m_planner)
    {
        m_planner->stop();
    }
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
    if (m_planner)
    {
        m_planner->cancel();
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
    if (m_grafcet)
    {
        m_grafcet->reset();
    }
}

// -----------------------------------------------------------------------------
bt::Tree const* MethodRunner::getTree() const
{
    return m_tree ? m_tree.get() : m_planner ? m_planner->tree() : nullptr;
}

// -----------------------------------------------------------------------------
void MethodRunner::measure(Metrics& p_metrics) const
{
    if (m_planner)
    {
        p_metrics.set("planner.plans",
                      static_cast<double>(m_planner->history().size()));
        p_metrics.set("planner.replans",
                      static_cast<double>(m_planner->replans()));
        p_metrics.set("planner.steps",
                      static_cast<double>(m_planner->plan().size()));
        p_metrics.set("planner.done", static_cast<double>(m_planner->done()));
    }
    if (m_grafcet)
    {
        p_metrics.set("grafcet.firings",
                      static_cast<double>(m_grafcet->countFirings()));
    }
}

} // namespace robotik
