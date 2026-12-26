// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MethodRunner.hpp
//! What drives the robots of a mission now: a behavior tree, a plan or a
//! GRAFCET, one at a time. Private to the mission.
//!
//! The mission decides when to tick, the supervisor of a role decides which
//! method to run. This class only makes the methods, runs one, and stops it
//! with its skills, so that no caller has to know which kind it is.
//!
//! @par Contract
//! - Promises: one method at a time; the skills of the last one are cancelled
//!   before the next one starts. A pause leaves the method and its skills;
//!   nothing is ticked until @ref robotik::MethodRunner::resume.
//! - Expects: the parts outlive the runner; @ref
//!   robotik::MethodRunner::prepare once the logic gave its observers.
//! - Errors: a file or a goal that does not fit is a @c std::runtime_error
//!   when the method is made, never during the run.
//! - Not real time: it runs at the decisions of the mission, and allocates.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Grafcet/GrafcetController.hpp"
#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Common/Status.hpp"
#include "RobotIK/Common/TreeTypes.hpp"
#include "RobotIK/Mission/MissionSpec.hpp"

#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Makes and runs the methods of a mission (see the file comment).
//!
//! @code
//! runner.runTree(runner.makeTree(file, { { "cube", "red_cube" } }));
//! while (runner.tick() == robotik::Status::RUNNING)
//!     skills.update(context, robots);
//! @endcode
// ****************************************************************************
class MethodRunner
{
public:

    //! What the methods use; owned by the mission.
    struct Parts
    {
        MissionSpec const& spec; //!< Settings of the planner...
        std::vector<PlanningEntity> const& entities; //!< Objects.
        PlanningDomain const& planning; //!< Observers and bindings.
        CellContext const& context;     //!< Beliefs and time.
        bt::NodeFactory& factory;       //!< Nodes of the trees.
        SkillScheduler& skills;         //!< Runs the skills.
        TreeClock clock;                //!< Clock of the mission.
    };

    using Arguments = std::map<std::string, std::string, std::less<>>;

    explicit MethodRunner(Parts p_parts);
    ~MethodRunner();

    // -------------------------------------------------------------------------
    //! Checks the setting of the planner, if there is one: domain, rules,
    //! observers, bindings. From then on @ref getKnowledge answers, whether a
    //! plan runs or not.
    //! @throws std::runtime_error that lists what is wrong.
    // -------------------------------------------------------------------------
    void prepare();

    //! @return An executor for this goal, checked, not started.
    [[nodiscard]] std::unique_ptr<PlanExecutor>
    makePlan(PlannerSpec const& p_spec);
    //! @param p_strict Refuses an argument that the tree does not use.
    [[nodiscard]] std::unique_ptr<bt::Tree>
    makeTree(std::filesystem::path const& p_file,
             Arguments const& p_arguments,
             bool p_strict = false);
    [[nodiscard]] std::unique_ptr<GrafcetController>
    makeGrafcet(GrafcetSpec const& p_spec);

    //! Leaves the method in progress and runs this one.
    void runPlan(std::unique_ptr<PlanExecutor> p_plan);
    //! @copydoc runPlan()
    void runTree(std::unique_ptr<bt::Tree> p_tree);
    //! @copydoc runPlan()
    void runGrafcet(std::unique_ptr<GrafcetController> p_grafcet);

    // -------------------------------------------------------------------------
    //! One decision of the method.
    //! @return @c IDLE without a method, or during a pause.
    // -------------------------------------------------------------------------
    Status tick();

    //! Forgets the method and cancels its skills.
    void drop();

    //! Starts the method again from its beginning (a new run). Ends a pause.
    void reset(Seed p_seed);

    //! Cancels the skills and ticks no more; the method stays.
    void pause();
    //! Goes on: a tree from its root, a plan made again, a GRAFCET from its
    //! step. No effect without a pause.
    void resume()
    {
        m_paused = false;
    }
    //! @return True between @ref pause and @ref resume.
    [[nodiscard]] bool isPaused() const
    {
        return m_paused;
    }

    //! @return True when there is nothing to tick.
    [[nodiscard]] bool isEmpty() const
    {
        return !m_plan && !m_tree && !m_grafcet;
    }

    //! Adds @c planner.* and @c grafcet.*.
    void measure(Metrics& p_metrics) const;

    //! @return What the robot believes, as facts of the domain; null without
    //!   a planner.
    [[nodiscard]] Knowledge const* getKnowledge() const;

    //! @return The plan in progress, or null.
    [[nodiscard]] PlanExecutor* getPlan() const
    {
        return m_plan.get();
    }

    //! @return The GRAFCET in progress, or null.
    [[nodiscard]] GrafcetController* getGrafcet() const
    {
        return m_grafcet.get();
    }

    //! @return The tree in progress, the one of a plan included, or null.
    [[nodiscard]] bt::Tree const* getTree() const;

private:

    Parts m_parts;
    Seed m_seed{};                            //!< Given to the plans.
    bool m_paused = false;                    //!< See @ref pause.
    std::shared_ptr<PlanningEngine> m_engine; //!< One for every goal.
    std::filesystem::path m_engine_domain;    //!< Domain of @ref m_engine.
    std::shared_ptr<RuleBook> m_rules;        //!< Rules read, or null.
    std::vector<std::filesystem::path> m_rule_files; //!< Of @ref m_rules.
    //! Never plans: it holds the domain, the objects and the observers, to
    //! say whether a literal is true. Null before @ref prepare.
    std::unique_ptr<PlanExecutor> m_judge;
    std::unique_ptr<PlanExecutor> m_plan;
    std::unique_ptr<bt::Tree> m_tree;
    std::unique_ptr<GrafcetController> m_grafcet;
};

} // namespace robotik
