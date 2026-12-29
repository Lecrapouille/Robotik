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
//!   robotik::MethodRunner::prepare once the logic gave its bindings.
//! - Errors: a file that does not fit is a @c std::runtime_error when the
//!   method is made, a goal that does not fit a @c Result; never a surprise
//!   during the run.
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
#include <span>
#include <string>
#include <vector>

namespace robotik
{

struct TreeNames;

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
        MissionSpec const& spec;        //!< Settings of the planner...
        PlanningDomain const& planning; //!< Bindings of the actions.
        CellContext const& context;     //!< Beliefs and time.
        bt::NodeFactory& factory;       //!< Nodes of the trees.
        SkillScheduler& skills;         //!< Runs the skills.
        TreeClock clock;                //!< Clock of the mission.
    };

    using Arguments = std::map<std::string, std::string, std::less<>>;

    explicit MethodRunner(Parts p_parts);
    ~MethodRunner();

    // -------------------------------------------------------------------------
    //! Makes the planner of a mission that has goals: one for all of them.
    //! @param p_knowledge What the robot knows, or null; it outlives the
    //!   runner.
    //! @throws std::runtime_error that lists the actions nothing runs.
    // -------------------------------------------------------------------------
    void prepare(Knowledge const* p_knowledge);

    // -------------------------------------------------------------------------
    //! Checks a tree for several objects, without making it for each one.
    //! @throws std::runtime_error that names what one of them misses.
    // -------------------------------------------------------------------------
    void checkTree(std::filesystem::path const& p_file,
                   std::span<Arguments const> p_arguments);

    //! @param p_strict Refuses an argument that the tree does not use.
    [[nodiscard]] std::unique_ptr<bt::Tree>
    makeTree(std::filesystem::path const& p_file,
             Arguments const& p_arguments,
             bool p_strict = false);
    [[nodiscard]] std::unique_ptr<GrafcetController>
    makeGrafcet(GrafcetSpec const& p_spec);

    //! Leaves the method in progress and plans for this goal.
    //! @return Why it cannot be a goal; then nothing runs.
    Result<void> runPlan(Goal const& p_goal);
    //! Leaves the method in progress and runs this one.
    void runTree(std::unique_ptr<bt::Tree> p_tree);
    //! @copydoc runTree()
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

    //! @return True when neither a tree nor a GRAFCET is in progress.
    [[nodiscard]] bool isEmpty() const
    {
        return !m_tree && !m_grafcet;
    }

    //! Adds @c planner.* and @c grafcet.*.
    void measure(Metrics& p_metrics) const;

    //! @return The planner, or null when the mission has no goals. Its state
    //!   is @c Idle when it does not drive the robots.
    [[nodiscard]] PlanExecutor* getPlanner() const
    {
        return m_planner.get();
    }

    //! @return The GRAFCET in progress, or null.
    [[nodiscard]] GrafcetController* getGrafcet() const
    {
        return m_grafcet.get();
    }

    //! @return The tree in progress, the one of a plan included, or null.
    [[nodiscard]] bt::Tree const* getTree() const;

private:

    //! @return What a tree file may name, now.
    [[nodiscard]] TreeNames getTreeNames() const;

    Parts m_parts;
    Knowledge const* m_knowledge = nullptr; //!< See @ref prepare.
    Seed m_seed{};                          //!< Given to the plans.
    bool m_paused = false;                  //!< See @ref pause.
    std::unique_ptr<PlanExecutor> m_planner;
    std::unique_ptr<bt::Tree> m_tree;
    std::unique_ptr<GrafcetController> m_grafcet;
};

} // namespace robotik
