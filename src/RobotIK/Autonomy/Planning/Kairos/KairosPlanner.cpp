// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The only file that includes Kairos: no Kairos type leaves it.

#include "RobotIK/Autonomy/Planning/PlanningEngine.hpp"

#include <kairos/kairos.hpp>

#include <atomic>
#include <optional>
#include <sstream>
#include <stop_token>
#include <string>
#include <thread>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
//! One line per diagnostic, with the source line under it.
static std::string
describe(std::vector<kairos::Diagnostic> const& p_diagnostics,
         std::string_view p_source)
{
    std::string text;
    for (kairos::Diagnostic const& diagnostic : p_diagnostics)
    {
        text += kairos::to_string(diagnostic, p_source);
        text += '\n';
    }
    return text;
}

// ****************************************************************************
//! @ref PlanningEngine on Kairos.
//!
//! A search started by @ref submit runs in its own thread, with the same
//! options as @ref solve: the plan is the same, only the caller does not
//! wait. The thread reads the domain and writes its answer; nothing else is
//! shared, and @c m_done says when the answer can be read.
// ****************************************************************************
class KairosPlanner final: public PlanningEngine
{
public:

    // -----------------------------------------------------------------------------
    KairosPlanner() = default;

    // -----------------------------------------------------------------------------
    ~KairosPlanner() override
    {
        stop();
    }

    // -----------------------------------------------------------------------------
    std::string load(std::string const& p_domain,
                     std::filesystem::path const& p_file) override
    {
        cancel(); // The search in progress reads the domain.
        m_domain.reset();
        auto parsed = kairos::parse_domain(p_domain, p_file.string());
        if (!parsed)
        {
            std::string const text = describe(parsed.diagnostics(), p_domain);
            return text.empty() ? std::string("invalid domain") : text;
        }
        m_domain.emplace(std::move(parsed.value()));
        return {};
    }

    // -----------------------------------------------------------------------------
    PlanningResult solve(std::string const& p_problem,
                         PlanningOptions const& p_options) override
    {
        return search(p_problem, p_options, {});
    }

#ifndef __EMSCRIPTEN__ // The web page has no threads: it solves in submit().

    // -----------------------------------------------------------------------------
    void submit(std::string p_problem, PlanningOptions p_options) override
    {
        stop();
        m_done = false;
        m_worker = std::jthread(
            [this,
             problem = std::move(p_problem),
             options = std::move(p_options)](std::stop_token p_stop)
            {
                m_found = search(problem, options, std::move(p_stop));
                m_done = true;
            });
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] bool isReady() const override
    {
        return m_done;
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] PlanningResult take() override
    {
        if (m_worker.joinable())
        {
            m_worker.join();
        }
        m_done = false;
        return std::exchange(m_found, PlanningResult{});
    }

    // -----------------------------------------------------------------------------
    void cancel() override
    {
        stop();
        m_done = false;
        m_found = PlanningResult{};
    }

#endif

private:

    // -----------------------------------------------------------------------------
    //! Asks the thread to end and waits for it.
    void stop()
    {
#ifndef __EMSCRIPTEN__
        if (m_worker.joinable())
        {
            m_worker.request_stop();
            m_worker.join();
        }
#endif
    }

    // -----------------------------------------------------------------------------
    //! One search, in the thread that calls it.
    [[nodiscard]] PlanningResult search(std::string const& p_problem,
                                        PlanningOptions const& p_options,
                                        std::stop_token p_stop) const
    {
        PlanningResult result;
        if (!m_domain)
        {
            result.diagnostics = "no domain loaded";
            return result;
        }
        auto problem =
            kairos::parse_problem(p_problem, *m_domain, "problem.pddl");
        if (!problem)
        {
            result.diagnostics = describe(problem.diagnostics(), p_problem);
            return result;
        }

        kairos::SolveOptions options;
        options.timeout = p_options.timeout;
        options.anytime = false;
        options.threads = 1U;
        options.seed = p_options.seed;
        options.search = p_options.search;
        // Silent: what matters comes back as diagnostics and in the report.
        options.log.level = kairos::LogLevel::Error;
        options.log.callback = [](kairos::LogLevel,
                                  kairos::LogChannel,
                                  std::string_view) noexcept {};
        kairos::SolveResult const solved =
            kairos::Planner().solve(*problem, options, std::move(p_stop));

        result.diagnostics = describe(solved.diagnostics, p_problem);
        result.expanded = solved.stats.expanded;
        result.elapsed = Seconds(solved.stats.total_ms / 1000.0);
        switch (solved.status)
        {
            case kairos::Status::Solved:
                result.status = PlanningResult::Status::Solved;
                break;
            case kairos::Status::Unsolvable:
                result.status = PlanningResult::Status::Unsolvable;
                break;
            case kairos::Status::Timeout:
                result.status = PlanningResult::Status::TimedOut;
                break;
            case kairos::Status::Cancelled:
            case kairos::Status::OutOfMemory:
            case kairos::Status::GroundingTooLarge:
            case kairos::Status::NoPlanFound:
                result.status = PlanningResult::Status::NoPlanFound;
                break;
            case kairos::Status::Unsupported:
            case kairos::Status::InvalidInput:
            case kairos::Status::InternalError:
                result.status = PlanningResult::Status::Invalid;
                break;
        }
        std::ostringstream report;
        report << "; status " << kairos::to_string(solved.status) << ", "
               << kairos::to_string(solved.stop_reason) << "\n; "
               << solved.stats.expanded << " expanded, " << solved.stats.atoms
               << " atoms, " << solved.stats.actions << " ground actions, "
               << solved.stats.total_ms << " ms\n";
        if (solved.plan)
        {
            report << kairos::to_string(*solved.plan, kairos::PlanFormat::Ipc);
            for (kairos::PlanStep const& step : solved.plan->steps)
            {
                result.steps.push_back(
                    { step.name, step.args, step.time, step.duration });
            }
        }
        result.report = report.str();
        return result;
    }

    std::optional<kairos::Domain> m_domain;
#ifndef __EMSCRIPTEN__
    //! Answer of the thread, read once @ref m_done is true or it is joined.
    PlanningResult m_found;
    std::atomic<bool> m_done{ false };
    //! Last: stopped and joined before what it uses is destroyed.
    std::jthread m_worker;
#endif
};

// -----------------------------------------------------------------------------
char const* toString(PlanningResult::Status p_status)
{
    switch (p_status)
    {
        case PlanningResult::Status::Solved:
            return "solved";
        case PlanningResult::Status::Unsolvable:
            return "unsolvable";
        case PlanningResult::Status::NoPlanFound:
            return "no plan found";
        case PlanningResult::Status::TimedOut:
            return "timed out";
        case PlanningResult::Status::Invalid:
            return "invalid";
    }
    return "?";
}

// -----------------------------------------------------------------------------
std::unique_ptr<PlanningEngine> makeKairosPlanner()
{
    return std::make_unique<KairosPlanner>();
}

} // namespace robotik
