// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The only file that includes Kairos: no Kairos type leaves it.

#include "RobotIK/Autonomy/Planning/PlanningEngine.hpp"
#include "RobotIK/Common/Os.hpp"

#include <kairos/kairos.hpp>

#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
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

// -----------------------------------------------------------------------------
//! One search, in the thread that calls it.
static PlanningResult search(kairos::Domain const* p_domain,
                             std::string const& p_problem,
                             PlanningOptions const& p_options,
                             std::stop_token p_stop)
{
    PlanningResult result;
    if (p_domain == nullptr)
    {
        result.diagnostics = "no domain loaded";
        return result;
    }
    auto problem = kairos::parse_problem(p_problem, *p_domain, "problem.pddl");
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
    options.log.callback =
        [](kairos::LogLevel, kairos::LogChannel, std::string_view) noexcept {};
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
        case kairos::Status::NoPlanFound:
            result.status = PlanningResult::Status::NoPlanFound;
            break;
        case kairos::Status::Cancelled:
        case kairos::Status::OutOfMemory:
        case kairos::Status::GroundingTooLarge:
            result.status = PlanningResult::Status::GaveUp;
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

// ****************************************************************************
//! @ref PlanningEngine on Kairos.
//!
//! @ref solve searches in the thread of the caller. @ref submit gives the
//! search to one worker thread, started at the first request and kept: a
//! robot that changes its mind often does not start a thread each time. Each
//! request has a number; the worker keeps an answer only when its number is
//! still the last one. So a cancelled search, which needs some tenths of a
//! second to notice it on a large problem, never makes the robot wait.
//!
//! Shared between the two threads, under @c m_mutex: the request that waits,
//! the answer, the numbers. The domain is never changed, only replaced.
// ****************************************************************************
class KairosPlanner final: public PlanningEngine
{
public:

    // -----------------------------------------------------------------------------
    KairosPlanner() = default;

    // -----------------------------------------------------------------------------
    ~KairosPlanner() override
    {
        // The worker, last member, is then joined first.
        cancel();
    }

    // -----------------------------------------------------------------------------
    std::string load(std::string const& p_domain,
                     std::filesystem::path const& p_file) override
    {
        if (m_domain != nullptr && p_domain == m_text)
        {
            return {}; // The next goal of the same robot.
        }
        cancel();
        m_domain.reset();
        auto parsed = kairos::parse_domain(p_domain, p_file.string());
        if (!parsed)
        {
            std::string const text = describe(parsed.diagnostics(), p_domain);
            return text.empty() ? std::string("invalid domain") : text;
        }
        m_domain =
            std::make_shared<kairos::Domain const>(std::move(parsed.value()));
        m_text = p_domain;
        return {};
    }

    // -----------------------------------------------------------------------------
    PlanningResult solve(std::string const& p_problem,
                         PlanningOptions const& p_options) override
    {
        return search(m_domain.get(), p_problem, p_options, {});
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] bool
    isValid(std::string const& p_problem,
            std::vector<GroundAction> const& p_steps) const override
    {
        kairos::Plan plan;
        for (GroundAction const& step : p_steps)
        {
            kairos::PlanStep one;
            one.time = step.start;
            one.duration = step.duration;
            one.name = step.name;
            one.args = step.args;
            plan.temporal = plan.temporal || step.duration > 0.0;
            plan.steps.push_back(std::move(one));
        }
        return kairos::validate_plan(m_text, p_problem, plan).valid();
    }

    // -----------------------------------------------------------------------------
    void submit(std::string p_problem, PlanningOptions p_options) override
    {
        if (!os::hasThreads())
        {
            m_answer = solve(p_problem, p_options);
            return;
        }
        {
            std::lock_guard const lock(m_mutex);
            drop();
            m_waiting = Request{ m_last,
                                 m_domain,
                                 std::move(p_problem),
                                 std::move(p_options),
                                 std::stop_source() };
        }
        if (!m_worker.joinable())
        {
            m_worker = std::jthread([this](std::stop_token const& p_stop)
                                    { work(p_stop); });
        }
        m_changed.notify_all();
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] bool isReady() const override
    {
        std::lock_guard const lock(m_mutex);
        return m_answer.has_value();
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] PlanningResult take() override
    {
        std::unique_lock lock(m_mutex);
        if (!m_waiting && !m_running && !m_answer)
        {
            return {}; // Nothing was asked.
        }
        m_changed.wait(lock, [this] { return m_answer.has_value(); });
        PlanningResult answer = std::move(*m_answer);
        m_answer.reset();
        return answer;
    }

    // -----------------------------------------------------------------------------
    void cancel() override
    {
        std::lock_guard const lock(m_mutex);
        drop();
    }

private:

    //! A search asked for.
    struct Request
    {
        std::uint64_t number = 0U;
        std::shared_ptr<kairos::Domain const> domain;
        std::string problem;
        PlanningOptions options;
        std::stop_source stop;
    };

    // -----------------------------------------------------------------------------
    //! Forgets the request and the answer, with @c m_mutex held. The search
    //! that runs is told to stop; its answer has an old number.
    void drop()
    {
        ++m_last;
        m_waiting.reset();
        m_answer.reset();
        if (m_running)
        {
            m_running->request_stop();
            m_running.reset();
        }
    }

    // -----------------------------------------------------------------------------
    //! The worker: one search after the other until @p p_stop.
    void work(std::stop_token const& p_stop)
    {
        std::unique_lock lock(m_mutex);
        while (m_changed.wait(
            lock, p_stop, [this] { return m_waiting.has_value(); }))
        {
            Request const request = std::move(*m_waiting);
            m_waiting.reset();
            m_running = request.stop;
            lock.unlock();
            PlanningResult found = search(request.domain.get(),
                                          request.problem,
                                          request.options,
                                          request.stop.get_token());
            lock.lock();
            if (request.number == m_last)
            {
                m_answer = std::move(found);
                m_running.reset();
                m_changed.notify_all();
            }
        }
    }

    mutable std::mutex m_mutex;
    //! A request or an answer came.
    std::condition_variable_any m_changed;
    //! Not started yet.
    std::optional<Request> m_waiting;
    //! Stops the search of the last request, while the worker runs it.
    std::optional<std::stop_source> m_running;
    //! Answer to the last request.
    std::optional<PlanningResult> m_answer;
    //! Number of the last request: an answer with another one is dropped.
    std::uint64_t m_last = 0U;
    std::shared_ptr<kairos::Domain const> m_domain;
    //! Text of @c m_domain.
    std::string m_text;
    //! Last: joined before what it uses is destroyed.
    std::jthread m_worker;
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
        case PlanningResult::Status::GaveUp:
            return "gave up";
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
