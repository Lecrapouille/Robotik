// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PeriodicThread.hpp
//! Calls the same work again and again at a fixed period, in a thread of its
//! own: the motors, an IMU, an estimator.
//!
//! Each of them needs the same mechanics: start, wait for the next instant,
//! count what is late, stop. They are here once, and the work knows nothing
//! about threads.
//!
//! @par Contract
//! - Promises: no lock and no allocation between two calls. A call that is
//!   too long delays the next one; the periods missed are not made up.
//! - Expects: @c start and @c stop come from one thread, not from the work.
//! - Errors: a period that is not positive is a mistake in the code
//!   (@c std::invalid_argument).
//! - Real time: the operating system decides when the thread runs. Give it a
//!   real-time priority in @ref robotik::PeriodicThread::Settings::on_start.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Raise.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <stdexcept>
#include <thread>
#include <utility>

namespace robotik
{

// ****************************************************************************
//! A thread that works at a fixed period (see the file comment).
//!
//! One thread is one rhythm, not one device: what shares a bus or must keep
//! an order goes in the same work, one line after the other.
//!
//! @code
//! robotik::PeriodicThread thread;
//! thread.start({ .period = 0.0025_s },
//!              [&](robotik::Seconds p_elapsed) noexcept
//!              {
//!                  imu.read();
//!                  filter.predict(imu, p_elapsed);
//!              });
//! // ...
//! thread.stop();
//! @endcode
//!
//! Limits: a clock starts each call. A device that says itself when a picture
//! is ready (a camera) needs a thread that waits for the device. Not in a
//! simulation: a run is then no longer the same each time.
// ****************************************************************************
class PeriodicThread: private compages::NotCopiable
{
public:

    //! Rhythm of the thread.
    struct Settings
    {
        //! Time between two calls.
        Seconds period{ 0.01 };
        //! Called first in the thread: its priority, its processor.
        std::function<void()> on_start{};
    };

    PeriodicThread() = default;

    ~PeriodicThread()
    {
        stop();
    }

    // -------------------------------------------------------------------------
    //! Starts the thread; one that runs is stopped first.
    //! @param p_work Called with the time since its last call (zero the first
    //!   time). It must not throw.
    // -------------------------------------------------------------------------
    template <class Work>
    void start(Settings p_settings, Work p_work)
    {
        if (!(p_settings.period.value() > 0.0))
        {
            raise<std::invalid_argument>(
                "PeriodicThread: the period must be positive");
        }
        stop();
        m_periods = 0U;
        m_late = 0U;
        m_worst = 0.0;
        m_running = true;
        m_thread = std::thread([this,
                                settings = std::move(p_settings),
                                work = std::move(p_work)]() mutable noexcept
                               { loop(settings, work); });
    }

    //! Waits for the end of the call that runs, then ends the thread.
    void stop() noexcept
    {
        m_running = false;
        if (m_thread.joinable())
        {
            m_thread.join();
        }
    }

    //! @return False before @ref start and after @ref stop.
    [[nodiscard]] bool isRunning() const noexcept
    {
        return m_running.load(std::memory_order_relaxed);
    }

    //! @return Calls done since the start.
    [[nodiscard]] std::uint64_t countPeriods() const noexcept
    {
        return m_periods.load(std::memory_order_relaxed);
    }

    //! @return Calls that started more than half a period late.
    [[nodiscard]] std::uint64_t countLate() const noexcept
    {
        return m_late.load(std::memory_order_relaxed);
    }

    //! @return The largest delay of a call since the start.
    [[nodiscard]] Seconds getWorstDelay() const noexcept
    {
        return Seconds(m_worst.load(std::memory_order_relaxed));
    }

private:

    //! The loop of the thread.
    template <class Work>
    void loop(Settings const& p_settings, Work& p_work) noexcept
    {
        using Clock = std::chrono::steady_clock;
        using Span = std::chrono::duration<double>;

        if (p_settings.on_start)
        {
            p_settings.on_start();
        }
        auto const period = std::chrono::duration_cast<Clock::duration>(
            Span(p_settings.period.value()));
        Clock::time_point next = Clock::now();
        Clock::time_point last = next;
        Seconds elapsed{};
        while (isRunning())
        {
            p_work(elapsed);
            m_periods.fetch_add(1U, std::memory_order_relaxed);

            next += period;
            std::this_thread::sleep_until(next);
            Clock::time_point const now = Clock::now();
            elapsed = Seconds(Span(now - last).count());
            last = now;
            double const delay = Span(now - next).count();
            if (delay > m_worst.load(std::memory_order_relaxed))
            {
                m_worst.store(delay, std::memory_order_relaxed);
            }
            if (delay > 0.5 * p_settings.period.value())
            {
                m_late.fetch_add(1U, std::memory_order_relaxed);
            }
            if (now - next > period)
            {
                // Very late: one call now, not one for each period missed.
                next = now;
            }
        }
    }

    std::thread m_thread;
    std::atomic<bool> m_running{ false };
    std::atomic<std::uint64_t> m_periods{ 0U };
    std::atomic<std::uint64_t> m_late{ 0U };
    std::atomic<double> m_worst{ 0.0 };
};

} // namespace robotik
