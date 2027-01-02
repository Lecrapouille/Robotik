// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file LatestValue.hpp
//! Gives the last value written by one thread to another one, and neither
//! ever waits.
//!
//! A motor loop runs at 1 kHz, the program that decides at 100 Hz or less. A
//! lock between them would make the motors wait for the program. Here each
//! side has its own copy, and a third one is on the table: the writer puts
//! its copy down and takes the one there, the reader does the same when the
//! one there is new.
//!
//! @par Contract
//! - Promises: no lock, no allocation, no half-written value; a value not
//!   read in time is replaced by the next one.
//! - Expects: one thread writes, one thread reads. To change the size of a
//!   value (a vector), use @ref robotik::LatestValue::fill while neither
//!   thread runs.
//! - Errors: none.
// ****************************************************************************

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace robotik
{

// ****************************************************************************
//! The last value of a thread, for another one (see the file comment).
//!
//! @code
//! robotik::LatestValue<double> speed;
//! speed.draft() = 0.2;   // thread A
//! speed.publish();
//! if (speed.take())         // thread B
//!     drive(speed.get());
//! @endcode
//!
//! @tparam T A value whose copies are not needed: it is written in place.
// ****************************************************************************
template <class T>
class LatestValue
{
public:

    //! Gives the three copies the same value, before the threads start.
    void fill(T const& p_value)
    {
        for (T& copy : m_copies)
        {
            copy = p_value;
        }
        m_table.store(m_table.load() & INDEX);
    }

    //! @return The copy of the writer. It holds an old value: write all of it.
    [[nodiscard]] T& draft() noexcept
    {
        return m_copies[m_draft];
    }

    //! The writer gives its copy; @ref draft is another one after that.
    void publish() noexcept
    {
        m_draft = m_table.exchange(static_cast<std::uint8_t>(m_draft | FRESH),
                                   std::memory_order_acq_rel) &
                  INDEX;
    }

    // -------------------------------------------------------------------------
    //! The reader takes the last value given.
    //! @return False when there is none since the last call: @ref get keeps
    //!   its value.
    // -------------------------------------------------------------------------
    bool take() noexcept
    {
        if ((m_table.load(std::memory_order_relaxed) & FRESH) == 0U)
        {
            return false;
        }
        m_taken = m_table.exchange(m_taken, std::memory_order_acq_rel) & INDEX;
        return true;
    }

    //! @return The value of the last @ref take.
    [[nodiscard]] T const& get() const noexcept
    {
        return m_copies[m_taken];
    }

    //! @copydoc get()
    //! The reader may change its copy: it takes a large table out of it with a
    //! swap, and the writer writes over what is left.
    [[nodiscard]] T& get() noexcept
    {
        return m_copies[m_taken];
    }

private:

    static constexpr std::uint8_t INDEX = 3U; //!< Bits of the copy.
    static constexpr std::uint8_t FRESH = 4U; //!< Not taken yet.

    T m_copies[3]{};
    std::uint8_t m_draft = 0U;               //!< Of the writer.
    std::uint8_t m_taken = 1U;               //!< Of the reader.
    std::atomic<std::uint8_t> m_table{ 2U }; //!< Between them.
};

} // namespace robotik
