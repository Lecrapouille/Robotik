// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Noise.hpp
//! Models errors and delays in a sensor reading. The settings describe a fixed
//! error, random error, rounding, limits and delivery delay.
//!
//! Apply sensor errors in this order: add a fixed offset, add random error,
//! round to the chosen resolution, then apply output limits. With all errors
//! zero and no limits, return the actual value. This case draws no random
//! number, so it leaves other random sequences unchanged.
//!
//! @par Contract
//! - Promises: an ideal channel returns the true value and draws no random
//!   number.
//! - Expects: each sensor owns its generator, seeded from the cell seed.
// ****************************************************************************

#pragma once

#include <algorithm>
#include <type_traits>

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Random.hpp"

#include <cmath>
#include <deque>
#include <limits>
#include <utility>

namespace robotik
{

namespace noise_detail
{
//! Numeric boundary of the seeded noise generator, in the channel base unit.
template <class Quantity>
[[nodiscard]] double value(Quantity p_value)
{
    if constexpr (std::is_arithmetic_v<Quantity>)
    {
        return p_value;
    }
    else
    {
        return p_value.value();
    }
}
} // namespace noise_detail

// ****************************************************************************
//! Degradation of one measured channel, in the unit of the channel.
//!
//! @code
//! auto range = robotik::gaussianNoise(Length(0.01)); // 1 cm
//! range.resolution = Length(0.001);                                 // 1 mm steps
//! range.min = Length(0.0);
//! range.max = Length(10.0);
//! Length const measured = robotik::applyNoise(range, Length(1.0), rng);
//! @endcode
// ****************************************************************************
template <class Quantity = double>
struct NoiseModel
{
    //! Standard deviation of the white gaussian noise.
    Quantity sigma{ 0.0 };
    //! Constant offset added to the true value.
    Quantity bias{ 0.0 };
    //! Quantization step; zero for a continuous output.
    Quantity resolution{ 0.0 };
    //! Lowest value the sensor can report.
    Quantity min{ -std::numeric_limits<double>::infinity() };
    //! Highest value the sensor can report.
    Quantity max{ std::numeric_limits<double>::infinity() };
};

// ----------------------------------------------------------------------------
//! Create a model with random errors around the actual value. The errors follow
//! a normal distribution, as often specified by sensor manufacturers.
//! @param p_sigma Standard deviation, in the unit of the channel.
//! @return A model without bias, quantization nor saturation.
// ----------------------------------------------------------------------------
template <class Quantity>
[[nodiscard]] inline NoiseModel<Quantity> gaussianNoise(Quantity p_sigma)
{
    NoiseModel<Quantity> model;
    model.sigma = p_sigma;
    return model;
}

// ----------------------------------------------------------------------------
//! @return True when the model changes nothing and draws no random number:
//!   turning a noise off does not shift the noise of the other sensors.
// ----------------------------------------------------------------------------
template <class Quantity>
[[nodiscard]] inline bool isIdeal(NoiseModel<Quantity> const& p_model)
{
    return p_model.sigma <= Quantity(0.0) &&
           std::fpclassify(noise_detail::value(p_model.bias)) == FP_ZERO &&
           p_model.resolution <= Quantity(0.0) &&
           std::isinf(noise_detail::value(p_model.min)) &&
           std::isinf(noise_detail::value(p_model.max));
}

// ----------------------------------------------------------------------------
//! Apply a fixed offset, random error, resolution rounding and output limits to
//! one value.
//! @param p_model Degradation of the channel.
//! @param p_value True value.
//! @param p_random Generator of the sensor.
//! @return The measured value.
// ----------------------------------------------------------------------------
template <class Quantity>
[[nodiscard]] inline Quantity applyNoise(NoiseModel<Quantity> const& p_model,
                                         Quantity p_value,
                                         Random& p_random)
{
    double value = noise_detail::value(p_value + p_model.bias);
    if (p_model.sigma > Quantity(0.0))
    {
        value = p_random.normal(value, noise_detail::value(p_model.sigma));
    }
    if (p_model.resolution > Quantity(0.0))
    {
        double const step = noise_detail::value(p_model.resolution);
        value = step * std::round(value / step);
    }
    return Quantity(std::clamp(value,
                               noise_detail::value(p_model.min),
                               noise_detail::value(p_model.max)));
}

// ----------------------------------------------------------------------------
//! Degrades a vector with the same model on the three axes (drawn x,
//! then y, then z).
//! @param p_model Degradation of each axis.
//! @param p_value True vector.
//! @param p_random Generator of the sensor.
//! @return The measured vector.
// ----------------------------------------------------------------------------
template <class Quantity>
[[nodiscard]] inline Vector3 applyNoise(NoiseModel<Quantity> const& p_model,
                                        Vector3 const& p_value,
                                        Random& p_random)
{
    double const x =
        noise_detail::value(applyNoise(p_model, Quantity(p_value.x), p_random));
    double const y =
        noise_detail::value(applyNoise(p_model, Quantity(p_value.y), p_random));
    double const z =
        noise_detail::value(applyNoise(p_model, Quantity(p_value.z), p_random));
    return { x, y, z };
}

// ****************************************************************************
//! Holds the samples of a sensor until their delay (latency) has passed,
//! as a real sensor delivers its data late.
//!
//! The stamp of a sample stays its capture time: the code that reads it
//! sees an old measurement, and knows how old it is.
//!
//! @code
//! robotik::LatencyBuffer<robotik::ImuReading> buffer;
//! buffer.setLatency(Seconds(0.02));
//! buffer.push(now, reading);           // captured now
//! if (buffer.advance(now + Seconds(0.02)))
//!     use(buffer.getCurrent());        // delivered 20 ms later
//! @endcode
//!
//! @tparam Sample Reading type, default constructible.
// ****************************************************************************
template <class Sample>
class LatencyBuffer
{
public:

    // -------------------------------------------------------------------------
    //! Queues a sample.
    //! @param p_now Capture time.
    //! @param p_sample Captured sample.
    // -------------------------------------------------------------------------
    void push(Seconds p_now, Sample p_sample)
    {
        m_pending.emplace_back(p_now + m_latency, std::move(p_sample));
    }

    // -------------------------------------------------------------------------
    //! Moves the samples due at @p_now to @ref getCurrent. A nanosecond of
    //! slack absorbs the rounding of clocks summed step by step.
    //! @param p_now Current time.
    //! @return True when a sample was delivered.
    // -------------------------------------------------------------------------
    bool advance(Seconds p_now)
    {
        bool delivered = false;
        while (!m_pending.empty() &&
               m_pending.front().first.value() <= p_now.value() + 1e-9)
        {
            m_current = std::move(m_pending.front().second);
            m_pending.pop_front();
            delivered = true;
        }
        return delivered;
    }

    // -------------------------------------------------------------------------
    //! Drops the pending samples and resets @ref getCurrent (a new run).
    // -------------------------------------------------------------------------
    void clear()
    {
        m_pending.clear();
        m_current = Sample{};
    }

    // -------------------------------------------------------------------------
    //! @return The last delivered sample: the reading of the sensor
    //!   (default before the first one).
    // -------------------------------------------------------------------------
    [[nodiscard]] Sample const& getCurrent() const
    {
        return m_current;
    }

    // -------------------------------------------------------------------------
    //! @copydoc getCurrent() const
    // -------------------------------------------------------------------------
    [[nodiscard]] Sample& getCurrent()
    {
        return m_current;
    }

    // -------------------------------------------------------------------------
    //! Sets the delay between a capture and its delivery. Set it before the
    //! first sample: the samples already queued keep their delay.
    //! @param p_latency Delay; zero delivers at once.
    // -------------------------------------------------------------------------
    void setLatency(Seconds p_latency)
    {
        m_latency = p_latency;
    }

    // -------------------------------------------------------------------------
    //! @return The delay between a capture and its delivery.
    // -------------------------------------------------------------------------
    [[nodiscard]] Seconds getLatency() const
    {
        return m_latency;
    }

private:

    //! Delay between a capture and its delivery.
    Seconds m_latency{ 0.0 };
    //! Samples not yet delivered, with their delivery time.
    std::deque<std::pair<Seconds, Sample>> m_pending;
    //! Last delivered sample.
    Sample m_current{};
};

} // namespace robotik
