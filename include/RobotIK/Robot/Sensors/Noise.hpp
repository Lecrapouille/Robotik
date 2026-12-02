// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file Noise.hpp
/// How a sensor degrades the true value: noise, bias, resolution, saturation
/// and latency.
///
/// The model is applied in this order: bias, white gaussian noise,
/// quantization to the resolution, then saturation. An ideal channel (all
/// zero, unbounded) returns the true value and draws no random number, so
/// turning noise off does not shift the random streams of the other sensors.
///
/// @par Contract
/// - Promises: an ideal channel returns the true value and draws no random
///   number.
/// - Expects: each sensor owns its generator, seeded from the cell seed.
#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Random.hpp"

#include <cmath>
#include <deque>
#include <limits>
#include <utility>

namespace robotik
{

// ****************************************************************************
/// Degradation of one measured channel, in the unit of the channel.
///
/// @code
/// robotik::NoiseModel range = robotik::gaussianNoise(0.01); // 1 cm
/// range.resolution = 0.001;                                 // 1 mm steps
/// range.min = 0.0;
/// range.max = 10.0;
/// double const measured = robotik::applyNoise(range, true_distance, rng);
/// @endcode
// ****************************************************************************
struct NoiseModel
{
    /// Standard deviation of the white gaussian noise.
    double sigma = 0.0;
    /// Constant offset added to the true value.
    double bias = 0.0;
    /// Quantization step; zero for a continuous output.
    double resolution = 0.0;
    /// Lowest output (saturation).
    double min = -std::numeric_limits<double>::infinity();
    /// Highest output (saturation).
    double max = std::numeric_limits<double>::infinity();
};

// ----------------------------------------------------------------------------
/// Builds a pure gaussian noise, the usual model of a sensor datasheet.
/// @param p_sigma Standard deviation, in the unit of the channel.
/// @return A model without bias, quantization nor saturation.
// ----------------------------------------------------------------------------
[[nodiscard]] inline NoiseModel gaussianNoise(double p_sigma)
{
    NoiseModel model;
    model.sigma = p_sigma;
    return model;
}

// ----------------------------------------------------------------------------
/// @return True when the model changes nothing and draws no random number:
///   turning a noise off does not shift the noise of the other sensors.
// ----------------------------------------------------------------------------
[[nodiscard]] inline bool isIdeal(NoiseModel const& p_model)
{
    return p_model.sigma <= 0.0 && std::fpclassify(p_model.bias) == FP_ZERO &&
           p_model.resolution <= 0.0 && std::isinf(p_model.min) &&
           std::isinf(p_model.max);
}

// ----------------------------------------------------------------------------
/// Degrades one value: bias, noise, steps of the resolution, then the
/// saturation.
/// @param p_model Degradation of the channel.
/// @param p_value True value.
/// @param p_random Generator of the sensor.
/// @return The measured value.
// ----------------------------------------------------------------------------
[[nodiscard]] inline double
applyNoise(NoiseModel const& p_model, double p_value, Random& p_random)
{
    double value = p_value + p_model.bias;
    if (p_model.sigma > 0.0)
    {
        value = p_random.normal(value, p_model.sigma);
    }
    if (p_model.resolution > 0.0)
    {
        value = p_model.resolution * std::round(value / p_model.resolution);
    }
    return value < p_model.min ? p_model.min
                               : (value > p_model.max ? p_model.max : value);
}

// ----------------------------------------------------------------------------
/// Degrades a vector with the same model on the three axes (drawn x,
/// then y, then z).
/// @param p_model Degradation of each axis.
/// @param p_value True vector.
/// @param p_random Generator of the sensor.
/// @return The measured vector.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Vector3
applyNoise(NoiseModel const& p_model, Vector3 const& p_value, Random& p_random)
{
    double const x = applyNoise(p_model, p_value.x, p_random);
    double const y = applyNoise(p_model, p_value.y, p_random);
    double const z = applyNoise(p_model, p_value.z, p_random);
    return { x, y, z };
}

// ****************************************************************************
/// Holds the samples of a sensor until their delay (latency) has passed,
/// as a real sensor delivers its data late.
///
/// The stamp of a sample stays its capture time: the code that reads it
/// sees an old measurement, and knows how old it is.
///
/// @code
/// robotik::LatencyBuffer<robotik::ImuReading> buffer;
/// buffer.setLatency(Seconds(0.02));
/// buffer.push(now, reading);           // captured now
/// if (buffer.advance(now + Seconds(0.02)))
///     use(buffer.getCurrent());        // delivered 20 ms later
/// @endcode
///
/// @tparam Sample Reading type, default constructible.
// ****************************************************************************
template <class Sample>
class LatencyBuffer
{
public:

    // -------------------------------------------------------------------------
    /// Queues a sample.
    /// @param p_now Capture time.
    /// @param p_sample Captured sample.
    // -------------------------------------------------------------------------
    void push(Seconds p_now, Sample p_sample)
    {
        m_pending.emplace_back(p_now + m_latency, std::move(p_sample));
    }

    // -------------------------------------------------------------------------
    /// Moves the samples due at @p_now to @ref getCurrent. A nanosecond of
    /// slack absorbs the rounding of clocks summed step by step.
    /// @param p_now Current time.
    /// @return True when a sample was delivered.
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
    /// Drops the pending samples and resets @ref getCurrent (a new run).
    // -------------------------------------------------------------------------
    void clear()
    {
        m_pending.clear();
        m_current = Sample{};
    }

    // -------------------------------------------------------------------------
    /// @return The last delivered sample: the reading of the sensor
    ///   (default before the first one).
    // -------------------------------------------------------------------------
    [[nodiscard]] Sample const& getCurrent() const
    {
        return m_current;
    }

    // -------------------------------------------------------------------------
    /// @copydoc getCurrent() const
    // -------------------------------------------------------------------------
    [[nodiscard]] Sample& getCurrent()
    {
        return m_current;
    }

    // -------------------------------------------------------------------------
    /// Sets the delay between a capture and its delivery. Set it before the
    /// first sample: the samples already queued keep their delay.
    /// @param p_latency Delay; zero delivers at once.
    // -------------------------------------------------------------------------
    void setLatency(Seconds p_latency)
    {
        m_latency = p_latency;
    }

    // -------------------------------------------------------------------------
    /// @return The delay between a capture and its delivery.
    // -------------------------------------------------------------------------
    [[nodiscard]] Seconds getLatency() const
    {
        return m_latency;
    }

private:

    /// Delay between a capture and its delivery.
    Seconds m_latency{ 0.0 };
    /// Samples not yet delivered, with their delivery time.
    std::deque<std::pair<Seconds, Sample>> m_pending;
    /// Last delivered sample.
    Sample m_current{};
};

} // namespace robotik
