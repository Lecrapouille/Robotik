// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Sensor.hpp
//! Stores what all sensors share: a name, how often they measure, and how many
//! readings they have taken.
//!
//! A sensor measures something on the robot or around it. This base class
//! decides when to measure; each kind of sensor says how (see
//! doc/reference/glossary.md: "Sensor", "Latency", "Noise model").
//!
//! @par Contract
//! - Promises: a sensor samples at its own frequency and publishes its reading
//!   once its latency has elapsed; a failed resource makes the reading invalid.
//! - Expects: the robot calls @ref robotik::Sensor::update at every step; a
//!   sensor never knows which algorithm reads it.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Common/Result.hpp"

#include <cstdint>
#include <string>

namespace robotik
{

class RobotRuntime;

// ****************************************************************************
//! A named data source sampled at its own frequency.
//!
//! The robot calls @ref update every step; the sensor only samples when its
//! period has elapsed. Availability is not stored here: a sensor is also a
//! resource of the robot (same name) and the robot skips the sensors whose
//! resource has failed (see @ref ResourceManager::fail).
//!
//! Concrete sensors produce typed data (@ref Camera produces @ref
//! CameraFrame) and get it from a pluggable source, so the same sensor works
//! in simulation, on hardware and in RL environments. Each one has three
//! layers:
//! @li the model: its configuration (mount, rate, a @ref NoiseModel per
//!     channel, latency);
//! @li the simulation: @ref sample, which measures the true value on the
//!     robot and its backend, then degrades it. It gets the
//!     @ref RobotRuntime, not the @ref Robot of the skills: a sensor may
//!     read the simulator (the physics, the backend), a skill may not;
//! @li the measurement: the reading, a @ref Measurement header plus typed
//!     data, published once its latency has elapsed.
//!
//! A sensor never knows which algorithm consumes it. A sensor with one
//! reading derives from @ref TypedSensor, which gives the reading, its
//! latency and its hardware source (@ref SensorSource).
//!
//! @code
//! class Thermometer final : public robotik::Sensor
//! {
//! public:
//!     Thermometer() : Sensor("thermo", 10.0) {} // 10 Hz
//!     double celsius = 0.0;
//! protected:
//!     bool sample(robotik::RobotRuntime const&, Seconds) noexcept override
//!     {
//!         celsius = 21.5; // read the hardware here
//!         return true;
//!     }
//! };
//! @endcode
// ****************************************************************************
class Sensor
{
public:

    virtual ~Sensor() = default;

    // -------------------------------------------------------------------------
    //! Samples the sensor if its period elapsed since the last sample, then
    //! publishes what its latency lets through. The robot calls it at every
    //! step; a slower sensor skips the steps between two samples.
    //! @param p_robot Robot carrying the sensor (kinematics for the mount).
    //! @param p_now Robot clock.
    // -------------------------------------------------------------------------
    void update(RobotRuntime const& p_robot, Seconds p_now)
    {
        if (p_now >= m_due && sample(p_robot, p_now))
        {
            ++m_samples;
            m_stamp = p_now;
            m_due = m_frequency > Frequency(0.0)
                        ? p_now + Seconds(1.0 / m_frequency.value())
                        : p_now;
        }
        deliver(p_now);
    }

    // -------------------------------------------------------------------------
    //! Finds once what the sensor reads by name (its link, its frame), so
    //! that a sample searches nothing. The robot calls it when it is
    //! prepared (@c RobotRuntime::prepare), before the first step. Does
    //! nothing by default.
    //! @param p_robot Robot carrying the sensor.
    //! @return Nothing, or why the sensor does not fit the robot (a link it
    //!   names is not there); @c RobotRuntime::prepare raises it.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual Result<void> prepare(RobotRuntime const& /*p_robot*/)
    {
        return {};
    }

    // -------------------------------------------------------------------------
    //! Marks the published reading invalid: the resource of the sensor
    //! failed. The robot calls it; the next sample makes it valid again.
    //! Does nothing by default.
    // -------------------------------------------------------------------------
    virtual void invalidate() noexcept
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! Restarts the noise generator (a new run): the same seed gives the
    //! same noise. Does nothing by default: a sensor without noise.
    //! @param p_seed Seed of the noise.
    // -------------------------------------------------------------------------
    virtual void setSeed(Seed /*p_seed*/) {}

    // -------------------------------------------------------------------------
    //! Forgets the samples taken (a new run): the next update samples at
    //! once.
    // -------------------------------------------------------------------------
    void rewind()
    {
        m_samples = 0;
        m_stamp = Seconds(-1.0);
        m_due = Seconds(0.0);
        restart();
    }

    // -------------------------------------------------------------------------
    //! @return The name of the sensor, also the name of its resource: a
    //!   skill finds it and reserves it with this name.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& getName() const
    {
        return m_name;
    }

    // -------------------------------------------------------------------------
    //! @return How many samples the sensor takes in one second (Hz); 0 takes
    //!   one at every update.
    // -------------------------------------------------------------------------
    [[nodiscard]] Frequency getFrequency() const
    {
        return m_frequency;
    }

    // -------------------------------------------------------------------------
    //! @return The number of samples taken since the last @ref rewind: a
    //!   test checks the rate with it.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint64_t countSamples() const
    {
        return m_samples;
    }

    // -------------------------------------------------------------------------
    //! @return When the last sample was taken; negative before the first
    //!   one. Its age tells if the reading is fresh.
    // -------------------------------------------------------------------------
    [[nodiscard]] Seconds getStamp() const
    {
        return m_stamp;
    }

protected:

    // -------------------------------------------------------------------------
    //! @param p_name Sensor name, unique on its robot.
    //! @param p_frequency Sampling rate in Hz; 0 samples at every update.
    // -------------------------------------------------------------------------
    Sensor(std::string p_name, Frequency p_frequency)
        : m_name(std::move(p_name)), m_frequency(p_frequency)
    {
    }

    Sensor(Sensor&&) noexcept = default;
    Sensor& operator=(Sensor&&) noexcept = default;

    // -------------------------------------------------------------------------
    //! Produces one sample.
    //! @param p_robot Robot carrying the sensor.
    //! @param p_now Robot clock.
    //! @return False if no data was available (e.g. no source connected).
    // -------------------------------------------------------------------------
    virtual bool sample(RobotRuntime const& p_robot, Seconds p_now) noexcept = 0;

    // -------------------------------------------------------------------------
    //! Drops the state carried between samples (see @ref rewind).
    // -------------------------------------------------------------------------
    virtual void restart()
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! Publishes the samples whose latency has elapsed. Called at every
    //! update, sampled or not.
    //! @param p_now Robot clock.
    // -------------------------------------------------------------------------
    virtual void deliver(Seconds /*p_now*/) noexcept
    {
        // Nothing to do by default.
    }

private:

    //! Sensor and resource name.
    std::string m_name;
    //! Sampling rate in Hz.
    Frequency m_frequency{ 0.0 };
    //! Number of samples since the last rewind.
    std::uint64_t m_samples = 0;
    //! Time of the last sample.
    Seconds m_stamp{ -1.0 };
    //! Time of the next sample.
    Seconds m_due{ 0.0 };
};

} // namespace robotik
