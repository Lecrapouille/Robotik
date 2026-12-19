// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TypedSensor.hpp
//! The part of a sensor that does not change between the simulator and the
//! hardware: the reading it publishes, its delay, and where its values come
//! from.
//!
//! An IMU, a range scanner or a force sensor publishes one reading (a
//! @ref robotik::Measurement plus typed data). In the simulator the sensor
//! computes the values from the physics; on a robot a driver gives them
//! through a @ref robotik::SensorSource. The code that reads the sensor sees
//! the same class and the same reading in both cases (hardware abstraction
//! layer, see doc/reference/glossary.md).
//!
//! @par Contract
//! - Promises: each reading has its capture time, its frame, its rank and a
//!   @c valid flag; after @c RobotRuntime::prepare, a sample allocates
//!   nothing (the readings are reserved with the shape of the first one).
//! - Expects: a source writes the data of the reading it is given, at
//!   once, without blocking (it copies what its driver received).
//! - Errors: a source that has no new value returns false: the sensor keeps
//!   its last reading, which gets older (@ref robotik::isFresh).
// ****************************************************************************

#pragma once

#include "RobotIK/Hal/Measurements.hpp"
#include "RobotIK/Robot/Sensors/Noise.hpp"
#include "RobotIK/Robot/Sensors/Sensor.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>

namespace robotik
{

// ****************************************************************************
//! Gives the values of a sensor on hardware: the driver of an IMU, of a
//! lidar, of a force sensor. The sensor asks it at each of its samples.
//!
//! Why: the same @ref Imu (or @ref RangeScanner, @ref ForceTorqueSensor)
//! runs in the simulator and on the robot; only its source changes. When a
//! source is connected, the sensor computes nothing and adds no noise: the
//! values are real.
//!
//! How: @ref capture receives the reading to fill. Its header is written:
//! @c stamp (the robot clock now), @c frame, @c sequence. The source writes
//! the data and may move @c stamp back to the time the hardware measured
//! them. It runs in the control cycle: it copies the last values its driver
//! received (a thread, a bus), it never waits nor allocates.
//!
//! @code
//! class BusImu final : public robotik::SensorSource<robotik::ImuReading>
//! {
//! public:
//!     bool capture(robotik::ImuReading& p_reading) noexcept override
//!     {
//!         if (!m_fresh) // nothing new on the bus since the last sample
//!             return false;
//!         p_reading.acceleration = m_acceleration;
//!         p_reading.angular_velocity = m_rate;
//!         p_reading.orientation = m_attitude;
//!         m_fresh = false;
//!         return true;
//!     }
//!     ...
//! };
//! imu.setSource(&bus_imu);
//! @endcode
//!
//! @tparam Reading The reading of the sensor, derived from
//!   @ref Measurement.
// ****************************************************************************
template <class Reading>
class SensorSource
{
public:

    virtual ~SensorSource() = default;

    // -------------------------------------------------------------------------
    //! Writes the data of a reading.
    //! @param p_reading Reading to fill; its header is set, its arrays have
    //!   their size (the shape of the sensor).
    //! @return False when there is no new value: the sensor takes no sample.
    // -------------------------------------------------------------------------
    virtual bool capture(Reading& p_reading) noexcept = 0;
};

// ****************************************************************************
//! A sensor that publishes one typed reading: the reading, its delay
//! (latency) and its source.
//!
//! Why: the IMU, the range scanner and the force sensor have the same
//! life. They sample, wait for their latency, publish, become invalid when
//! their resource fails, and read either the simulator or the hardware.
//! This class does it once. A sensor kind gives only its simulation
//! (@ref simulate) and the shape of its reading (@ref shape).
//!
//! How: @ref prepare reserves the readings waiting for their latency; a
//! sample writes into one of them (no copy, no allocation); without a
//! source, @ref simulate computes the values; with one, the source writes
//! them.
//!
//! @code
//! robotik::Imu& imu = runtime.addSensor<robotik::Imu>("imu", config);
//! imu.setSource(&bus_imu);                 // on the robot only
//! runtime.activate();                      // reserves the readings
//! // at each step, a skill:
//! robotik::ImuReading const& r = imu.getReading();
//! if (robotik::isFresh(r, context.time(), 0.05_s))
//!     balance(r.angular_velocity);
//! @endcode
//!
//! @tparam Reading The reading, derived from @ref Measurement.
// ****************************************************************************
template <class Reading>
class TypedSensor: public Sensor
{
public:

    // -------------------------------------------------------------------------
    //! @return Last delivered reading. Check @c valid, and its age with
    //!   @ref isFresh, before use.
    // -------------------------------------------------------------------------
    [[nodiscard]] Reading const& getReading() const
    {
        return m_readings.getCurrent();
    }

    // -------------------------------------------------------------------------
    //! Marks the current reading invalid: the resource of the sensor failed.
    // -------------------------------------------------------------------------
    void invalidate() noexcept override
    {
        m_readings.getCurrent().valid = false;
    }

    // -------------------------------------------------------------------------
    //! Reserves the readings waiting for their latency, each one of the
    //! shape of the reading (@ref shape). @c RobotRuntime::prepare calls it;
    //! a sensor kind that overrides it calls it too.
    //! The number comes from the rate and the latency; a sensor sampled at
    //! every step counts on a step of 1 ms or more.
    //! @param p_robot Robot carrying the sensor.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> prepare(RobotRuntime const& p_robot) override
    {
        (void)p_robot;
        Reading reading{};
        reading.frame = getName();
        shape(reading);
        double const rate =
            getFrequency() > Frequency(0.0) ? getFrequency().value() : 1000.0;
        double const waiting =
            std::ceil(m_readings.getLatency().value() * rate);
        m_readings.reserve(static_cast<std::size_t>(waiting) + 2U, reading);
        m_prepared = true;
        return {};
    }

    // -------------------------------------------------------------------------
    //! Connects what gives the values on hardware. The sensor then computes
    //! nothing and adds no noise.
    //! @param p_source Source, not owned; null goes back to the simulation.
    // -------------------------------------------------------------------------
    void setSource(SensorSource<Reading>* p_source)
    {
        m_source = p_source;
    }

    // -------------------------------------------------------------------------
    //! @return What gives the values, or null (simulated).
    // -------------------------------------------------------------------------
    [[nodiscard]] SensorSource<Reading>* getSource() const
    {
        return m_source;
    }

    // -------------------------------------------------------------------------
    //! @return The readings lost because more were waiting for their
    //!   latency than reserved: more than zero means the rate is higher
    //!   than planned at @ref prepare.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint64_t countDropped() const
    {
        return m_readings.countDropped();
    }

protected:

    // -------------------------------------------------------------------------
    //! @param p_name Sensor name, unique on its robot.
    //! @param p_frequency Sampling rate in Hz; 0 samples at every update.
    //! @param p_latency Delay between a capture and its delivery.
    // -------------------------------------------------------------------------
    TypedSensor(std::string p_name, Frequency p_frequency, Seconds p_latency)
        : Sensor(std::move(p_name), p_frequency)
    {
        m_readings.setLatency(p_latency);
    }

    // -------------------------------------------------------------------------
    //! Computes the values of a reading in the simulator: reads the truth of
    //! the robot (@p p_robot), then adds the noise.
    //! @param p_robot Robot carrying the sensor.
    //! @param p_reading Reading to fill; its header is set.
    //! @return False when the simulator cannot give the values.
    // -------------------------------------------------------------------------
    virtual bool simulate(RobotRuntime const& p_robot, Reading& p_reading) noexcept = 0;

    // -------------------------------------------------------------------------
    //! Gives a reading its shape before the cycle: the size of its arrays,
    //! the name of its frame when it is not the sensor name. Does nothing by
    //! default.
    //! @param p_reading Reading with its frame set to the sensor name.
    // -------------------------------------------------------------------------
    virtual void shape(Reading& /*p_reading*/) const
    {
        // Nothing to size by default.
    }

    // -------------------------------------------------------------------------
    //! Writes the header, then asks the source or the simulation.
    // -------------------------------------------------------------------------
    bool sample(RobotRuntime const& p_robot, Seconds p_now) noexcept final
    {
        // A sensor sampled without a prepared robot prepares itself (it
        // allocates: a test, not the cycle); one that does not fit takes
        // no sample.
        if (!m_prepared && !prepare(p_robot))
        {
            return false;
        }
        Reading& reading = m_readings.acquire(p_now);
        reading.stamp = p_now;
        reading.sequence = countSamples() + 1U;
        reading.valid = true;
        bool const done = m_source != nullptr ? m_source->capture(reading)
                                              : simulate(p_robot, reading);
        if (!done)
        {
            m_readings.cancel();
        }
        return done;
    }

    // -------------------------------------------------------------------------
    //! Drops the readings waiting for their latency.
    // -------------------------------------------------------------------------
    void restart() override
    {
        m_readings.clear();
    }

    // -------------------------------------------------------------------------
    //! Publishes the readings whose latency has elapsed.
    // -------------------------------------------------------------------------
    void deliver(Seconds p_now) noexcept final
    {
        (void)m_readings.advance(p_now);
    }

private:

    //! Readings waiting for their latency, and the current one.
    LatencyBuffer<Reading> m_readings;
    //! What gives the values on hardware, not owned; null when simulated.
    SensorSource<Reading>* m_source = nullptr;
    //! True once @ref prepare reserved the readings.
    bool m_prepared = false;
};

} // namespace robotik
