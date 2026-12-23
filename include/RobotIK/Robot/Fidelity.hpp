// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Fidelity.hpp
//! Selects how closely a run models the real world: its physics, the
//! information the robot receives, what it understands of the words it
//! hears, and its position estimate.
//!
//! Choose a simpler model when a test does not need every real-world detail.
//! The report records that choice. Physics, object information and base
//! position sources are separate settings. For example, a run can use rigid
//! physics, exact object information and a plugin position estimate.
//!
//! @par Contract
//! - Promises: each @c toString gives the word of the scenario file.
//! - Expects: nothing; plain enums.
// ****************************************************************************

#pragma once

#include <cstdint>

namespace robotik
{

// ****************************************************************************
//! How finely the physics simulates an interaction (see
//! doc/reference/04-scenario-file.md, "Physics fidelity").
// ****************************************************************************
enum class PhysicsFidelity : std::uint8_t
{
    //! A held object follows the tool, a released one is put down where it
    //! belongs: no contact, no fall. Checks the logic and the plan.
    Abstract,
    //! Objects are rigid bodies of the physics engine: a grasp welds the
    //! object to the tool, a release lets it fall for real.
    Rigid,
    //! No weld: the tool holds by force (suction, friction). Not built yet.
    Contact,
};

// ----------------------------------------------------------------------------
//! @param p_fidelity Level to name.
//! @return "abstract", "rigid" or "contact".
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(PhysicsFidelity p_fidelity);

// ****************************************************************************
//! Where the robot's beliefs about an object come from (@c perception:).
//!
//! A test can receive actual simulated object positions directly when it is
//! testing planning rather than image recognition. This source must be chosen
//! explicitly and recorded in the report. The same approach lets a vehicle
//! simulator provide lane marks or people without generating and processing
//! camera images.
//!
//! @code{.yaml}
//! perception:
//!   fidelity: sensed          # truth | noisy_truth | sensed (default)
//!   overrides: { red_cube: truth }
//!   noise: { sigma: 0.005, dropout: 0.1, range: 2.0 }   # for noisy_truth
//!   max_age: 2.0              # older beliefs are unknown to the planner (s)
//! @endcode
// ****************************************************************************
enum class PerceptionFidelity : std::uint8_t
{
    //! The perception pipeline (detectors on camera images) fills the
    //! beliefs.
    Sensed,
    //! The simulator writes the true position, degraded by
    //! the @c noise of the @c perception: section (noise, missed observations, range).
    NoisyTruth,
    //! The simulator writes the true position (a mock of perception).
    Truth,
};

// ----------------------------------------------------------------------------
//! @param p_fidelity Level to name.
//! @return "sensed", "noisy_truth" or "truth".
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(PerceptionFidelity p_fidelity);

// ****************************************************************************
//! Where the base pose a skill reads comes from (@ref Robot::getBase).
//!
//! The true pose of a mobile base is known in simulation only. A real robot
//! estimates it (odometry, landmarks, a calibration). As for the perception
//! fidelity, the scenario chooses, and the run report says it.
// ****************************************************************************
enum class LocalizationFidelity
{
    //! A mock: the estimate is the true base, copied at each step.
    Truth,
    //! An algorithm of the plugin writes it (RobotRuntime::estimateBase).
    Plugin,
};

// ----------------------------------------------------------------------------
//! @return "truth" or "plugin", the word of the scenario file.
// ----------------------------------------------------------------------------
[[nodiscard]] constexpr char const*
toString(LocalizationFidelity p_localization)
{
    return p_localization == LocalizationFidelity::Truth ? "truth" : "plugin";
}

// ****************************************************************************
//! What a microphone gives the robot of a sentence (@c hearing:).
//!
//! A story sentence carries its words and its meaning (@c tells:, @c asks:).
//! A real robot hears words only, and must find the meaning itself (a
//! parser, an LLM). To test the dialogue apart from the understanding, a
//! scenario may give the meaning with the words: a mock, written in the
//! run report.
//!
//! @code{.yaml}
//! hearing: { fidelity: meaning }   # text (default) | meaning
//! @endcode
// ****************************************************************************
// ****************************************************************************
//! How the simulation moves a mobile base (scenario @c physics.locomotion).
//! doc/reference/04-scenario-file.md, "Locomotion".
// ****************************************************************************
enum class LocomotionFidelity : std::uint8_t
{
    //! Each wheel turns at its command at once, without slip: the base
    //! moves as the robot file says.
    Ideal,
    //! Each wheel follows its command with a delay of 50 ms, without slip.
    Kinematic,
    //! MuJoCo moves the wheels and the base: forces, slip, contacts; the
    //! wheels roll on passive rollers.
    Dynamic,
};

[[nodiscard]] constexpr char const* toString(LocomotionFidelity p_locomotion)
{
    switch (p_locomotion)
    {
        case LocomotionFidelity::Ideal:
            return "ideal";
        case LocomotionFidelity::Kinematic:
            return "kinematic";
        case LocomotionFidelity::Dynamic:
            return "dynamic";
    }
    return "?";
}

enum class HearingFidelity : std::uint8_t
{
    //! The words only (a perfect transcript): the robot understands them.
    Text,
    //! The words and their meaning: what the sentence tells and asks (a
    //! mock of understanding).
    Meaning,
};

// ----------------------------------------------------------------------------
//! @return "text" or "meaning", the word of the scenario file.
// ----------------------------------------------------------------------------
[[nodiscard]] constexpr char const* toString(HearingFidelity p_hearing)
{
    return p_hearing == HearingFidelity::Text ? "text" : "meaning";
}

} // namespace robotik
