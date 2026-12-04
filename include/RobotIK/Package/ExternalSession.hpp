// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file ExternalSession.hpp
/// Plays a scenario with another simulator: one JSON message in, one JSON
/// answer out (doc/reference/external-simulator.md).
///
/// The other simulator owns the physics and the time; it sends what it
/// measures (time, robot bases and joints, poses, values, what the robot
/// said). RobotIK runs the scenario on it and answers what the actors do and
/// how the assertions stand. The session knows no transport: a host reads
/// the lines from a socket and writes the answers back.
///
/// @par Contract
/// - Promises: one answer for each @c reset, @c step and @c conclude; a
///   refused message gets @c {"error": ...} and changes nothing.
/// - Expects: a simulation whose scenario has @c physics: { backend:
///   external }; messages in time order.
#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Package/Simulation.hpp"

#include <cstddef>
#include <functional>
#include <string>
#include <vector>

namespace robotik
{

class ConfigNode;
class Speaker;

// ****************************************************************************
/// The messages of another simulator, played on a simulation.
// ****************************************************************************
class ExternalSession
{
public:

    // -------------------------------------------------------------------------
    /// @param p_simulation Simulation to drive; not owned, outlives the
    ///   session.
    /// @param p_step Moves the simulation by a duration, with what its host
    ///   adds (the plugin of the scenario); empty: @c Simulation::step.
    /// @throws std::invalid_argument when its scenario has no external
    ///   backend.
    // -------------------------------------------------------------------------
    explicit ExternalSession(Simulation& p_simulation,
                             std::function<void(Seconds)> p_step = {});

    // -------------------------------------------------------------------------
    /// Plays one message.
    /// @param p_line One JSON object.
    /// @return The answer line (without its end of line); empty after a
    ///   @c quit, which has no answer.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string handle(std::string const& p_line);

    /// @return False after a @c quit.
    [[nodiscard]] bool running() const
    {
        return m_running;
    }

private:

    /// Plays a message; a failure for a wrong one.
    Result<void> play(ConfigNode const& p_message);
    /// Builds the episode again on what the message sends.
    Result<void> reset(ConfigNode const& p_message);
    /// Moves the time to the time of the message.
    Result<void> step(ConfigNode const& p_message);
    /// Checks every key of a message, then writes it in the external world.
    Result<void> read(ConfigNode const& p_message, bool p_reset);
    /// A sentence a robot said in the other simulator.
    struct Sentence
    {
        /// The speaker of the robot that said it.
        Speaker* speaker;
        /// Clock of the robot when it said it.
        Seconds now;
        /// Id of the sentence, for @c (said robot id).
        std::string id;
        /// The words.
        std::string text;
        /// Whom it was said to, or empty.
        std::string to;
    };

    /// Reads the sentences the robots said in the other simulator.
    Result<std::vector<Sentence>> hear(ConfigNode const& p_said);
    /// The answer: the actors now, what they said and the log since the last
    /// answer, the assertions.
    [[nodiscard]] std::string answer();

    /// The simulation played; not owned.
    Simulation& m_simulation;
    /// Moves the simulation by a duration.
    std::function<void(Seconds)> m_step;
    /// Sentences of the story already sent.
    std::size_t m_said = 0U;
    /// Lines of the story log already sent.
    std::size_t m_logged = 0U;
    /// False after a quit.
    bool m_running = true;
};

} // namespace robotik
