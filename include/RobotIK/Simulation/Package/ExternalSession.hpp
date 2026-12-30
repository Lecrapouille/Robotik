// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ExternalSession.hpp
//! Plays a scenario with another simulator: one JSON-RPC 2.0 request in, one
//! JSON-RPC 2.0 answer out (doc/reference/10-external-simulator.md).
//!
//! The other simulator owns the physics and the time; it sends what it
//! measures (time, robot bases and joints, poses, values, what the robot
//! said). RobotIK runs the scenario on it and answers what the actors do and
//! how the assertions stand. The session knows no transport: a host reads
//! the lines from a socket and writes the answers back.
//!
//! @par Contract
//! - Promises: one answer for each request that has an @c id; a
//!   notification (no @c id) and @c quit get none. A refused request gets a
//!   JSON-RPC error (-32700 parse, -32600 invalid request, -32601 unknown
//!   method, -32602 wrong params) and changes nothing.
//! - Errors: when RobotIK itself fails on a right request (an exception of a
//!   skill or of the scenario logic), the answer is the error -32603 with its
//!   words. The world may then be half moved: the steps are refused until the
//!   next @c reset. No exception leaves @c handle.
//! - Expects: a simulation whose scenario has @c physics: { backend:
//!   external }; messages in time order.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace robotik
{

class ConfigNode;
class ExternalWorld;
class Speaker;

// ****************************************************************************
//! The messages of another simulator, played on a simulation.
//!
//! Why: when Gazebo or the Pollen MicroDuck simulator owns the physics,
//! RobotIK still runs the story, the beliefs, the skills and the verdict.
//! This class turns each message of the other simulator into a call on the
//! @ref Simulation, and each result into an answer.
//!
//! When: a host that listens on a socket (@c robotik-run @c --external)
//! makes one per run; @ref ExternalRuns makes them for an experiment.
//!
//! How: @ref handle takes one line of text and returns one line. @c reset
//! places the actors, the robot and the objects where the other simulator
//! put them; @c step gives the time and what was measured or said, and
//! gets back what the actors do and how the assertions stand; @c conclude
//! ends the run with its verdict.
//!
//! From tests/Scenario/TestExternalSession.cpp:
//! @code
//! auto opened = robotik::require(robotik::Simulation::open(file));
//! auto session = robotik::require(robotik::ExternalSession::open(*opened));
//! // The other simulator says where it put the visitor; RobotIK answers
//! // the actors and the state of the assertions.
//! std::string const answer = session.handle(
//!     R"({"jsonrpc": "2.0", "id": 1, "method": "reset",
//!         "params": {"seed": 3, "poses": {"visitor": {"position": [0.5, 5.0, 0.0]}}}})");
//! @endcode
//!
//! Limits: one thread; the session reads no socket itself. The commands
//! that the skills compute do not go back to the other simulator: it moves
//! the robot itself.
// ****************************************************************************
class ExternalSession
{
public:

    // -------------------------------------------------------------------------
    //! Starts a session on a simulation. Each step that the other simulator
    //! asks is a @ref Simulation::step: the plugin runs with it.
    //! @param p_simulation Simulation to drive; not owned, outlives the
    //!   session.
    //! @return The session, or why there is none: the scenario is not played by
    //!   another simulator (@c physics: { backend: external }).
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<ExternalSession> open(Simulation& p_simulation);

    // -------------------------------------------------------------------------
    //! Plays one request.
    //! @param p_line One JSON-RPC 2.0 request.
    //! @return The answer line (without its end of line); empty for a
    //!   notification and after a @c quit.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string handle(std::string const& p_line);

    //! @return False after a @c quit.
    [[nodiscard]] bool running() const
    {
        return m_running;
    }

    //! JSON-RPC 2.0 error codes.
    static constexpr int PARSE_ERROR = -32700;
    static constexpr int INVALID_REQUEST = -32600; //!< See PARSE_ERROR.
    static constexpr int METHOD_NOT_FOUND = -32601; //!< See PARSE_ERROR.
    static constexpr int INVALID_PARAMS = -32602; //!< See PARSE_ERROR.
    //! The request was right and RobotIK failed on it: the run is over, a
    //! @c reset starts a new one.
    static constexpr int INTERNAL_ERROR = -32603;

private:

    //! See @ref open.
    explicit ExternalSession(Simulation& p_simulation)
        : m_simulation(&p_simulation)
    {
    }

    //! What the other simulator measured, kept by the cell.
    [[nodiscard]] ExternalWorld& world();

    //! Plays the params of a known method; a failure for wrong params.
    Result<void> play(std::string const& p_method, ConfigNode const& p_params);
    //! Builds the episode again on what the message sends.
    Result<void> reset(ConfigNode const& p_message);
    //! Moves the time to the time of the message.
    Result<void> step(ConfigNode const& p_message);
    //! Checks every key of a message, then writes it in the external world.
    Result<void> read(ConfigNode const& p_message, bool p_reset);
    //! A sentence a robot said in the other simulator.
    struct Sentence
    {
        //! The speaker of the robot that said it.
        Speaker* speaker;
        //! Clock of the robot when it said it.
        Seconds now;
        //! Id of the sentence, for @c (said robot id).
        std::string id;
        //! The words.
        std::string text;
        //! Whom it was said to, or empty.
        std::string to;
    };

    //! Reads the sentences the robots said in the other simulator.
    Result<std::vector<Sentence>> hear(ConfigNode const& p_said);
    //! The answer: the actors now, what they said and the log since the last
    //! answer, the assertions.
    [[nodiscard]] std::string answer();

    //! The simulation played; not owned.
    Simulation* m_simulation;
    //! Sentences of the story already sent.
    std::size_t m_said = 0U;
    //! Lines of the story log already sent.
    std::size_t m_logged = 0U;
    //! False after a quit.
    bool m_running = true;
    //! Why the last step or reset broke the run; empty while it goes. The
    //! steps are then refused until a reset works.
    std::string m_broken;
};

// ----------------------------------------------------------------------------
//! The id of a JSON-RPC 2.0 request, as JSON: a number stays a number, other
//! text is a string, no id is @c null. A host that answers some methods
//! itself (@ref ExternalRuns) answers with the same id.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string jsonRpcId(ConfigNode const& p_request);

// ----------------------------------------------------------------------------
//! A JSON-RPC 2.0 answer: @p p_result (JSON) for the request of id @p p_id
//! (@ref jsonRpcId).
// ----------------------------------------------------------------------------
[[nodiscard]] std::string jsonRpcResult(std::string const& p_id,
                                        std::string const& p_result);

// ----------------------------------------------------------------------------
//! A JSON-RPC 2.0 error answer, with a code of @ref ExternalSession
//! (@c INVALID_PARAMS...).
// ----------------------------------------------------------------------------
[[nodiscard]] std::string jsonRpcError(std::string const& p_id,
                                       int p_code,
                                       std::string const& p_message);

} // namespace robotik
