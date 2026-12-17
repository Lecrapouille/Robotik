// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. See LICENSING.md for details.

// ****************************************************************************
//! @file PollenLink.hpp
//! Exchanges commands with Pollen's controller and reads its simulated body.
//! @par Contract
//! The controller owns the balance policy. The body connection only reads
//! measurements. Socket errors return a Result; destruction requests zero speed.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Assets/Config.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"

#include <array>
#include <string>
#include <string_view>

// ****************************************************************************
//! Connects the demo to a running Pollen simulator, without a second physics.
//! Both sockets have a one-second receive/send timeout. Answers are read in
//! chunks; robotd answers are matched by their JSON-RPC id. Only the local machine
//! is supported. A closed link must be opened again explicitly.
//! @code
//! PollenLink link;
//! robotik::require(link.open(".cache/microduck-env/state/duck-a.sock", 7801));
//! auto sample = robotik::require(link.read());
//! robotik::require(link.move({}));
//! @endcode
// ****************************************************************************
class PollenLink final
{
public:

    //! One body sample, in Pollen's protocol order and world frame.
    struct Sample
    {
        robotik::Seconds time{};
        robotik::Pose base{};
        std::array<robotik::Radians, 15> positions{};
    };

    //! Joint order of the Pollen wire protocol, including the absent mouth.
    static constexpr std::array<std::string_view, 15> JOINTS{
        "left_hip_yaw",    "left_hip_roll", "left_hip_pitch", "left_knee",
        "left_ankle",      "neck_pitch",    "head_pitch",     "head_yaw",
        "head_roll",       "mouth",         "right_hip_yaw",  "right_hip_roll",
        "right_hip_pitch", "right_knee",    "right_ankle"
    };

    PollenLink() = default;
    ~PollenLink();
    PollenLink(PollenLink const&) = delete;
    PollenLink& operator=(PollenLink const&) = delete;

    //! Connects to robotd's Unix socket and duck-body's loopback TCP port.
    //! Checks the body protocol before accepting motion commands.
    [[nodiscard]] robotik::Result<void> open(std::string const& p_socket,
                                             unsigned short p_port);
    //! Reads the truth of the simulator for the external backend and metrics.
    [[nodiscard]] robotik::Result<Sample> read();
    //! Sends the same robot.move JSON-RPC call as a client of a real duck.
    [[nodiscard]] robotik::Result<void>
    move(robotik::PlanarVelocity const& p_command);
    //! Sends robot.head as a notification (no reply, last writer wins).
    //! Offsets in radians: neck_pitch, head_pitch, head_yaw, head_roll.
    [[nodiscard]] robotik::Result<void>
    head(std::array<robotik::Radians, 4> const& p_offsets);
    //! Plays a sound of the voice bank of the duck (robot.sound): "greet",
    //! "chirp" (the quack), "inquire", "alarm", "coo", "peck", "bwep".
    [[nodiscard]] robotik::Result<void> sound(std::string_view p_tag);
    //! @return True while both sockets are connected.
    [[nodiscard]] bool isOpen() const
    {
        return m_robot.socket >= 0 && m_body.socket >= 0;
    }
    //! Requests zero speed, then closes both sockets; safe to repeat.
    void close() noexcept;

private:

    //! Bytes received and not yet read as a line, for one socket.
    struct Stream
    {
        int socket = -1;
        std::string pending;
    };

    //! Sends one line without waiting for an answer.
    [[nodiscard]] static robotik::Result<void> send(int p_socket,
                                                    std::string const& p_line);
    //! Reads the next line of @p p_stream (chunks, not one byte per call).
    [[nodiscard]] static robotik::Result<std::string> line(Stream& p_stream);
    //! Sends @p p_request and reads its answer. With @p p_id, skips the
    //! lines of other ids and the notifications of the daemon.
    [[nodiscard]] robotik::Result<robotik::ConfigNode>
    exchange(Stream& p_stream, std::string const& p_request, long p_id = 0);

    //! robotd (JSON-RPC) and duck-body (measures).
    Stream m_robot;
    Stream m_body;
    //! Id of the next JSON-RPC request.
    long m_next_id = 1;
};
