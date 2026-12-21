// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ExternalServer.hpp
//! The TCP socket on which another simulator talks to a host of RobotIK:
//! one client at a time, one JSON message per line
//! (doc/reference/10-external-simulator.md).
//!
//! @par Contract
//! - Promises: @ref receive never blocks; it gives whole lines only, in the
//!   order they came. A client that leaves lets the next one connect.
//! - Expects: one thread.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"

#include <memory>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Listens on a port and exchanges lines with one client.
// ****************************************************************************
class ExternalServer
{
public:

    ExternalServer();
    ~ExternalServer();
    ExternalServer(ExternalServer const&) = delete;
    ExternalServer& operator=(ExternalServer const&) = delete;

    // -------------------------------------------------------------------------
    //! Listens on all the addresses of the machine.
    //! @param p_port TCP port; 0 lets the system choose one (see @ref port).
    //! @return A failure when the port cannot be opened.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> listen(unsigned short p_port);

    //! @return The port listened to.
    [[nodiscard]] unsigned short port() const;

    // -------------------------------------------------------------------------
    //! Accepts a client when there is none, then reads what it sent.
    //! @return The whole lines received since the last call, without their
    //!   end of line.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<std::string> receive();

    // -------------------------------------------------------------------------
    //! Sends a line to the client, and its end of line; blocks until it is
    //! sent. Does nothing without a client.
    // -------------------------------------------------------------------------
    void send(std::string const& p_line);

    //! @return True while a client is connected.
    [[nodiscard]] bool connected() const;

    // -------------------------------------------------------------------------
    //! @return True once after a client left: the host may end its run.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool takeDisconnected();

private:

    struct Sockets;
    //! The SFML sockets, out of this header.
    std::unique_ptr<Sockets> m_sockets;
    //! Bytes of a line not ended yet.
    std::string m_pending;
    //! A client left since the last @ref takeDisconnected.
    bool m_disconnected = false;
};

} // namespace robotik
