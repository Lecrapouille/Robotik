// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "ExternalServer.hpp"

#include <SFML/Network/TcpListener.hpp>
#include <SFML/Network/TcpSocket.hpp>

#include <array>
#include <cstddef>

namespace robotik
{

// ****************************************************************************
//! The listener and the socket of the client.
// ****************************************************************************
struct ExternalServer::Sockets
{
    sf::TcpListener listener;
    sf::TcpSocket client;
    bool connected = false;
};

// -----------------------------------------------------------------------------
ExternalServer::ExternalServer() : m_sockets(std::make_unique<Sockets>()) {}

// -----------------------------------------------------------------------------
ExternalServer::~ExternalServer() = default;

// -----------------------------------------------------------------------------
Result<void> ExternalServer::listen(unsigned short p_port)
{
    if (m_sockets->listener.listen(p_port) != sf::Socket::Status::Done)
    {
        return failure("cannot listen on the TCP port " +
                       std::to_string(p_port));
    }
    m_sockets->listener.setBlocking(false);
    return success();
}

// -----------------------------------------------------------------------------
unsigned short ExternalServer::port() const
{
    return m_sockets->listener.getLocalPort();
}

// -----------------------------------------------------------------------------
std::vector<std::string> ExternalServer::receive()
{
    std::vector<std::string> lines;
    if (!m_sockets->connected)
    {
        if (m_sockets->listener.accept(m_sockets->client) != sf::Socket::Status::Done)
        {
            return lines;
        }
        m_sockets->client.setBlocking(false);
        m_sockets->connected = true;
        m_pending.clear();
    }
    std::array<char, 4096> buffer{};
    for (;;)
    {
        std::size_t received = 0U;
        sf::Socket::Status const status =
            m_sockets->client.receive(buffer.data(), buffer.size(), received);
        if (status == sf::Socket::Status::Disconnected || status == sf::Socket::Status::Error)
        {
            m_sockets->client.disconnect();
            m_sockets->connected = false;
            m_disconnected = true;
            break;
        }
        if (status != sf::Socket::Status::Done && status != sf::Socket::Status::Partial)
        {
            break; // nothing more for now
        }
        m_pending.append(buffer.data(), received);
    }
    std::size_t start = 0U;
    for (std::size_t end = m_pending.find('\n'); end != std::string::npos;
         end = m_pending.find('\n', start))
    {
        std::string line = m_pending.substr(start, end - start);
        if (!line.empty() && line.back() == '\r')
        {
            line.pop_back();
        }
        if (!line.empty())
        {
            lines.push_back(std::move(line));
        }
        start = end + 1U;
    }
    m_pending.erase(0U, start);
    return lines;
}

// -----------------------------------------------------------------------------
void ExternalServer::send(std::string const& p_line)
{
    if (!m_sockets->connected)
    {
        return;
    }
    std::string const data = p_line + '\n';
    m_sockets->client.setBlocking(true);
    if (m_sockets->client.send(data.data(), data.size()) != sf::Socket::Status::Done)
    {
        m_sockets->client.disconnect();
        m_sockets->connected = false;
        m_disconnected = true;
    }
    m_sockets->client.setBlocking(false);
}

// -----------------------------------------------------------------------------
bool ExternalServer::connected() const
{
    return m_sockets->connected;
}

// -----------------------------------------------------------------------------
bool ExternalServer::takeDisconnected()
{
    bool const disconnected = m_disconnected;
    m_disconnected = false;
    return disconnected;
}

} // namespace robotik
