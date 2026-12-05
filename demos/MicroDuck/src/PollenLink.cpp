// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. See LICENSING.md for details.

#include "PollenLink.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstring>
#include <sstream>

//! Longest line accepted from Pollen.
#define MAX_LINE 65536U

// -----------------------------------------------------------------------------
//! Configures bounded waits on a socket owned by this connection.
static robotik::Result<void> configure(int p_socket)
{
    timeval const timeout{ 1, 0 };
    if (p_socket < 0 ||
        setsockopt(
            p_socket, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0 ||
        setsockopt(
            p_socket, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) < 0)
    {
        return robotik::failure("Pollen socket: " +
                                std::string(std::strerror(errno)));
    }
    return robotik::success();
}

// -----------------------------------------------------------------------------
PollenLink::~PollenLink()
{
    close();
}

// -----------------------------------------------------------------------------
void PollenLink::close() noexcept
{
    if (m_robot.socket >= 0)
    {
        // A notification needs no reply. The daemon also expires stale intents.
        constexpr char STOP[] =
            "{\"jsonrpc\":\"2.0\",\"method\":\"robot.move\","
            "\"params\":{\"vx\":0,\"vy\":0,\"vyaw\":0}}\n";
        (void)::send(m_robot.socket,
                     STOP,
                     sizeof(STOP) - 1U,
                     MSG_NOSIGNAL | MSG_DONTWAIT);
        ::close(m_robot.socket);
    }
    if (m_body.socket >= 0)
    {
        ::close(m_body.socket);
    }
    m_robot = {};
    m_body = {};
}

// -----------------------------------------------------------------------------
robotik::Result<void> PollenLink::open(std::string const& p_socket,
                                       unsigned short p_port)
{
    close();
    sockaddr_un robot{};
    robot.sun_family = AF_UNIX;
    if (p_socket.size() >= sizeof(robot.sun_path))
    {
        return robotik::failure("Pollen robot_socket is too long: " + p_socket);
    }
    std::memcpy(robot.sun_path, p_socket.c_str(), p_socket.size() + 1U);
    m_robot.socket = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    ROBOTIK_TRY(configure(m_robot.socket));
    if (connect(m_robot.socket,
                reinterpret_cast<sockaddr*>(&robot),
                sizeof(robot)) < 0)
    {
        std::string const error = std::strerror(errno);
        close();
        return robotik::failure("Pollen robotd at " + p_socket + ": " + error +
                                "; start the Pollen simulator first");
    }

    sockaddr_in body{};
    body.sin_family = AF_INET;
    body.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    body.sin_port = htons(p_port);
    m_body.socket = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    ROBOTIK_TRY(configure(m_body.socket));
    if (connect(m_body.socket,
                reinterpret_cast<sockaddr*>(&body),
                sizeof(body)) < 0)
    {
        std::string const error = std::strerror(errno);
        close();
        return robotik::failure("Pollen duck-body on 127.0.0.1:" +
                                std::to_string(p_port) + ": " + error);
    }
    robotik::ConfigNode hello;
    ROBOTIK_TRY_ASSIGN(hello,
                       exchange(m_body, "{\"op\":\"hello\",\"protocol\":1}"));
    if (hello.at("protocol").asNumber() != 1.0)
    {
        close();
        return robotik::failure("Pollen duck-body must speak protocol 1");
    }
    return move({});
}

// -----------------------------------------------------------------------------
robotik::Result<void> PollenLink::send(int p_socket, std::string const& p_line)
{
    std::string const line = p_line + '\n';
    std::size_t sent = 0;
    while (sent < line.size())
    {
        ssize_t const count = ::send(
            p_socket, line.data() + sent, line.size() - sent, MSG_NOSIGNAL);
        if (count < 0 && errno == EINTR)
        {
            continue;
        }
        if (count <= 0)
        {
            return robotik::failure("Pollen send: " +
                                    std::string(std::strerror(errno)));
        }
        sent += static_cast<std::size_t>(count);
    }
    return robotik::success();
}

// -----------------------------------------------------------------------------
robotik::Result<std::string> PollenLink::line(Stream& p_stream)
{
    for (;;)
    {
        std::size_t const end = p_stream.pending.find('\n');
        if (end != std::string::npos)
        {
            std::string result = p_stream.pending.substr(0, end);
            p_stream.pending.erase(0, end + 1U);
            return result;
        }
        if (p_stream.pending.size() > MAX_LINE)
        {
            return robotik::failure("Pollen reply exceeds 64 KiB");
        }
        char chunk[4096];
        ssize_t const count = recv(p_stream.socket, chunk, sizeof(chunk), 0);
        if (count < 0 && errno == EINTR)
        {
            continue;
        }
        if (count <= 0)
        {
            return robotik::failure(
                count == 0
                    ? "Pollen connection closed"
                    : "Pollen receive: " + std::string(std::strerror(errno)));
        }
        p_stream.pending.append(chunk, static_cast<std::size_t>(count));
    }
}

// -----------------------------------------------------------------------------
robotik::Result<robotik::ConfigNode>
PollenLink::exchange(Stream& p_stream, std::string const& p_request, long p_id)
{
    ROBOTIK_TRY(send(p_stream.socket, p_request));
    for (;;)
    {
        std::string answer;
        ROBOTIK_TRY_ASSIGN(answer, line(p_stream));
        robotik::ConfigNode parsed;
        ROBOTIK_TRY_ASSIGN(parsed, robotik::ConfigNode::parse(answer));
        if (p_id != 0)
        {
            // A notification of the daemon, or the answer of another
            // request: not ours.
            auto const id = parsed.isMap() && parsed.has("id")
                                ? parsed.at("id").asNumber()
                                : std::nullopt;
            if (!id || std::lround(*id) != p_id)
            {
                continue;
            }
        }
        if (!parsed.isMap() || parsed.has("error"))
        {
            return robotik::failure("Pollen refused the request: " + answer);
        }
        return parsed;
    }
}

// -----------------------------------------------------------------------------
//! @return True when the three numbers of a velocity are finite.
static bool finite(robotik::PlanarVelocity const& p_command)
{
    return std::isfinite(p_command.forward.value()) &&
           std::isfinite(p_command.lateral.value()) &&
           std::isfinite(p_command.yaw.value());
}

// -----------------------------------------------------------------------------
robotik::Result<void> PollenLink::move(robotik::PlanarVelocity const& p_command)
{
    if (!finite(p_command))
    {
        return robotik::failure("Pollen velocity commands must be finite");
    }
    long const id = m_next_id++;
    std::ostringstream request;
    request.precision(17);
    request << "{\"jsonrpc\":\"2.0\",\"id\":" << id
            << ",\"method\":\"robot.move\",\"params\":{\"vx\":"
            << p_command.forward.value()
            << ",\"vy\":" << p_command.lateral.value()
            << ",\"vyaw\":" << p_command.yaw.value() << "}}";
    robotik::ConfigNode reply;
    ROBOTIK_TRY_ASSIGN(reply, exchange(m_robot, request.str(), id));
    bool accepted;
    ROBOTIK_TRY_ASSIGN(accepted, reply.at("result").flag("accepted", false));
    if (!accepted)
    {
        return robotik::failure("Pollen robotd did not accept robot.move");
    }
    return robotik::success();
}

// -----------------------------------------------------------------------------
robotik::Result<void> PollenLink::sound(std::string_view p_tag)
{
    for (char const character : p_tag)
    {
        if (character < 'a' || character > 'z')
        {
            return robotik::failure("Pollen sound tags are lower-case words");
        }
    }
    long const id = m_next_id++;
    std::string const request =
        "{\"jsonrpc\":\"2.0\",\"id\":" + std::to_string(id) +
        ",\"method\":\"robot.sound\",\"params\":{\"tag\":\"" +
        std::string(p_tag) + "\"}}";
    robotik::ConfigNode reply;
    ROBOTIK_TRY_ASSIGN(reply, exchange(m_robot, request, id));
    bool accepted;
    ROBOTIK_TRY_ASSIGN(accepted, reply.at("result").flag("accepted", false));
    if (!accepted)
    {
        return robotik::failure("Pollen robotd did not play the sound " +
                                std::string(p_tag));
    }
    return robotik::success();
}

// -----------------------------------------------------------------------------
robotik::Result<void>
PollenLink::head(std::array<robotik::Radians, 4> const& p_offsets)
{
    for (robotik::Radians angle : p_offsets)
    {
        if (!std::isfinite(angle.value()))
        {
            return robotik::failure("Pollen head commands must be finite");
        }
    }
    std::ostringstream request;
    request.precision(17);
    request << "{\"jsonrpc\":\"2.0\",\"method\":\"robot.head\","
               "\"params\":{\"neck_pitch\":"
            << p_offsets[0].value()
            << ",\"head_pitch\":" << p_offsets[1].value()
            << ",\"head_yaw\":" << p_offsets[2].value()
            << ",\"head_roll\":" << p_offsets[3].value() << "}}";
    return send(m_robot.socket, request.str());
}

// -----------------------------------------------------------------------------
//! Reads a finite array with the exact size required by the wire protocol.
static robotik::Result<std::vector<double>>
numbers(robotik::ConfigNode const& p_node, std::size_t p_count)
{
    if (!p_node.isSequence() || p_node.items().size() != p_count)
    {
        return robotik::failure("Pollen sample: expected " +
                                std::to_string(p_count) + " numbers");
    }
    std::vector<double> values;
    for (auto const& item : p_node.items())
    {
        auto const value = item.asNumber();
        if (!value || !std::isfinite(*value))
        {
            return robotik::failure(
                "Pollen sample contains a non-finite number");
        }
        values.push_back(*value);
    }
    return values;
}

// -----------------------------------------------------------------------------
robotik::Result<PollenLink::Sample> PollenLink::read()
{
    robotik::ConfigNode reply;
    ROBOTIK_TRY_ASSIGN(reply, exchange(m_body, "{\"op\":\"read\"}"));
    Sample sample;
    auto const time = reply.at("sim_time").asNumber();
    if (!time || !std::isfinite(*time) || *time < 0.0)
    {
        return robotik::failure(
            "Pollen simulation time must be finite and nonnegative");
    }
    sample.time = robotik::Seconds(*time);
    std::vector<double> position, quaternion, joints;
    ROBOTIK_TRY_ASSIGN(position, numbers(reply.at("trunk"), 3));
    ROBOTIK_TRY_ASSIGN(quaternion, numbers(reply.at("imu").at("quat"), 4));
    ROBOTIK_TRY_ASSIGN(joints, numbers(reply.at("positions"), JOINTS.size()));
    double const norm = std::hypot(std::hypot(quaternion[0], quaternion[1]),
                                   std::hypot(quaternion[2], quaternion[3]));
    if (std::abs(norm - 1.0) > 0.01)
    {
        return robotik::failure(
            "Pollen body quaternion is not a unit quaternion");
    }
    sample.base.position = { position[0], position[1], position[2] };
    sample.base.rotation = { quaternion[0] / norm,
                             quaternion[1] / norm,
                             quaternion[2] / norm,
                             quaternion[3] / norm };
    for (std::size_t i = 0; i < joints.size(); ++i)
    {
        sample.positions[i] = robotik::Radians(joints[i]);
    }
    return sample;
}
