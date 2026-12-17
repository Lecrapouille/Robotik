// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/ExternalSession.hpp"

#include "RobotIK/Simulation/Backends/External/ExternalWorld.hpp"
#include "RobotIK/Simulation/Story/Story.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Simulation/Assets/Config.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace robotik
{

// ----------------------------------------------------------------------------
//! A string as a JSON string, quotes included.
static std::string quoted(std::string const& p_text)
{
    std::string out = "\"";
    for (char const c : p_text)
    {
        switch (c)
        {
            case '"':
                out += "\\\"";
                break;
            case '\\':
                out += "\\\\";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                if (static_cast<unsigned char>(c) < 0x20U)
                {
                    char escaped[8];
                    std::snprintf(escaped,
                                  sizeof(escaped),
                                  "\\u%04x",
                                  static_cast<unsigned>(c));
                    out += escaped;
                }
                else
                {
                    out += c;
                }
        }
    }
    return out + "\"";
}

// ----------------------------------------------------------------------------
//! A finite number as JSON, with ten significant digits.
static std::string number(double p_value)
{
    std::ostringstream out;
    out.precision(10);
    out << p_value;
    return out.str();
}

// ----------------------------------------------------------------------------
//! @return True for the term of a query that @p p_queries names:
//!   "(skill_succeeded CheckIn)" for skill_succeeded.
static bool isTermOf(std::string const& p_name,
                     std::vector<std::string> const& p_queries)
{
    if (p_name.size() < 3U || p_name.front() != '(' || p_name.back() != ')')
    {
        return false;
    }
    std::string const head =
        p_name.substr(1U, p_name.find_first_of(" )") - 1U);
    return std::ranges::find(p_queries, head) != p_queries.end();
}

// -----------------------------------------------------------------------------
ExternalSession::ExternalSession(Simulation& p_simulation,
                                 std::function<void(Seconds)> p_step)
    : m_simulation(p_simulation), m_step(std::move(p_step))
{
    if (!m_step)
    {
        m_step = [this](Seconds p_dt) { m_simulation.step(p_dt); };
    }
    if (m_simulation.cell().external() == nullptr)
    {
        throw std::invalid_argument(
            "the scenario " + m_simulation.scenario().file.string() +
            " is not played by another simulator: give it physics: { "
            "backend: external }");
    }
}

// ----------------------------------------------------------------------------
std::string jsonRpcId(ConfigNode const& p_request)
{
    ConfigNode const& id = p_request.at("id");
    if (!id.isScalar())
    {
        return "null";
    }
    std::string const& text = id.scalar();
    char* end = nullptr;
    (void)std::strtod(text.c_str(), &end);
    bool const numeric = !text.empty() && end == text.c_str() + text.size();
    return numeric ? text : quoted(text);
}

// ----------------------------------------------------------------------------
std::string jsonRpcResult(std::string const& p_id, std::string const& p_result)
{
    return "{\"jsonrpc\": \"2.0\", \"id\": " + p_id + ", \"result\": " +
           p_result + "}";
}

// ----------------------------------------------------------------------------
std::string jsonRpcError(std::string const& p_id,
                         int p_code,
                         std::string const& p_message)
{
    return "{\"jsonrpc\": \"2.0\", \"id\": " + p_id +
           ", \"error\": {\"code\": " + std::to_string(p_code) +
           ", \"message\": " + quoted(p_message) + "}}";
}

// -----------------------------------------------------------------------------
std::string ExternalSession::handle(std::string const& p_line)
{
    Result<ConfigNode> const parsed = ConfigNode::parse(p_line);
    if (!parsed)
    {
        return jsonRpcError("null", PARSE_ERROR, "parse error: " + parsed.error());
    }
    ConfigNode const& request = parsed.value();
    if (!request.isMap() || request.text("jsonrpc") != "2.0" ||
        request.text("method").empty())
    {
        return jsonRpcError(
            "null",
            INVALID_REQUEST,
            "invalid request: a JSON object with \"jsonrpc\": \"2.0\" and a "
            "\"method\"");
    }
    // A request without id is a notification: it gets no answer.
    bool const notification = !request.has("id");
    std::string const id = jsonRpcId(request);
    std::string const method = request.text("method");
    if (method != "reset" && method != "step" && method != "conclude" &&
        method != "quit")
    {
        return notification
                   ? std::string()
                   : jsonRpcError(id,
                                 METHOD_NOT_FOUND,
                                 "unknown method '" + method +
                                     "' (known: reset, step, conclude, quit)");
    }
    ConfigNode const& params = request.at("params");
    Result<void> played = success();
    if (!params.isNull() && !params.isMap())
    {
        played = failure("params must be an object");
    }
    else
    {
        // The cell throws std::invalid_argument for what it refuses (a
        // speaker the robot does not have): the request is refused, the
        // session goes on.
        try
        {
            played = play(method, params);
        }
        catch (std::invalid_argument const& p_error)
        {
            played = failure(p_error.what());
        }
    }
    if (notification || !m_running)
    {
        return std::string();
    }
    if (!played)
    {
        return jsonRpcError(id, INVALID_PARAMS, played.error());
    }
    return jsonRpcResult(id, answer());
}

// -----------------------------------------------------------------------------
Result<void> ExternalSession::play(std::string const& p_method,
                                   ConfigNode const& p_params)
{
    if (p_method == "reset")
    {
        return reset(p_params);
    }
    if (p_method == "step")
    {
        return step(p_params);
    }
    if (p_method == "conclude")
    {
        m_simulation.conclude();
        return success();
    }
    m_running = false; // quit
    return success();
}

// -----------------------------------------------------------------------------
Result<void> ExternalSession::reset(ConfigNode const& p_message)
{
    // Without a seed, the episode keeps the seed of the run (the one an
    // experiment chose).
    Seed seed = m_simulation.seed();
    if (p_message.has("seed"))
    {
        Result<std::uint32_t> const given = p_message.count("seed", 0U);
        if (!given)
        {
            return failure(given.error());
        }
        seed = Seed{ given.value() };
    }
    ExternalWorld& world = *m_simulation.cell().external();
    ExternalWorld const before = world;
    world.clear();
    if (Result<void> read = this->read(p_message, true); !read)
    {
        world = before;
        return read;
    }
    m_simulation.reset(seed);
    m_said = 0U;
    m_logged = 0U;
    return success();
}

// -----------------------------------------------------------------------------
Result<void> ExternalSession::step(ConfigNode const& p_message)
{
    ExternalWorld& world = *m_simulation.cell().external();
    Result<double> const time = p_message.number("time", world.getTime().value());
    if (!time)
    {
        return failure(time.error());
    }
    Seconds const dt = Seconds(time.value()) - world.getTime();
    if (!(dt.value() > 0.0))
    {
        return failure("the time must move forward: " +
                       number(time.value()) + " s after " +
                       number(world.getTime().value()) + " s");
    }
    Result<std::vector<Sentence>> said = hear(p_message.at("said"));
    if (!said)
    {
        return failure(said.error());
    }
    ExternalWorld const before = world;
    if (Result<void> read = this->read(p_message, false); !read)
    {
        world = before;
        return read;
    }
    world.setTime(Seconds(time.value()));
    for (Sentence& sentence : said.value())
    {
        sentence.speaker->say(std::move(sentence.id),
                              std::move(sentence.text),
                              std::move(sentence.to),
                              sentence.now);
    }
    m_step(dt);
    return success();
}

// -----------------------------------------------------------------------------
Result<void> ExternalSession::read(ConfigNode const& p_message, bool p_reset)
{
    RoboticCell const& cell = m_simulation.cell();
    CellDesc const& desc = cell.getDesc();
    ExternalWorld& world = *m_simulation.cell().external();
    for (auto const& [id, node] : p_message.at("poses").entries())
    {
        Result<Pose> const pose = node.asPose();
        if (!pose)
        {
            return failure("pose of '" + id + "': " + pose.error());
        }
        EntityDesc const* entity = findEntity(desc, id);
        if (entity == nullptr)
        {
            continue; // a model of the other simulator the world does not name
        }
        switch (entity->type)
        {
            case EntityDesc::Type::Robot:
                world.setBase(id, pose.value());
                break;
            case EntityDesc::Type::Actor:
            case EntityDesc::Type::Prop:
                if (!p_reset)
                {
                    return failure("'" + id + "' is " +
                                   (entity->type == EntityDesc::Type::Actor
                                        ? "an actor: the story moves it"
                                        : "a prop: it moves only at a reset"));
                }
                world.setPose(id, pose.value());
                break;
            case EntityDesc::Type::Tool:
            case EntityDesc::Type::Body:
                world.setPose(id, pose.value());
                break;
        }
    }
    for (auto const& [robot, joints] : p_message.at("joints").entries())
    {
        if (cell.findRuntime(robot) == nullptr)
        {
            return failure("joints of '" + robot + "': no such robot");
        }
        auto const& set = cell.requireRuntime(robot).robot().getJoints();
        for (auto const& [joint, value] : joints.entries())
        {
            std::optional<double> const position = value.asNumber();
            if (!position)
            {
                return failure("joint '" + joint + "' of '" + robot +
                               "' is no number");
            }
            if (set.find(joint) == NO_JOINT)
            {
                return failure("'" + robot + "' has no joint '" + joint + "'");
            }
            world.setJoint(robot, joint, *position);
        }
    }
    for (auto const& [name, node] : p_message.at("values").entries())
    {
        std::optional<double> const value = node.asNumber();
        if (!value)
        {
            return failure("value '" + name + "' is no number");
        }
        if (std::ranges::find(desc.physics.external_metrics, name) ==
                desc.physics.external_metrics.end() &&
            !isTermOf(name, desc.physics.external_queries))
        {
            return failure("value '" + name +
                           "': no metric nor query of physics.metrics and "
                           "physics.queries");
        }
        world.setValue(name, *value);
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<std::vector<ExternalSession::Sentence>>
ExternalSession::hear(ConfigNode const& p_said)
{
    std::vector<Sentence> sentences;
    RoboticCell& cell = m_simulation.cell();
    for (ConfigNode const& sentence : p_said.items())
    {
        std::string const speaker = sentence.text("speaker");
        RobotRuntime* runtime = cell.findRuntime(speaker);
        if (runtime == nullptr)
        {
            return failure("said: '" + speaker + "' is no robot");
        }
        auto* voice = runtime->robot().getActuators().findFirst<Speaker>();
        if (voice == nullptr)
        {
            return failure("said: '" + speaker +
                           "' has no speaker in the world file");
        }
        sentences.push_back(Sentence{ voice,
                                      runtime->getTime(),
                                      sentence.text("id"),
                                      sentence.text("text"),
                                      sentence.text("to") });
    }
    return sentences;
}

// -----------------------------------------------------------------------------
std::string ExternalSession::answer()
{
    std::ostringstream out;
    out << "{\"time\": " << number(m_simulation.time().value())
        << ", \"actors\": [";
    Story const* story = m_simulation.mission().story();
    char const* comma = "";
    for (EntityDesc const& entity : m_simulation.cell().getDesc().entities)
    {
        if (entity.type != EntityDesc::Type::Actor || story == nullptr)
        {
            continue;
        }
        Vector3 const at = m_simulation.cell().requirePose(entity.id).position;
        std::string speech;
        if (story->requireSpeaking(entity.id))
        {
            for (Utterance const& said : story->utterances())
            {
                speech = said.speaker == entity.id ? said.text : speech;
            }
        }
        out << comma << "{\"id\": " << quoted(entity.id) << ", \"position\": ["
            << number(at.x) << ", " << number(at.y) << ", " << number(at.z)
            << "], \"heading\": "
            << number(story->requireHeading(entity.id).value())
            << ", \"shown\": "
            << (story->requireShown(entity.id) ? "true" : "false")
            << ", \"speed\": "
            << number(story->requireSpeed(entity.id).value())
            << ", \"speech\": " << quoted(speech) << "}";
        comma = ", ";
    }
    out << "], \"said\": [";
    comma = "";
    if (story != nullptr)
    {
        std::vector<Utterance> const& said = story->utterances();
        for (; m_said < said.size(); ++m_said)
        {
            Utterance const& sentence = said[m_said];
            if (!story->isActor(sentence.speaker))
            {
                continue; // the robot said it: the other simulator knows
            }
            out << comma << "{\"speaker\": " << quoted(sentence.speaker)
                << ", \"id\": " << quoted(sentence.id)
                << ", \"text\": " << quoted(sentence.text)
                << ", \"to\": " << quoted(sentence.to) << "}";
            comma = ", ";
        }
    }
    out << "], \"log\": [";
    comma = "";
    if (story != nullptr)
    {
        std::vector<std::string> const& log = story->log();
        for (; m_logged < log.size(); ++m_logged)
        {
            out << comma << quoted(log[m_logged]);
            comma = ", ";
        }
    }
    out << "], \"checks\": [";
    comma = "";
    for (Check const& check : m_simulation.checks())
    {
        out << comma << "{\"name\": " << quoted(check.text)
            << ", \"phase\": " << quoted(toString(check.phase))
            << ", \"verdict\": " << quoted(toString(check.verdict))
            << ", \"ok\": " << (ok(check) ? "true" : "false")
            << ", \"detail\": " << quoted(check.detail)
            << ", \"time\": " << number(check.time.value()) << "}";
        comma = ", ";
    }
    bool const finished = m_simulation.finished();
    out << "], \"outcome\": " << quoted(toString(m_simulation.outcome()))
        << ", \"passed\": "
        << (finished ? (m_simulation.passed() ? "true" : "false") : "null")
        << "}";
    return out.str();
}

} // namespace robotik
