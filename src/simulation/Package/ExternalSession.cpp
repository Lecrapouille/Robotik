// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/ExternalSession.hpp"

#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Simulation/Backends/External/ExternalWorld.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Story/Story.hpp"
#include "runtime/Common/Text.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <optional>
#include <sstream>
#include <utility>
#include <vector>

namespace robotik
{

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
    std::string const head = p_name.substr(1U, p_name.find_first_of(" )") - 1U);
    return std::ranges::find(p_queries, head) != p_queries.end();
}

// -----------------------------------------------------------------------------
Result<ExternalSession> ExternalSession::open(Simulation& p_simulation)
{
    if (p_simulation.cell().external() == nullptr)
    {
        return failure("the scenario " + p_simulation.scenario().file.string() +
                       " is not played by another simulator: give it physics: "
                       "{ backend: external }");
    }
    return ExternalSession(p_simulation);
}

// -----------------------------------------------------------------------------
ExternalWorld& ExternalSession::world()
{
    return *m_simulation->cell().external();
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
    return numeric ? text : jsonText(text);
}

// ----------------------------------------------------------------------------
std::string jsonRpcResult(std::string const& p_id, std::string const& p_result)
{
    return "{\"jsonrpc\": \"2.0\", \"id\": " + p_id +
           ", \"result\": " + p_result + "}";
}

// ----------------------------------------------------------------------------
std::string
jsonRpcError(std::string const& p_id, int p_code, std::string const& p_message)
{
    return "{\"jsonrpc\": \"2.0\", \"id\": " + p_id +
           ", \"error\": {\"code\": " + std::to_string(p_code) +
           ", \"message\": " + jsonText(p_message) + "}}";
}

// -----------------------------------------------------------------------------
std::string ExternalSession::handle(std::string const& p_line)
{
    Result<ConfigNode> const parsed = ConfigNode::parse(p_line);
    if (!parsed)
    {
        return jsonRpcError(
            "null", PARSE_ERROR, "parse error: " + parsed.error());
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
        // A wrong message is a Result, found before anything moved. What is
        // thrown comes later, from a skill or from the scenario logic, in the
        // middle of a step: the run is broken, not the message.
        try
        {
            played = play(method, params);
        }
        catch (std::exception const& p_error)
        {
            m_broken = p_error.what();
            return notification ? std::string()
                                : jsonRpcError(id, INTERNAL_ERROR, m_broken);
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
    // A plugin that fails ends the run without an exception.
    if (std::string const& error = m_simulation->error(); !error.empty())
    {
        return jsonRpcError(id, INTERNAL_ERROR, error);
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
        m_simulation->conclude();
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
    Seed seed = m_simulation->seed();
    if (p_message.has("seed"))
    {
        ROBOTIK_TRY_LET(given, p_message.count("seed", 0U));
        seed = Seed{ given };
    }
    ExternalWorld& world = this->world();
    ExternalWorld const before = world;
    world.clear();
    if (Result<void> read = this->read(p_message, true); !read)
    {
        world = before;
        return read;
    }
    m_simulation->reset(seed);
    // Only now: a reset that throws leaves the session broken.
    m_broken.clear();
    m_said = 0U;
    m_logged = 0U;
    return success();
}

// -----------------------------------------------------------------------------
Result<void> ExternalSession::step(ConfigNode const& p_message)
{
    if (!m_broken.empty())
    {
        return failure("the run broke (" + m_broken + "): send a reset");
    }
    ExternalWorld& world = this->world();
    ROBOTIK_TRY_LET(time, p_message.number("time", world.time().value()));
    Seconds const dt = Seconds(time) - world.time();
    if (!(dt.value() > 0.0))
    {
        return failure("the time must move forward: " + jsonNumber(time) +
                       " s after " + jsonNumber(world.time().value()) +
                       " s");
    }
    ROBOTIK_TRY_LET(said, hear(p_message.at("said")));
    ExternalWorld const before = world;
    if (Result<void> read = this->read(p_message, false); !read)
    {
        world = before;
        return read;
    }
    world.setTime(Seconds(time));
    // The other simulator said them already: a fact, not a command, so it needs
    // no right to the speaker.
    for (Sentence& sentence : said)
    {
        sentence.speaker->recordSaid({ sentence.now,
                                       std::move(sentence.id),
                                       std::move(sentence.text),
                                       std::move(sentence.to),
                                       {},
                                       {} });
    }
    m_simulation->step(dt);
    return success();
}

// -----------------------------------------------------------------------------
Result<void> ExternalSession::read(ConfigNode const& p_message, bool p_reset)
{
    SimulatedCell const& cell = m_simulation->cell();
    CellDesc const& desc = cell.desc();
    ExternalWorld& world = this->world();

    // Where things are. RobotIK moves the actors and the props itself: the
    // other simulator may only place them at a reset.
    for (auto const& [id, node] : p_message.at("poses").entries())
    {
        ROBOTIK_TRY_LET(pose, within("pose of '" + id + "'", node.asPose()));
        EntityDesc const* entity = findEntity(desc, id);
        if (entity == nullptr)
        {
            continue; // a model of the other simulator the world does not name
        }
        switch (entity->type)
        {
            case EntityDesc::Type::Robot:
                world.setBase(id, pose);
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
                world.setPose(id, pose);
                break;
            case EntityDesc::Type::Tool:
            case EntityDesc::Type::Body:
                world.setPose(id, pose);
                break;
        }
    }

    // The measured joints of each robot.
    for (auto const& [robot, joints] : p_message.at("joints").entries())
    {
        if (cell.findRuntime(robot) == nullptr)
        {
            return failure("joints of '" + robot + "': no such robot");
        }
        auto const& set = cell.requireRuntime(robot).robot().joints();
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

    // The numbers and the answers that the scenario said it would read.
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
    SimulatedCell& cell = m_simulation->cell();
    for (ConfigNode const& sentence : p_said.items())
    {
        std::string const speaker = sentence.text("speaker");
        RobotRuntime* runtime = cell.findRuntime(speaker);
        if (runtime == nullptr)
        {
            return failure("said: '" + speaker + "' is no robot");
        }
        auto* voice = runtime->robot().actuators().findFirst<Speaker>();
        if (voice == nullptr)
        {
            return failure("said: '" + speaker +
                           "' has no speaker in the world file");
        }
        sentences.push_back(Sentence{ voice,
                                      runtime->time(),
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
    out << "{\"time\": " << jsonNumber(m_simulation->time().value())
        << ", \"actors\": [";
    Story const* story = m_simulation->story();
    char const* comma = "";
    for (EntityDesc const& entity : m_simulation->cell().desc().entities)
    {
        if (entity.type != EntityDesc::Type::Actor || story == nullptr)
        {
            continue;
        }
        Vector3 const at = m_simulation->cell().requirePose(entity.id).position;
        Story::ActorView const actor = story->requireActor(entity.id);
        std::string speech;
        if (actor.speaking)
        {
            for (Utterance const& said : story->utterances())
            {
                speech = said.speaker == entity.id ? said.text : speech;
            }
        }
        out << comma << "{\"id\": " << jsonText(entity.id)
            << ", \"position\": [" << jsonNumber(at.x) << ", "
            << jsonNumber(at.y) << ", " << jsonNumber(at.z)
            << "], \"heading\": " << jsonNumber(actor.heading.value())
            << ", \"shown\": " << (actor.shown ? "true" : "false")
            << ", \"speed\": " << jsonNumber(actor.speed.value())
            << ", \"speech\": " << jsonText(speech) << "}";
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
            out << comma << "{\"speaker\": " << jsonText(sentence.speaker)
                << ", \"id\": " << jsonText(sentence.id)
                << ", \"text\": " << jsonText(sentence.text)
                << ", \"to\": " << jsonText(sentence.to) << "}";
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
            out << comma << jsonText(log[m_logged]);
            comma = ", ";
        }
    }
    out << "], \"checks\": [";
    comma = "";
    for (Check const& check : m_simulation->checks())
    {
        out << comma << "{\"name\": " << jsonText(check.text)
            << ", \"phase\": " << jsonText(toString(check.phase))
            << ", \"verdict\": " << jsonText(toString(check.verdict))
            << ", \"ok\": " << (ok(check) ? "true" : "false")
            << ", \"detail\": " << jsonText(check.detail)
            << ", \"time\": " << jsonNumber(check.time.value()) << "}";
        comma = ", ";
    }
    bool const finished = m_simulation->finished();
    out << "], \"outcome\": " << jsonText(toString(m_simulation->outcome()))
        << ", \"passed\": "
        << (finished ? (m_simulation->passed() ? "true" : "false") : "null")
        << "}";
    return out.str();
}

} // namespace robotik
