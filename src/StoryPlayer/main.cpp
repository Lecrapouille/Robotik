// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file main.cpp
/// Plays the story of a scenario for another program: a bridge to another
/// simulator sends the time, the poses of its entities and what its robot
/// said; RobotIK-Story answers where the actors are and what they say.
///
/// The two programs talk with one JSON object per line, on the standard
/// input and output of RobotIK-Story (doc/reference/story-player.md). Only
/// the story and the assertions of the scenario are played: no physics, no
/// robot, no controller.
///
/// Exit code: 0 at the end of the input or after a @c quit, 1 when the
/// scenario cannot be loaded.

#include "RobotIK/Common/Config.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Mission/Story/Story.hpp"
#include "RobotIK/Mission/Story/StoryQueries.hpp"
#include "RobotIK/Mission/Story/StoryWorld.hpp"
#include "RobotIK/Package/Plugin/PluginSession.hpp"
#include "RobotIK/Package/Scenario/PackagePath.hpp"
#include "RobotIK/Package/Scenario/Assertions.hpp"
#include "RobotIK/Package/Scenario/Scenario.hpp"

#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

// ****************************************************************************
/// The world of the other program, as the story sees it: the poses it sent,
/// the actors the story moved, the values its conditions read.
// ****************************************************************************
class RemoteWorld final: public robotik::StoryWorld
{
public:

    /// What the story shows of an actor, sent back at each step.
    struct Actor
    {
        double heading = 0.0;
        bool shown = true;
        std::string clip;
        double speed = 0.0;
        std::string speech;
        std::string expression;
        double weight = 0.0;
    };

    // ------------------------------------------------------------------------
    /// Back to the poses of the world file; no value, time 0.
    // ------------------------------------------------------------------------
    void reset(robotik::CellDesc const& p_desc)
    {
        m_poses.clear();
        m_actors.clear();
        m_values.clear();
        m_time = robotik::Seconds(0.0);
        for (robotik::EntityDesc const& entity : p_desc.entities)
        {
            m_poses[entity.id] = entity.pose;
            if (entity.type == robotik::EntityDesc::Type::Actor)
            {
                m_actors[entity.id].heading = yaw(entity.pose.rotation).value();
            }
        }
    }

    void setTime(robotik::Seconds p_time)
    {
        m_time = p_time;
    }

    // ------------------------------------------------------------------------
    /// Sets where an entity of the other program is.
    /// @throws std::invalid_argument for an actor: the story moves them.
    // ------------------------------------------------------------------------
    void setPose(std::string const& p_id, robotik::Pose const& p_pose)
    {
        if (m_actors.contains(p_id))
        {
            throw std::invalid_argument("'" + p_id + "' is an actor: the story moves it");
        }
        m_poses[p_id] = p_pose;
    }

    void setValue(std::string const& p_name, double p_value)
    {
        m_values[p_name] = p_value;
    }

    [[nodiscard]] std::map<std::string, double> const& getValues() const
    {
        return m_values;
    }

    [[nodiscard]] std::map<std::string, Actor> const& getActors() const
    {
        return m_actors;
    }

    // --- StoryWorld ---------------------------------------------------------

    [[nodiscard]] robotik::Seconds getTime() const override
    {
        return m_time;
    }

    [[nodiscard]] robotik::Metrics getMetrics() const override
    {
        robotik::Metrics metrics;
        metrics.set("time", m_time.value());
        for (auto const& [name, value] : m_values)
        {
            metrics.set(name, value);
        }
        return metrics;
    }

    // A frame (visitor.head) is read as its entity: the other program sends
    // the poses of the entities only.
    [[nodiscard]] robotik::Pose requirePose(std::string_view p_id) const override
    {
        std::string id(p_id.substr(0U, p_id.find('.')));
        auto const found = m_poses.find(id);
        if (found == m_poses.end())
        {
            throw std::invalid_argument("the world has no entity '" + id + "'");
        }
        return found->second;
    }

    void placeActor(std::string_view p_id,
                    robotik::Vector3 const& p_at,
                    robotik::Radians p_heading) override
    {
        std::string const id(p_id);
        m_poses[id] = robotik::Pose{
            p_at,
            robotik::Quaternion::fromAngleAxis(p_heading, robotik::Vector3(0.0, 0.0, 1.0))
        };
        m_actors[id].heading = p_heading.value();
    }

    void animateActor(std::string_view p_id,
                      std::string const& p_clip,
                      robotik::Seconds /*p_fade*/,
                      bool /*p_loop*/,
                      robotik::LinearVelocity p_ground_speed) override
    {
        Actor& actor = m_actors[std::string(p_id)];
        actor.clip = p_clip;
        actor.speed = p_ground_speed.value();
    }

    void showSpeech(std::string_view p_id,
                    std::string const& p_text,
                    robotik::Length /*p_above*/) override
    {
        m_actors[std::string(p_id)].speech = p_text;
    }

    void setExpression(std::string_view p_id,
                       std::string const& p_name,
                       double p_weight) override
    {
        Actor& actor = m_actors[std::string(p_id)];
        actor.expression = p_name;
        actor.weight = p_weight;
    }

    void setShown(std::string_view p_id, bool p_shown) override
    {
        m_actors[std::string(p_id)].shown = p_shown;
    }

private:

    robotik::Seconds m_time{ 0.0 };
    std::map<std::string, robotik::Pose, std::less<>> m_poses;
    std::map<std::string, Actor> m_actors;
    std::map<std::string, double> m_values;
};

/// A string as a JSON string, quotes included.
std::string quoted(std::string const& p_text)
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
                    std::snprintf(escaped, sizeof(escaped), "\\u%04x", static_cast<unsigned>(c));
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

/// A number as JSON.
std::string number(double p_value)
{
    std::ostringstream out;
    out.precision(10);
    out << p_value;
    return out.str();
}

// ****************************************************************************
/// The story of one scenario and the world it plays on, driven by the
/// messages of the other program.
// ****************************************************************************
class Player
{
public:

    explicit Player(robotik::Scenario p_scenario) : m_scenario(std::move(p_scenario)) {}

    // ------------------------------------------------------------------------
    /// Plays one message and answers it.
    /// @return False after a @c quit.
    // ------------------------------------------------------------------------
    bool handle(std::string const& p_line, std::ostream& p_out)
    {
        robotik::Result<robotik::ConfigNode> parsed = robotik::ConfigNode::parse(p_line);
        if (!parsed)
        {
            p_out << "{\"error\": " << quoted("not a JSON object: " + parsed.error()) << "}\n";
            return true;
        }
        robotik::ConfigNode const& message = parsed.value();
        std::string const op = message.text("op");
        try
        {
            if (op == "reset")
            {
                reset(message);
            }
            else if (op == "step")
            {
                step(message);
            }
            else if (op == "conclude")
            {
                requireStory();
                finish("concluded");
            }
            else if (op == "quit")
            {
                return false;
            }
            else
            {
                throw std::invalid_argument("unknown op '" + op +
                                            "' (known: reset, step, conclude, quit)");
            }
        }
        catch (std::exception const& p_error)
        {
            p_out << "{\"error\": " << quoted(p_error.what()) << "}\n";
            return true;
        }
        answer(p_out);
        return true;
    }

private:

    /// Builds the story again: the values of the message name the metrics
    /// its conditions may read.
    void reset(robotik::ConfigNode const& p_message)
    {
        m_world.reset(m_scenario.cell);
        read(p_message);
        robotik::ConditionVocabulary vocabulary;
        vocabulary.metrics.push_back("time");
        for (auto const& [name, value] : m_world.getValues())
        {
            vocabulary.metrics.push_back(name);
        }
        vocabulary.queries = robotik::storyQueries(
            m_scenario.mission.story,
            m_scenario.cell,
            [this] { return static_cast<robotik::Story const*>(m_story.get()); },
            [this](std::string_view p_id) { return m_world.requirePose(p_id); });
        m_story.reset();
        m_story = std::make_unique<robotik::Story>(
            m_scenario.mission.story,
            m_scenario.cell,
            [&vocabulary](std::string_view p_text)
            { return robotik::compileCondition(p_text, vocabulary); },
            m_no_actions);
        robotik::Result<std::uint32_t> const seed = p_message.count("seed", 1U);
        if (!seed)
        {
            throw std::invalid_argument(seed.error());
        }
        m_story->reset(m_world, robotik::Seed{ seed.value() });
        m_said = 0U;
        m_logged = 0U;

        // The assertions and the end of the run, read with the same words.
        // One that reads what only a Mission measures (a metric of a plugin,
        // a query on a simulated robot) is skipped, and told.
        m_skipped.clear();
        std::vector<robotik::AssertionSpec> judged;
        for (robotik::AssertionSpec const& spec : m_scenario.assertions)
        {
            std::vector<std::string> const texts =
                spec.phase == robotik::AssertionPhase::Sequence ? spec.sequence
                                                                : std::vector<std::string>{ spec.condition };
            std::string error;
            for (std::string const& text : texts)
            {
                if (robotik::Result<robotik::Condition> const condition =
                        robotik::compileCondition(text, vocabulary);
                    !condition && error.empty())
                {
                    error = condition.error();
                }
            }
            if (error.empty())
            {
                judged.push_back(spec);
            }
            else
            {
                m_skipped.emplace_back(spec.name.empty() ? texts.front() : spec.name, error);
            }
        }
        m_assertions = robotik::AssertionEngine(std::move(judged));
        m_conditions.clear();
        for (std::string const& text : m_assertions.conditions())
        {
            m_conditions.push_back(robotik::compileCondition(text, vocabulary).take());
        }
        m_stop_when.reset();
        if (!m_scenario.stop_when.empty())
        {
            robotik::Result<robotik::Condition> stop = robotik::compileCondition(m_scenario.stop_when, vocabulary);
            if (stop)
            {
                m_stop_when = std::move(stop).value();
            }
            else
            {
                m_skipped.emplace_back("stop_when " + m_scenario.stop_when, stop.error());
            }
        }
        m_outcome.clear();
    }

    void requireStory() const
    {
        if (!m_story)
        {
            throw std::invalid_argument("send a reset first");
        }
    }

    /// Judges the assertions due now; ends the run as a Simulation does: an
    /// assertion with stop: true failed, stop_when holds, or the timeout.
    void judge()
    {
        if (!m_outcome.empty())
        {
            return; // the verdicts are final
        }
        robotik::Metrics const metrics = m_world.getMetrics();
        m_assertions.update(m_world.getTime(),
                            [this, &metrics](std::size_t p_condition)
                            { return robotik::evaluate(m_conditions[p_condition], metrics); });
        if (m_assertions.stopRequested())
        {
            finish("assertion_failed");
        }
        else if (m_stop_when && robotik::evaluate(*m_stop_when, metrics).holds)
        {
            finish("stop_when");
        }
        else if (m_scenario.timeout.value() > 0.0 && m_world.getTime() >= m_scenario.timeout)
        {
            finish("timeout");
        }
    }

    /// Gives every pending assertion its final verdict.
    void finish(std::string const& p_outcome)
    {
        if (!m_outcome.empty())
        {
            return;
        }
        m_outcome = p_outcome;
        robotik::Metrics const metrics = m_world.getMetrics();
        m_assertions.conclude(m_world.getTime(),
                              [this, &metrics](std::size_t p_condition)
                              { return robotik::evaluate(m_conditions[p_condition], metrics); });
    }

    /// Moves the time, hears the robot, plays one step of the story.
    void step(robotik::ConfigNode const& p_message)
    {
        requireStory();
        robotik::Seconds const before = m_world.getTime();
        read(p_message);
        robotik::Seconds const dt = m_world.getTime() - before;
        if (dt.value() < 0.0)
        {
            throw std::invalid_argument("the time went back");
        }
        for (robotik::ConfigNode const& sentence : p_message.at("said").items())
        {
            m_story->addUtterance(robotik::Utterance{ m_world.getTime(),
                                                      sentence.text("speaker"),
                                                      sentence.text("id"),
                                                      sentence.text("text"),
                                                      sentence.text("to") });
        }
        m_story->step(m_world, dt);
        judge();
    }

    /// Reads the time, the poses and the values of a message.
    void read(robotik::ConfigNode const& p_message)
    {
        robotik::Result<double> const time = p_message.number("time", m_world.getTime().value());
        if (!time)
        {
            throw std::invalid_argument(time.error());
        }
        m_world.setTime(robotik::Seconds(time.value()));
        for (auto const& [id, pose] : p_message.at("poses").entries())
        {
            robotik::Result<robotik::Pose> const read = pose.asPose();
            if (!read)
            {
                throw std::invalid_argument("pose of '" + id + "': " + read.error());
            }
            m_world.setPose(id, read.value());
        }
        for (auto const& [name, value] : p_message.at("values").entries())
        {
            std::optional<double> const read = value.asNumber();
            if (!read)
            {
                throw std::invalid_argument("value '" + name + "' is no number");
            }
            m_world.setValue(name, *read);
        }
    }

    /// The actors now, and the sentences and log lines since the last
    /// answer.
    void answer(std::ostream& p_out)
    {
        p_out << "{\"time\": " << number(m_world.getTime().value()) << ", \"actors\": [";
        char const* comma = "";
        for (auto const& [id, actor] : m_world.getActors())
        {
            robotik::Vector3 const at = m_world.requirePose(id).position;
            p_out << comma << "{\"id\": " << quoted(id) << ", \"position\": [" << number(at.x)
                  << ", " << number(at.y) << ", " << number(at.z)
                  << "], \"heading\": " << number(actor.heading)
                  << ", \"shown\": " << (actor.shown ? "true" : "false")
                  << ", \"clip\": " << quoted(actor.clip) << ", \"speed\": " << number(actor.speed)
                  << ", \"speech\": " << quoted(actor.speech)
                  << ", \"expression\": " << quoted(actor.expression)
                  << ", \"weight\": " << number(actor.weight) << "}";
            comma = ", ";
        }
        p_out << "], \"said\": [";
        comma = "";
        std::vector<robotik::Utterance> const& said = m_story->utterances();
        for (; m_said < said.size(); ++m_said)
        {
            robotik::Utterance const& sentence = said[m_said];
            if (!m_story->isActor(sentence.speaker))
            {
                continue; // the other program said it
            }
            p_out << comma << "{\"speaker\": " << quoted(sentence.speaker)
                  << ", \"id\": " << quoted(sentence.id) << ", \"text\": " << quoted(sentence.text)
                  << ", \"to\": " << quoted(sentence.to) << "}";
            comma = ", ";
        }
        p_out << "], \"log\": [";
        comma = "";
        std::vector<std::string> const& log = m_story->log();
        for (; m_logged < log.size(); ++m_logged)
        {
            p_out << comma << quoted(log[m_logged]);
            comma = ", ";
        }
        p_out << "], \"checks\": [";
        comma = "";
        for (robotik::Check const& check : m_assertions.checks())
        {
            p_out << comma << "{\"name\": " << quoted(check.text)
                  << ", \"phase\": " << quoted(robotik::toString(check.phase))
                  << ", \"verdict\": " << quoted(robotik::toString(check.verdict))
                  << ", \"ok\": " << (robotik::ok(check) ? "true" : "false")
                  << ", \"detail\": " << quoted(check.detail)
                  << ", \"time\": " << number(check.time.value()) << "}";
            comma = ", ";
        }
        p_out << "], \"skipped\": [";
        comma = "";
        for (auto const& [name, reason] : m_skipped)
        {
            p_out << comma << "{\"name\": " << quoted(name) << ", \"reason\": " << quoted(reason) << "}";
            comma = ", ";
        }
        p_out << "], \"outcome\": " << quoted(m_outcome.empty() ? "running" : m_outcome)
              << ", \"passed\": "
              << (m_outcome.empty() ? "null" : (m_assertions.passed() ? "true" : "false")) << "}\n";
    }

    robotik::Scenario m_scenario;
    RemoteWorld m_world;
    /// The story has no action of a plugin: no plugin is loaded.
    std::vector<robotik::CustomStoryAction> const m_no_actions;
    std::unique_ptr<robotik::Story> m_story;
    /// Sentences and log lines already sent.
    std::size_t m_said = 0U;
    std::size_t m_logged = 0U;
    robotik::AssertionEngine m_assertions;
    /// The conditions of the assertions, aligned with
    /// AssertionEngine::conditions.
    std::vector<robotik::Condition> m_conditions;
    std::optional<robotik::Condition> m_stop_when;
    /// The assertions (and stop_when) that read what this program does not
    /// measure, with the reason.
    std::vector<std::pair<std::string, std::string>> m_skipped;
    /// Why the run ended (timeout, stop_when, assertion_failed, concluded);
    /// empty while it runs.
    std::string m_outcome;
};

} // namespace

int main(int argc, char** argv)
{
    if (argc != 2)
    {
        std::cerr << "usage: RobotIK-Story <x.scenario.yaml>\n"
                     "  then one JSON message per line on the standard input "
                     "(doc/reference/story-player.md)\n";
        return 1;
    }
    std::filesystem::path const file(argv[1]);
    // The asset packs of the packages: the world may take a robot or a
    // person from the pack of another plugin. No plugin library is loaded.
    robotik::Result<std::filesystem::path> const package = robotik::packageRoot(file);
    if (!package)
    {
        std::cerr << "RobotIK-Story: " << package.error() << '\n';
        return 1;
    }
    robotik::PluginSession packages;
    packages.setHeadless(true);
    packages.scan(package.value());
    robotik::Result<robotik::Scenario> scenario = robotik::loadScenario(file, packages.assets());
    if (!scenario)
    {
        std::cerr << "RobotIK-Story: " << scenario.error() << '\n';
        return 1;
    }
    Player player(std::move(scenario).value());
    std::string line;
    while (std::getline(std::cin, line))
    {
        if (line.empty())
        {
            continue;
        }
        bool const go_on = player.handle(line, std::cout);
        std::cout.flush();
        if (!go_on)
        {
            break;
        }
    }
    return 0;
}
