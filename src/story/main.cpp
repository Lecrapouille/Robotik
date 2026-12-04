// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file main.cpp
/// Connects a story to another program. That program sends the time, object
/// positions, query values and robot speech. robotik-story returns actor
/// positions and speech for each update.
///
/// The two programs talk with one JSON object per line, on the standard
/// input and output of robotik-story (doc/reference/story-player.md). Only
/// the story and the assertions of the scenario are played: no physics, no
/// robot, no controller. A query that only a mission answers (a skill that
/// succeeded) is answered by the other program, in its @c values.
///
/// @par Contract
/// - Promises: one answer line for each @c reset and @c step, and one
///   @c {"error": ...} line for a wrong message, which changes nothing.
/// - Expects: a scenario of a package; messages in time order.
/// - Errors: exit code 1 when the scenario cannot be loaded, 0 at the end of
///   the input or after a @c quit.

#include "RobotIK/Common/Config.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Mission/Story/Story.hpp"
#include "RobotIK/Mission/Story/StoryQueries.hpp"
#include "RobotIK/Mission/Story/StoryWorld.hpp"
#include "RobotIK/Package/Plugin/PluginSession.hpp"
#include "RobotIK/Package/Scenario/Assertions.hpp"
#include "RobotIK/Package/Scenario/PackagePath.hpp"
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

// ****************************************************************************
/// The world of the other program, as the story sees it: the poses it sent,
/// the actors the story moved, the values its conditions read.
// ****************************************************************************
class RemoteWorld final: public robotik::StoryWorld
{
public:

    // ************************************************************************
    /// What the story shows of an actor, sent back at each step.
    // ************************************************************************
    struct Actor
    {
        double heading = 0.0;   ///< Heading about Z (rad).
        bool shown = true;      ///< False after a @c hide.
        std::string clip;       ///< Clip to play; empty: none.
        double speed = 0.0;     ///< Ground speed of the clip (m/s).
        std::string speech;     ///< Sentence said now; empty: silent.
        std::string expression; ///< Face expression; empty: none.
        double weight = 0.0;    ///< Weight of the expression in [0, 1].
    };

    // ------------------------------------------------------------------------
    /// Back to the poses of the world file; no value, time 0.
    /// @param p_desc The world of the scenario.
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

    // ------------------------------------------------------------------------
    /// Sets the time of the world.
    /// @param p_time Time sent by the other program.
    // ------------------------------------------------------------------------
    void setTime(robotik::Seconds p_time)
    {
        m_time = p_time;
    }

    // ------------------------------------------------------------------------
    /// Sets where an entity of the other program is, or where an actor starts.
    /// @param p_id Id of the entity.
    /// @param p_pose Its pose in the world frame.
    // ------------------------------------------------------------------------
    void setPose(std::string const& p_id, robotik::Pose const& p_pose)
    {
        if (auto const actor = m_actors.find(p_id); actor != m_actors.end())
        {
            actor->second.heading = yaw(p_pose.rotation).value();
        }
        m_poses[p_id] = p_pose;
    }

    // ------------------------------------------------------------------------
    /// @return True for an actor: the story moves it after the reset.
    // ------------------------------------------------------------------------
    [[nodiscard]] bool isActor(std::string const& p_id) const
    {
        return m_actors.contains(p_id);
    }

    // ------------------------------------------------------------------------
    /// Sets a value the conditions read: a metric (@c visitor_registered),
    /// or the answer of a query written as a term (@c "(skill_succeeded
    /// CheckIn)").
    /// @param p_name Name of the metric, or the term of the query.
    /// @param p_value Its value now.
    // ------------------------------------------------------------------------
    void setValue(std::string const& p_name, double p_value)
    {
        m_values[p_name] = p_value;
    }

    // ------------------------------------------------------------------------
    /// @return The values sent since the reset, metrics and query answers.
    // ------------------------------------------------------------------------
    [[nodiscard]] std::map<std::string, double> const& getValues() const
    {
        return m_values;
    }

    // ------------------------------------------------------------------------
    /// @return What the story shows of each actor now.
    // ------------------------------------------------------------------------
    [[nodiscard]] std::map<std::string, Actor> const& getActors() const
    {
        return m_actors;
    }

    // ------------------------------------------------------------------------
    /// The answer of a query that only the other program knows.
    /// @param p_name Name of the query (@c skill_succeeded).
    /// @param p_args Its arguments (@c CheckIn).
    /// @return The value sent for the term @c "(skill_succeeded CheckIn)",
    ///   0 when none was sent yet.
    // ------------------------------------------------------------------------
    [[nodiscard]] double getQueryAnswer(std::string const& p_name,
                                        std::vector<std::string> const& p_args) const
    {
        std::string term = "(" + p_name;
        for (std::string const& arg : p_args)
        {
            term += " " + arg;
        }
        term += ")";
        auto const found = m_values.find(term);
        return found == m_values.end() ? 0.0 : found->second;
    }

    // ------------------------------------------------------------------------
    /// @return Time of the world, as the other program sent it.
    // ------------------------------------------------------------------------
    [[nodiscard]] robotik::Seconds getTime() const override
    {
        return m_time;
    }

    // ------------------------------------------------------------------------
    /// @return @c time and the metrics sent; the query answers are read by
    ///   @ref getQueryAnswer.
    // ------------------------------------------------------------------------
    [[nodiscard]] robotik::Metrics getMetrics() const override
    {
        robotik::Metrics metrics;
        metrics.set("time", m_time.value());
        for (auto const& [name, value] : m_values)
        {
            if (!isQueryTerm(name))
            {
                metrics.set(name, value);
            }
        }
        return metrics;
    }

    // ------------------------------------------------------------------------
    /// Where an entity is. A frame (@c visitor.head) is read as its entity:
    /// the other program sends the poses of the entities only.
    /// @param p_id Id of the entity, with or without a frame.
    /// @throws std::invalid_argument when the world has no such entity.
    // ------------------------------------------------------------------------
    [[nodiscard]] robotik::Pose requirePose(std::string_view p_id) const override
    {
        std::string const id(p_id.substr(0U, p_id.find('.')));
        auto const found = m_poses.find(id);
        if (found == m_poses.end())
        {
            throw std::invalid_argument("the world has no entity '" + id + "'");
        }
        return found->second;
    }

    // ------------------------------------------------------------------------
    /// Moves an actor; the next answer sends its new pose.
    // ------------------------------------------------------------------------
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

    // ------------------------------------------------------------------------
    /// Keeps the clip and its speed for the next answer; the other program
    /// blends the clips itself.
    // ------------------------------------------------------------------------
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

    // ------------------------------------------------------------------------
    /// Keeps the sentence for the next answer.
    // ------------------------------------------------------------------------
    void showSpeech(std::string_view p_id,
                    std::string const& p_text,
                    robotik::Length /*p_above*/) override
    {
        m_actors[std::string(p_id)].speech = p_text;
    }

    // ------------------------------------------------------------------------
    /// Keeps the face expression for the next answer.
    // ------------------------------------------------------------------------
    void setExpression(std::string_view p_id,
                       std::string const& p_name,
                       double p_weight) override
    {
        Actor& actor = m_actors[std::string(p_id)];
        actor.expression = p_name;
        actor.weight = p_weight;
    }

    // ------------------------------------------------------------------------
    /// Keeps the visibility for the next answer.
    // ------------------------------------------------------------------------
    void setShown(std::string_view p_id, bool p_shown) override
    {
        m_actors[std::string(p_id)].shown = p_shown;
    }

    // ------------------------------------------------------------------------
    /// @return True for the name of a query answer (@c "(said robot hi)"),
    ///   false for a metric name.
    // ------------------------------------------------------------------------
    [[nodiscard]] static bool isQueryTerm(std::string const& p_name)
    {
        return !p_name.empty() && p_name.front() == '(';
    }

private:

    /// Time sent by the other program.
    robotik::Seconds m_time{ 0.0 };
    /// Poses of every entity: sent, from the world file, or moved by the story.
    std::map<std::string, robotik::Pose, std::less<>> m_poses;
    /// What the story shows of each actor.
    std::map<std::string, Actor> m_actors;
    /// Metrics and query answers sent by the other program.
    std::map<std::string, double> m_values;
};

// ----------------------------------------------------------------------------
/// A string as a JSON string, quotes included.
/// @param p_text Any text.
/// @return The JSON string.
// ----------------------------------------------------------------------------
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

// ----------------------------------------------------------------------------
/// A number as JSON.
/// @param p_value Any finite number.
/// @return Its text, with ten significant digits.
// ----------------------------------------------------------------------------
static std::string number(double p_value)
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

    // ------------------------------------------------------------------------
    /// Keeps the scenario; the story is built at the first @c reset.
    /// @param p_scenario The scenario, loaded.
    // ------------------------------------------------------------------------
    explicit Player(robotik::Scenario p_scenario) : m_scenario(std::move(p_scenario)) {}

    // ------------------------------------------------------------------------
    /// Plays one message and answers it.
    /// @param p_line One JSON object.
    /// @param p_out Where the answer goes.
    /// @return False after a @c quit.
    // ------------------------------------------------------------------------
    bool handle(std::string const& p_line, std::ostream& p_out)
    {
        robotik::Result<bool> answered = false;
        // The story throws std::invalid_argument for a condition it cannot
        // compile or an entity the world does not have (Story.hpp): the
        // message is refused, the program goes on.
        try
        {
            answered = play(p_line);
        }
        catch (std::invalid_argument const& p_error)
        {
            answered = robotik::failure(p_error.what());
        }
        if (!answered)
        {
            p_out << "{\"error\": " << quoted(answered.error()) << "}\n";
            return true;
        }
        if (answered.value())
        {
            answer(p_out);
        }
        return m_running;
    }

private:

    // ------------------------------------------------------------------------
    /// Plays one message.
    /// @return True when the message gets an answer; a failure for a wrong
    ///   message.
    // ------------------------------------------------------------------------
    robotik::Result<bool> play(std::string const& p_line)
    {
        robotik::Result<robotik::ConfigNode> parsed = robotik::ConfigNode::parse(p_line);
        if (!parsed)
        {
            return robotik::failure("not a JSON object: " + parsed.error());
        }
        robotik::ConfigNode const& message = parsed.value();
        std::string const op = message.text("op");
        if (op == "reset")
        {
            ROBOTIK_TRY(reset(message));
            return true;
        }
        if (op == "step")
        {
            ROBOTIK_TRY(step(message));
            return true;
        }
        if (op == "conclude")
        {
            ROBOTIK_TRY(checkStory());
            finish("concluded");
            return true;
        }
        if (op == "quit")
        {
            m_running = false;
            return false;
        }
        return robotik::failure("unknown op '" + op + "' (known: reset, step, conclude, quit)");
    }

    // ------------------------------------------------------------------------
    /// Builds the story again: the values of the message name the metrics
    /// its conditions may read; a query no story nor mission word names is
    /// answered by the other program.
    // ------------------------------------------------------------------------
    robotik::Result<void> reset(robotik::ConfigNode const& p_message)
    {
        m_world.reset(m_scenario.cell);
        ROBOTIK_TRY(read(p_message, true));
        robotik::ConditionVocabulary vocabulary;
        vocabulary.metrics.push_back("time");
        for (auto const& [name, value] : m_world.getValues())
        {
            if (!RemoteWorld::isQueryTerm(name))
            {
                vocabulary.metrics.push_back(name);
            }
        }
        vocabulary.queries = robotik::storyQueries(
            m_scenario.mission.story,
            m_scenario.cell,
            [this]() noexcept { return static_cast<robotik::Story const*>(m_story.get()); },
            [this](std::string_view p_id) { return m_world.requirePose(p_id); });
        vocabulary.other_query =
            [this](std::string const& p_name, std::vector<std::string> const& p_args)
        { return std::optional<double>(m_world.getQueryAnswer(p_name, p_args)); };
        robotik::Result<std::uint32_t> const seed = p_message.count("seed", 1U);
        if (!seed)
        {
            return robotik::failure(seed.error());
        }
        m_story.reset();
        m_story = std::make_unique<robotik::Story>(
            m_scenario.mission.story,
            m_scenario.cell,
            [&vocabulary](std::string_view p_text)
            { return robotik::compileCondition(p_text, vocabulary); },
            m_no_actions);
        m_story->reset(m_world, robotik::Seed{ seed.value() });
        m_said = 0U;
        m_logged = 0U;
        compileAssertions(vocabulary);
        m_outcome.clear();
        return robotik::success();
    }

    // ------------------------------------------------------------------------
    /// Compiles the assertions and the end of the run with the words of the
    /// story. One that does not compile (a metric of a plugin) is skipped,
    /// and told in each answer.
    // ------------------------------------------------------------------------
    void compileAssertions(robotik::ConditionVocabulary const& p_vocabulary)
    {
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
                        robotik::compileCondition(text, p_vocabulary);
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
            m_conditions.push_back(robotik::compileCondition(text, p_vocabulary).take());
        }
        m_stop_when.reset();
        if (!m_scenario.stop_when.empty())
        {
            robotik::Result<robotik::Condition> stop =
                robotik::compileCondition(m_scenario.stop_when, p_vocabulary);
            if (stop)
            {
                m_stop_when = std::move(stop).value();
            }
            else
            {
                m_skipped.emplace_back("stop_when " + m_scenario.stop_when, stop.error());
            }
        }
    }

    // ------------------------------------------------------------------------
    /// @return A failure before the first @c reset.
    // ------------------------------------------------------------------------
    [[nodiscard]] robotik::Result<void> checkStory() const
    {
        if (!m_story)
        {
            return robotik::failure("send a reset first");
        }
        return robotik::success();
    }

    // ------------------------------------------------------------------------
    /// Judges the assertions due now; ends the run as a Simulation does: an
    /// assertion with @c stop: true failed, @c stop_when holds, or the
    /// timeout.
    // ------------------------------------------------------------------------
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

    // ------------------------------------------------------------------------
    /// Gives every pending assertion its final verdict.
    /// @param p_outcome Why the run ends.
    // ------------------------------------------------------------------------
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

    // ------------------------------------------------------------------------
    /// Moves the time, hears the robot, plays one step of the story.
    // ------------------------------------------------------------------------
    robotik::Result<void> step(robotik::ConfigNode const& p_message)
    {
        ROBOTIK_TRY(checkStory());
        robotik::Result<double> const time = p_message.number("time", m_world.getTime().value());
        if (!time)
        {
            return robotik::failure(time.error());
        }
        robotik::Seconds const dt = robotik::Seconds(time.value()) - m_world.getTime();
        if (dt.value() < 0.0)
        {
            return robotik::failure("the time went back");
        }
        ROBOTIK_TRY(read(p_message, false));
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
        return robotik::success();
    }

    // ------------------------------------------------------------------------
    /// Reads the time, the poses and the values of a message.
    /// @param p_start True for a @c reset: the poses of the actors are where
    ///   they start.
    /// @return A failure for a value of a wrong type, or the pose of an actor
    ///   after the reset.
    // ------------------------------------------------------------------------
    robotik::Result<void> read(robotik::ConfigNode const& p_message, bool p_start)
    {
        // Everything is checked before anything changes: a refused message
        // changes nothing.
        robotik::Result<double> const time = p_message.number("time", m_world.getTime().value());
        if (!time)
        {
            return robotik::failure(time.error());
        }
        std::vector<std::pair<std::string, robotik::Pose>> poses;
        for (auto const& [id, pose] : p_message.at("poses").entries())
        {
            robotik::Result<robotik::Pose> const read = pose.asPose();
            if (!read)
            {
                return robotik::failure("pose of '" + id + "': " + read.error());
            }
            if (!p_start && m_world.isActor(id))
            {
                return robotik::failure("'" + id + "' is an actor: the story moves it");
            }
            poses.emplace_back(id, read.value());
        }
        std::vector<std::pair<std::string, double>> values;
        for (auto const& [name, value] : p_message.at("values").entries())
        {
            std::optional<double> const read = value.asNumber();
            if (!read)
            {
                return robotik::failure("value '" + name + "' is no number");
            }
            values.emplace_back(name, *read);
        }
        m_world.setTime(robotik::Seconds(time.value()));
        for (auto const& [id, pose] : poses)
        {
            m_world.setPose(id, pose);
        }
        for (auto const& [name, value] : values)
        {
            m_world.setValue(name, value);
        }
        return robotik::success();
    }

    // ------------------------------------------------------------------------
    /// Writes the actors now, and the sentences and log lines since the last
    /// answer.
    /// @param p_out Where the answer goes.
    // ------------------------------------------------------------------------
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

    /// The scenario: world, story, assertions.
    robotik::Scenario m_scenario;
    /// The world of the other program.
    RemoteWorld m_world;
    /// The story has no action of a plugin: no plugin is loaded.
    std::vector<robotik::CustomStoryAction> const m_no_actions;
    /// The story, built at each reset; null before the first one.
    std::unique_ptr<robotik::Story> m_story;
    /// Sentences already sent.
    std::size_t m_said = 0U;
    /// Log lines already sent.
    std::size_t m_logged = 0U;
    /// The verdicts of the assertions.
    robotik::AssertionEngine m_assertions;
    /// The conditions of the assertions, aligned with
    /// AssertionEngine::conditions.
    std::vector<robotik::Condition> m_conditions;
    /// The end of the run of the scenario, when it compiles.
    std::optional<robotik::Condition> m_stop_when;
    /// The assertions (and stop_when) that read what this program does not
    /// measure, with the reason.
    std::vector<std::pair<std::string, std::string>> m_skipped;
    /// Why the run ended (timeout, stop_when, assertion_failed, concluded);
    /// empty while it runs.
    std::string m_outcome;
    /// False after a @c quit.
    bool m_running = true;
};

// ----------------------------------------------------------------------------
int main(int argc, char** argv)
{
    if (argc != 2)
    {
        std::cerr << "usage: robotik-story <x.scenario.yaml>\n"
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
        std::cerr << "robotik-story: " << package.error() << '\n';
        return 1;
    }
    robotik::PluginSession packages;
    packages.setHeadless(true);
    packages.scan(package.value());
    robotik::Result<robotik::Scenario> scenario = robotik::loadScenario(file, packages.assets());
    if (!scenario)
    {
        std::cerr << "robotik-story: " << scenario.error() << '\n';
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
