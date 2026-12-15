// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Common/Config.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Package/Scenario/DialogFile.hpp"
#include "RobotIK/Package/Scenario/Scenario.hpp"
#include "RobotIK/Package/Simulation.hpp"
#include "RobotIK/Package/StandaloneSimulation.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>

namespace
{

// -----------------------------------------------------------------------------
//! A package folder with these files, under the temporary folder of the test.
std::filesystem::path
package(std::string const& p_name,
        std::vector<std::pair<std::string, std::string>> const& p_files)
{
    std::filesystem::path const root =
        std::filesystem::path(testing::TempDir()) / p_name;
    std::filesystem::remove_all(root);
    for (auto const& [name, text] : p_files)
    {
        std::filesystem::create_directories((root / name).parent_path());
        std::ofstream(root / name) << text;
    }
    return root;
}

char const* const QWEN = R"(
llm:
  provider: openai
  url: http://localhost:11434/v1
  model: qwenlocal
  max_tokens: 512
  timeout: 20
)";

char const* const SCRIPT = R"(
exchanges:
  - heard: "Go home"
    call: home
  - heard: "Point at something"
    call: point
  - heard: "The desk"
    call: point
    args: { target: desk }
  - { heard: "I don't know", does_not_know: true }
)";

//! A world: a robot that hears and speaks, a desk, a visitor.
char const* const HALL = R"(
world:
  id: hall
  entities:
    - id: robot
      type: robot
      model: robotik.robots.generic.arm6.robot_6axis
      sensors: { ear: { type: microphone, range: 4.0 } }
      actuators: { arm: { type: joint_group }, voice: { type: speaker } }
    - { id: desk, type: prop, kind: furniture, words: [the desk, le bureau],
        shape: { type: box, size: [0.8, 0.4, 0.75] },
        pose: { position: [1.5, 0.0, 0.375] } }
    - id: visitor
      type: actor
      pose: { position: [2.0, 0.0, 0.0] }
      actor: { height: 1.8 }
)";

// -----------------------------------------------------------------------------
//! Binds two tools: @c home (a skill) and @c point (asks which object).
class ChatLogic final: public robotik::ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    void setup(robotik::Mission& p_mission, robotik::SceneView*) override
    {
        robotik::DialogTools& tools = p_mission.dialog().tools();
        tools.bind("home",
                   "Go back to the rest pose.",
                   [] { return robotik::Launch::skill("Home"); });
        tools.bind(
            "point",
            "Point at an object.",
            [this](robotik::Entity<"furniture"> p_target)
            {
                pointed = p_target.id;
                return robotik::Launch::say("I point at " + p_target.id + ".");
            },
            robotik::Param{ .name = "target",
                            .description = "The object",
                            .question = "Which one?" });
    }

    std::string pointed;
};

// -----------------------------------------------------------------------------
//! What the robot said, one id per line.
std::string saidBy(robotik::Simulation const& p_simulation)
{
    std::string text;
    for (std::string const& line : p_simulation.mission().story()->log())
    {
        text += line + '\n';
    }
    return text;
}

// ****************************************************************************
//! Points the models of this computer (~/.config/robotik/llms) at a folder
//! of the test, and puts the old value back.
// ****************************************************************************
class LlmFolder
{
public:

    // -----------------------------------------------------------------------------
    explicit LlmFolder(std::filesystem::path const& p_config)
    {
        if (char const* old = std::getenv("XDG_CONFIG_HOME"); old != nullptr)
        {
            m_old = old;
        }
        setenv("XDG_CONFIG_HOME", p_config.c_str(), 1);
    }

    // -----------------------------------------------------------------------------
    ~LlmFolder()
    {
        if (m_old)
        {
            setenv("XDG_CONFIG_HOME", m_old->c_str(), 1);
        }
        else
        {
            unsetenv("XDG_CONFIG_HOME");
        }
    }

private:

    std::optional<std::string> m_old;
};

// -----------------------------------------------------------------------------
//! Reads the scenario of the hall with this story, in a package that holds
//! the script; the model is the script unless the host chooses another.
robotik::Result<robotik::Scenario> chat(std::string const& p_body,
                                        std::string const& p_llm = {})
{
    std::filesystem::path const root = package(
        "robotik_dialog_chat", { { "scenarios/chat.dialog_script.yaml", SCRIPT } });
    robotik::ScenarioSource source;
    source.llm = p_llm;
    source.scenario = robotik::ConfigNode::parse(R"(
scenario:
  id: chat
  timeout: 10
  perception: { fidelity: truth }   # the voice is named after a belief
  dialog:
    script: scenarios/chat.dialog_script.yaml
)" + p_body)
                          .take();
    source.world = robotik::ConfigNode::parse(HALL).take();
    source.package = root;
    return robotik::readScenario(source, testAssets());
}

} // namespace

// -----------------------------------------------------------------------------
TEST(DialogFile, ReadsTheModelAndTheScript)
{
    std::filesystem::path const root = package(
        "robotik_dialog_files",
        { { "config/robotik/llms/qwen.llm.yaml", QWEN },
          { "config/robotik/llms/claude.llm.yaml",
            "llm: { provider: anthropic, model: claude-opus-5-5,"
            " api_key_env: ANTHROPIC_API_KEY, warm_up: false }\n" },
          { "scenarios/chat.dialog_script.yaml", SCRIPT } });
    LlmFolder const folder(root / "config");
    robotik::ConfigNode const node = robotik::ConfigNode::parse(R"(
model: qwen
script: scenarios/chat.dialog_script.yaml
tools: [home, point]
goals: [in]
narrate: true
on_busy: replace
)")
                                         .take();
    auto read = robotik::readDialog(root, node);
    ASSERT_TRUE(read) << read.error();
    robotik::DialogSpec const& spec = read.value();
    EXPECT_EQ(spec.llm.provider, "openai");
    EXPECT_EQ(spec.llm.model, "qwenlocal");
    EXPECT_EQ(spec.llm.max_tokens, 512U);
    EXPECT_DOUBLE_EQ(spec.llm.timeout.value(), 20.0);
    EXPECT_TRUE(spec.llm.api_key_env.empty());
    EXPECT_TRUE(spec.llm.warm_up) << "a local model loads before the run";
    ASSERT_EQ(spec.script.size(), 4U);
    EXPECT_EQ(spec.script[2].args.at("target"), "desk");
    EXPECT_TRUE(spec.script[3].does_not_know);
    EXPECT_EQ(spec.tools, (std::vector<std::string>{ "home", "point" }));
    EXPECT_EQ(spec.on_busy, robotik::DialogSpec::OnBusy::Replace);
    EXPECT_TRUE(spec.narrate);

    // The models of this computer, by name; the folder of the user first.
    auto const files = robotik::findLlmFiles();
    ASSERT_TRUE(files.contains("claude"));
    EXPECT_EQ(files.at("qwen"),
              root / "config" / "robotik" / "llms" / "qwen.llm.yaml");
    auto const claude = robotik::findLlm("claude");
    ASSERT_TRUE(claude) << claude.error();
    EXPECT_EQ(claude.value().api_key_env, "ANTHROPIC_API_KEY");
    EXPECT_FALSE(claude.value().warm_up);

    // Without model: the script, no network.
    read = robotik::readDialog(root, robotik::ConfigNode::parse("tools: [home]").take());
    ASSERT_TRUE(read) << read.error();
    EXPECT_EQ(read.value().llm.provider, "scripted");
}

// -----------------------------------------------------------------------------
TEST(DialogFile, RefusesWrongFiles)
{
    std::filesystem::path const root = package(
        "robotik_dialog_wrong",
        { { "config/robotik/llms/bad.llm.yaml", "llm: { provider: \"\" }\n" },
          { "config/robotik/llms/key.llm.yaml",
            "llm: { provider: openai, api_key: x }\n" },
          { "config/robotik/llms/warm.llm.yaml",
            "llm: { provider: openai, warm_up: maybe }\n" },
          { "scenarios/bad.dialog_script.yaml",
            "exchanges: [ { call: home } ]\n" } });
    LlmFolder const folder(root / "config");
    auto error = [&root](std::string const& p_text)
    {
        auto read = robotik::readDialog(
            root, robotik::ConfigNode::parse(p_text).take());
        return read ? std::string{} : read.error();
    };
    EXPECT_NE(error("model: bad").find("provider"), std::string::npos);
    EXPECT_NE(error("model: key").find("api_key"), std::string::npos)
        << "a key is never in a file";
    EXPECT_NE(error("model: nothere").find("known: scripted"),
              std::string::npos)
        << "an unknown name lists the models found";
    EXPECT_NE(error("script: scenarios/bad.dialog_script.yaml").find("heard"),
              std::string::npos);
    EXPECT_NE(error("model: warm").find("warm_up"), std::string::npos);
    EXPECT_NE(error("on_busy: queue").find("on_busy"), std::string::npos);
    EXPECT_NE(error("tool: [home]").find("tool"), std::string::npos);
    EXPECT_NE(error("model: llms/qwen.llm.yaml"), "") << "a name, not a path";
}

// -----------------------------------------------------------------------------
TEST(DialogFile, TheHostChoosesTheModel)
{
    std::filesystem::path const config =
        package("robotik_dialog_host",
                { { "robotik/llms/local.llm.yaml",
                    "llm: { provider: openai, url: http://localhost:1/v1,"
                    " model: tiny }\n" } });
    LlmFolder const folder(config);
    // robotik-run --llm local, the Model list of the Conversation panel: replaces dialog.model.
    auto read = chat("    tools: [home]\n", "local");
    ASSERT_TRUE(read) << read.error();
    ASSERT_TRUE(read.value().mission.dialog);
    EXPECT_EQ(read.value().mission.dialog->llm.model, "tiny");
    // A name that no folder has is a load error.
    read = chat("    tools: [home]\n", "nothere");
    ASSERT_FALSE(read);
    EXPECT_NE(read.error().find("nothere"), std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(MissionDialog, APlannerWithoutGoalNeedsADialog)
{
    robotik::ScenarioSource source;
    source.scenario = robotik::ConfigNode::parse(R"(
scenario:
  id: chat
  controller:
    planner: { domain: scenarios/pick.domain.pddl }
)")
                          .take();
    source.world = robotik::ConfigNode::parse(HALL).take();
    source.package = package("robotik_dialog_planner",
                             { { "scenarios/pick.domain.pddl", "" } });
    auto read = robotik::readScenario(source, testAssets());
    ASSERT_FALSE(read);
    EXPECT_NE(read.error().find("dialog"), std::string::npos) << read.error();
}

// -----------------------------------------------------------------------------
TEST(MissionDialog, ARequestStartsASkill)
{
    auto read = chat(R"(
  stop_when: (said robot acknowledge)
  story:
    events:
      - id: ask
        actor: visitor
        actions: [ { say: { id: home, text: "Go home", to: robot } } ]
  assertions:
    - { condition: (said robot acknowledge), eventually: true }
)");
    ASSERT_TRUE(read) << read.error();
    ChatLogic logic;
    auto opened = robotik::require(
        robotik::StandaloneSimulation::open(read.value(), &logic));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    while (!simulation.finished() && simulation.time() < robotik::Seconds(10.0))
    {
        simulation.step(robotik::Seconds(0.01));
    }
    simulation.conclude();
    EXPECT_TRUE(simulation.passed()) << saidBy(simulation);
    robotik::SkillScheduler const& skills = simulation.mission().skills();
    robotik::SkillId const home = skills.find("Home");
    ASSERT_NE(home, robotik::NO_SKILL);
    EXPECT_NE(skills.state(home), robotik::SkillState::Idle);
    // The time of the model is a skill: it never fails with the script.
    robotik::SkillId const think = skills.find(robotik::THINK_SKILL);
    ASSERT_NE(think, robotik::NO_SKILL);
    EXPECT_NE(skills.state(think), robotik::SkillState::Failed);
    robotik::MissionDialog const* const dialog = simulation.mission().findDialog();
    ASSERT_NE(dialog, nullptr);
    EXPECT_FALSE(dialog->isThinkingInWallTime());
}

// -----------------------------------------------------------------------------
TEST(MissionDialog, TheRobotAsksForAMissingArgument)
{
    auto read = chat(R"(
  stop_when: (said robot say)
  story:
    events:
      - id: ask
        actor: visitor
        actions: [ { say: { id: point, text: "Point at something", to: robot } } ]
      - id: answer
        actor: visitor
        start: (said robot ask_target)
        actions: [ { say: { id: desk, text: "The desk", to: robot } } ]
  assertions:
    - { condition: (said robot ask_target), eventually: true }
    - { condition: (said robot say), eventually: true }
)");
    ASSERT_TRUE(read) << read.error();
    ChatLogic logic;
    auto opened = robotik::require(
        robotik::StandaloneSimulation::open(read.value(), &logic));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    while (!simulation.finished() && simulation.time() < robotik::Seconds(10.0))
    {
        simulation.step(robotik::Seconds(0.01));
    }
    simulation.conclude();
    EXPECT_TRUE(simulation.passed()) << saidBy(simulation);
    EXPECT_EQ(logic.pointed, "desk");

    // The model read the beliefs and the words of the world.
    robotik::MissionDialog const* dialog = simulation.mission().findDialog();
    ASSERT_NE(dialog, nullptr);
    std::string const context = dialog->describe(simulation.mission());
    EXPECT_NE(context.find("the desk"), std::string::npos) << context;
}

// -----------------------------------------------------------------------------
TEST(MissionDialog, AnUnknownToolIsALoadError)
{
    auto read = chat("    tools: [home, dance]\n");
    ASSERT_TRUE(read) << read.error();
    ChatLogic logic;
    auto opened = robotik::StandaloneSimulation::open(read.value(), &logic);
    ASSERT_FALSE(opened);
    EXPECT_NE(opened.error().find("dance"), std::string::npos)
        << opened.error();
}

// -----------------------------------------------------------------------------
TEST(MissionDialog, AProviderTheProgramDoesNotOfferIsALoadError)
{
    // The file names any provider; the program says at the start whether it
    // offers it (the tests do not link robotik-llm-http).
    std::filesystem::path const config =
        package("robotik_dialog_gemini",
                { { "robotik/llms/gemini.llm.yaml",
                    "llm: { provider: gemini, url: http://localhost:1/v1,"
                    " model: tiny }\n" } });
    LlmFolder const folder(config);
    auto read = chat("    tools: [home]\n", "gemini");
    ASSERT_TRUE(read) << read.error();
    ChatLogic logic;
    auto opened = robotik::StandaloneSimulation::open(read.value(), &logic);
    ASSERT_FALSE(opened);
    EXPECT_NE(opened.error().find("gemini"), std::string::npos) << opened.error();
    EXPECT_NE(opened.error().find("robotik-llm-http"), std::string::npos)
        << opened.error();
}

// -----------------------------------------------------------------------------
TEST(MissionDialog, TheProgramGivesTheModelNotThePlugin)
{
    // A provider of the program: the logic of the plugin gives no model.
    static constexpr char const* PROVIDER = "test-echo";
    if (!robotik::hasLanguageModelProvider(PROVIDER))
    {
        robotik::addLanguageModelProvider(
            PROVIDER,
            [](robotik::LlmSpec const& p_spec)
                -> robotik::Result<std::unique_ptr<robotik::LanguageModel>>
            {
                EXPECT_EQ(p_spec.model, "tiny");
                return std::unique_ptr<robotik::LanguageModel>(
                    std::make_unique<robotik::ScriptedLanguageModel>(
                        std::vector<robotik::ScriptedLanguageModel::Exchange>{}));
            });
    }
    EXPECT_THROW(robotik::addLanguageModelProvider(
                     PROVIDER, [](robotik::LlmSpec const&) { return robotik::Result<std::unique_ptr<robotik::LanguageModel>>(robotik::failure("no")); }),
                 std::logic_error)
        << "a provider is added once";
    EXPECT_THROW(robotik::addLanguageModelProvider(
                     "scripted", [](robotik::LlmSpec const&) { return robotik::Result<std::unique_ptr<robotik::LanguageModel>>(robotik::failure("no")); }),
                 std::logic_error)
        << "the dialog makes the scripted model";
    std::filesystem::path const config =
        package("robotik_dialog_echo",
                { { "robotik/llms/echo.llm.yaml",
                    "llm: { provider: test-echo, model: tiny }\n" } });
    LlmFolder const folder(config);
    auto read = chat("    tools: [home]\n", "echo");
    ASSERT_TRUE(read) << read.error();
    ChatLogic logic;
    auto opened = robotik::require(
        robotik::StandaloneSimulation::open(read.value(), &logic));
    robotik::MissionDialog const* const dialog =
        opened.simulation().mission().findDialog();
    ASSERT_NE(dialog, nullptr);
    ASSERT_NE(dialog->getModel(), nullptr);
    EXPECT_EQ(dialog->getModel()->getName(), "scripted")
        << "the model of the provider, made from the x.llm.yaml";
}

