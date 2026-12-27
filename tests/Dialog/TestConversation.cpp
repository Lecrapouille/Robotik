// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The conversation that fills the arguments of a tool
// (Autonomy/Dialog/Conversation.hpp), driven by a scripted model.

#include "main.hpp"

#include "RobotIK/Autonomy/Dialog/Conversation.hpp"
#include "RobotIK/Autonomy/Dialog/DomainTools.hpp"

#include <fstream>
#include <sstream>

using robotik::Conversation;
using robotik::ScriptedLanguageModel;

// -----------------------------------------------------------------------------
//! The objects of the pick and place cell, by PDDL type.
static robotik::ObjectsByType objects()
{
    return { { "cube", { "red_cube", "blue_cube" } },
             { "graspable", { "red_cube", "blue_cube" } },
             { "bin", { "box" } },
             { "object", { "red_cube", "blue_cube", "box" } } };
}

// -----------------------------------------------------------------------------
//! The tools of the plan: put (object, bin with a fallback) and stop.
static robotik::DialogTools tools()
{
    robotik::DialogTools tools;
    tools.bind(
        "put",
        "Put an object into a bin.",
        [](robotik::Entity<"graspable"> p_object, robotik::Entity<"bin"> p_bin)
        {
            return robotik::Launch::achieve(
                robotik::Literal{ { "in", { p_object.id, p_bin.id } } });
        },
        robotik::Param{ .name = "object",
                        .description = "The object to move",
                        .question = "Quel objet ?" },
        robotik::Param{
            .name = "bin", .description = "Where", .fallback = "box" });
    tools.bind("stop", "Stop at once.", [] { return robotik::Launch::skill("Stop"); });
    tools.keywords("stop", { "stop", "arrête" });
    return tools;
}

// -----------------------------------------------------------------------------
//! Hears one sentence and gives the step that follows.
static Conversation::Step say(Conversation& p_talk,
                              std::string_view p_text,
                              std::string_view p_speaker = "operator")
{
    p_talk.hear(p_speaker, p_text);
    return p_talk.update("I see red_cube and blue_cube.", objects());
}

// -----------------------------------------------------------------------------
TEST(Conversation, EverythingSaidAtOnceCallsWithoutQuestion)
{
    robotik::DialogTools const all = tools();
    ScriptedLanguageModel model(
        { { .heard = "Prends le cube rouge et mets-le dans le bac.",
            .call = "put",
            .args = { { "object", "red_cube" }, { "bin", "box" } } } });
    Conversation talk(all, model, {});

    Conversation::Step const step = say(talk, "Prends le cube rouge et mets-le dans le bac.");
    auto const* call = std::get_if<Conversation::Call>(&step);
    ASSERT_NE(call, nullptr);
    EXPECT_EQ(call->tool, "put");
    EXPECT_EQ(call->args.at("object"), "red_cube");
    EXPECT_EQ(call->speaker, "operator");
    EXPECT_TRUE(call->waived.empty());

    // The model got the tools, every argument optional, and the context.
    ASSERT_EQ(model.getRequests().size(), 1U);
    robotik::LanguageModel::Request const& request = model.getRequests()[0];
    ASSERT_EQ(request.tools.size(), 2U);
    EXPECT_FALSE(request.tools[0].params[0].required);
    // "unknown": a small model that fills every argument can still call.
    EXPECT_THAT(request.tools[0].params[0].choices,
                ElementsAre("red_cube", "blue_cube", "unknown"));
    EXPECT_THAT(request.messages[1].text, HasSubstr("I see red_cube"));
    EXPECT_TRUE(std::holds_alternative<Conversation::Idle>(talk.update("", objects())));
}

// -----------------------------------------------------------------------------
TEST(Conversation, AsksForTheMissingArgumentThenCalls)
{
    robotik::DialogTools const all = tools();
    ScriptedLanguageModel model(
        { { .heard = "Prends un cube", .call = "put", .args = { { "object", "Unknown" } } },
          { .heard = "Le rouge.", .call = "put", .args = { { "object", "red_cube" } } } });
    Conversation talk(all, model, {});

    Conversation::Step step = say(talk, "Prends un cube");
    auto const* ask = std::get_if<Conversation::Ask>(&step);
    ASSERT_NE(ask, nullptr);
    EXPECT_EQ(ask->param, "object");
    EXPECT_EQ(ask->question, "Quel objet ?");
    EXPECT_THAT(ask->choices, ElementsAre("red_cube", "blue_cube"));
    EXPECT_EQ(talk.getTool(), "put");

    step = say(talk, "Le rouge.");
    auto const* call = std::get_if<Conversation::Call>(&step);
    ASSERT_NE(call, nullptr) << step.index();
    EXPECT_EQ(call->args.at("object"), "red_cube");

    // The reply was classified first, then read again with the question.
    std::vector<robotik::LanguageModel::Request> const& requests = model.getRequests();
    ASSERT_EQ(requests.size(), 3U);
    ASSERT_TRUE(requests[1].answer_shape.has_value());
    EXPECT_EQ(requests[1].answer_shape->name, robotik::CLASSIFY_REPLY_TOOL);
    EXPECT_THAT(requests[2].messages[1].text, HasSubstr("Quel objet ?"));
}

// -----------------------------------------------------------------------------
TEST(Conversation, DoesNotAskAgainWhatThePersonDoesNotKnow)
{
    robotik::DialogTools const all = tools();
    ScriptedLanguageModel model({ { .heard = "Prends un cube", .call = "put" },
                                  { .heard = "Je ne sais pas.", .does_not_know = true } });
    Conversation talk(all, model, {});

    ASSERT_TRUE(std::holds_alternative<Conversation::Ask>(say(talk, "Prends un cube")));
    // A C++ tool needs its required arguments: the robot says it cannot.
    Conversation::Step const step = say(talk, "Je ne sais pas.");
    auto const* give_up = std::get_if<Conversation::GiveUp>(&step);
    ASSERT_NE(give_up, nullptr);
    EXPECT_EQ(give_up->code, "cannot_fill");
    EXPECT_THAT(give_up->why, HasSubstr("object"));
}

// -----------------------------------------------------------------------------
TEST(Conversation, WaivedObjectOfAGoalStaysOpen)
{
    robotik::DialogTools all;
    all.bindGoal("achieve_holding",
                 "Make (holding ...) true.",
                 "holding",
                 { robotik::ParamSpec{ .name = "graspable", .kind = "graspable" } });
    ScriptedLanguageModel model({ { .heard = "Prends un cube", .call = "achieve_holding" },
                                  { .heard = "Je ne sais pas.", .does_not_know = true } });
    Conversation talk(all, model, {});

    ASSERT_TRUE(std::holds_alternative<Conversation::Ask>(say(talk, "Prends un cube")));
    Conversation::Step const step = say(talk, "Je ne sais pas.");
    auto const* call = std::get_if<Conversation::Call>(&step);
    ASSERT_NE(call, nullptr);
    EXPECT_THAT(call->waived, ElementsAre("graspable"));

    robotik::Result<robotik::Launch> const launch =
        all.call(call->tool, call->args, objects(), call->waived);
    ASSERT_TRUE(launch) << launch.error();
    EXPECT_EQ(robotik::toPddl(launch.value().goal),
              "(exists (?graspable - graspable) (holding ?graspable))");
}

// -----------------------------------------------------------------------------
TEST(Conversation, WrongValueIsAskedAgainWithTheChoices)
{
    robotik::DialogTools const all = tools();
    ScriptedLanguageModel model(
        { { .heard = "Prends le cube vert", .call = "put", .args = { { "object", "green_cube" } } } });
    Conversation talk(all, model, {});

    Conversation::Step const step = say(talk, "Prends le cube vert");
    auto const* ask = std::get_if<Conversation::Ask>(&step);
    ASSERT_NE(ask, nullptr);
    EXPECT_EQ(ask->param, "object");
    EXPECT_THAT(ask->question, HasSubstr("'green_cube' is not a graspable"));
    EXPECT_THAT(ask->question, HasSubstr("Quel objet ?"));
}

// -----------------------------------------------------------------------------
TEST(Conversation, KeywordCallsWithoutTheModel)
{
    robotik::DialogTools const all = tools();
    ScriptedLanguageModel model({ { .heard = "Prends un cube", .call = "put" } });
    Conversation talk(all, model, {});

    ASSERT_TRUE(std::holds_alternative<Conversation::Ask>(say(talk, "Prends un cube")));
    Conversation::Step const step = say(talk, "Non, arrête !");
    auto const* call = std::get_if<Conversation::Call>(&step);
    ASSERT_NE(call, nullptr);
    EXPECT_EQ(call->tool, "stop");
    EXPECT_EQ(model.getRequests().size(), 1U);
    EXPECT_TRUE(talk.getTool().empty());
}

// -----------------------------------------------------------------------------
TEST(Conversation, AnswersInWordsOrSaysItDidNotUnderstand)
{
    robotik::DialogTools const all = tools();
    ScriptedLanguageModel model({ { .heard = "Que vois-tu ?", .say = "Je vois deux cubes." } });
    Conversation talk(all, model, {});

    Conversation::Step step = say(talk, "Que vois-tu ?");
    auto const* answer = std::get_if<Conversation::Say>(&step);
    ASSERT_NE(answer, nullptr);
    EXPECT_EQ(answer->text, "Je vois deux cubes.");

    step = say(talk, "Blablabla");
    auto const* give_up = std::get_if<Conversation::GiveUp>(&step);
    ASSERT_NE(give_up, nullptr);
    EXPECT_EQ(give_up->code, "not_understood");

    // The exchange keeps what both said.
    ASSERT_EQ(talk.getMessages().size(), 4U);
    EXPECT_EQ(talk.getMessages()[1].role, robotik::LanguageModel::Message::Role::Assistant);
}

// -----------------------------------------------------------------------------
TEST(Conversation, GivesUpAfterTooManyQuestions)
{
    robotik::DialogTools const all = tools();
    ScriptedLanguageModel model({ { .heard = "Prends un cube", .call = "put" } });
    Conversation talk(all, model, { .max_questions = 1U });

    ASSERT_TRUE(std::holds_alternative<Conversation::Ask>(say(talk, "Prends un cube")));
    Conversation::Step const step = say(talk, "Bof");
    auto const* give_up = std::get_if<Conversation::GiveUp>(&step);
    ASSERT_NE(give_up, nullptr);
    EXPECT_EQ(give_up->code, "too_many_questions");
}

namespace
{
// ****************************************************************************
//! A model that thinks for two polls, then fails or answers.
class SlowModel final: public robotik::LanguageModel
{
public:
    // -----------------------------------------------------------------------------
    explicit SlowModel(bool p_fail) : m_fail(p_fail) {}
    // -----------------------------------------------------------------------------
    Ticket submit(Request) override
    {
        m_polls = 0;
        return 7U;
    }
    // -----------------------------------------------------------------------------
    std::optional<robotik::Result<Reply>> poll(Ticket) override
    {
        if (++m_polls < 3)
            return std::nullopt;
        if (m_fail)
            return robotik::Result<Reply>(robotik::failure("connection refused"));
        return robotik::Result<Reply>(Reply{ "Bonjour !", {} });
    }
    // -----------------------------------------------------------------------------
    void cancel(Ticket p_ticket) override { cancelled.push_back(p_ticket); }
    // -----------------------------------------------------------------------------
    std::string getName() const override { return "slow"; }

    std::vector<Ticket> cancelled; //!< Tickets the conversation forgot.

private:
    bool m_fail;
    int m_polls = 0;
};
} // namespace

// -----------------------------------------------------------------------------
TEST(Conversation, WaitsForTheModelAndReportsItsErrors)
{
    robotik::DialogTools const all = tools();
    SlowModel slow(false);
    Conversation talk(all, slow, {});
    EXPECT_TRUE(std::holds_alternative<Conversation::Thinking>(say(talk, "Bonjour")));
    EXPECT_TRUE(talk.isThinking());
    EXPECT_TRUE(std::holds_alternative<Conversation::Thinking>(talk.update("", objects())));
    EXPECT_TRUE(std::holds_alternative<Conversation::Say>(talk.update("", objects())));

    SlowModel broken(true);
    Conversation failing(all, broken, {});
    (void)say(failing, "Bonjour");
    (void)failing.update("", objects());
    Conversation::Step const step = failing.update("", objects());
    auto const* give_up = std::get_if<Conversation::GiveUp>(&step);
    ASSERT_NE(give_up, nullptr);
    EXPECT_EQ(give_up->code, "model_error");
    EXPECT_THAT(give_up->why, HasSubstr("connection refused"));
}

// -----------------------------------------------------------------------------
TEST(Conversation, AResetCancelsTheRequestInProgress)
{
    robotik::DialogTools const all = tools();
    SlowModel slow(false);
    Conversation talk(all, slow, {});
    EXPECT_TRUE(std::holds_alternative<Conversation::Thinking>(say(talk, "Bonjour")));
    talk.reset();
    EXPECT_FALSE(talk.isThinking());
    ASSERT_EQ(slow.cancelled.size(), 1U) << "its reply belongs to the run that ended";
    EXPECT_EQ(slow.cancelled.front(), 7U);
    talk.reset();
    EXPECT_EQ(slow.cancelled.size(), 1U) << "nothing more to cancel";
}

// -----------------------------------------------------------------------------
TEST(Conversation, TheScriptedModelForgetsACancelledTicket)
{
    ScriptedLanguageModel model({ { .heard = "Bonjour", .say = "Salut" } });
    robotik::LanguageModel::Request request;
    request.messages.push_back({ robotik::LanguageModel::Message::Role::User, "Bonjour" });
    robotik::LanguageModel::Ticket const ticket = model.submit(request);
    model.cancel(ticket);
    auto const reply = model.poll(ticket);
    ASSERT_TRUE(reply.has_value());
    EXPECT_FALSE(*reply) << "a cancelled ticket never gives its reply";
    model.cancel(12345U); // unknown: ignored
}

// -----------------------------------------------------------------------------
TEST(Conversation, UnknownToolInSettingsThrows)
{
    robotik::DialogTools const all = tools();
    ScriptedLanguageModel model({});
    EXPECT_THROW(Conversation(all, model, { .tools = { "fly" } }), std::logic_error);
}

// -----------------------------------------------------------------------------
//! The text of the pick and place domain.
static std::string pickDomain()
{
    std::ifstream file(repoFile("demos/PickAndPlace/scenarios/pick_and_place.domain.pddl"));
    std::ostringstream text;
    text << file.rdbuf();
    return text.str();
}

// -----------------------------------------------------------------------------
TEST(DomainTools, GoalsComeFromThePredicates)
{
    std::string const text = pickDomain();
    robotik::DomainSchema const domain = robotik::require(robotik::parseDomain(text));

    std::vector<robotik::PlanningEntity> const entities{ { "red_cube", "cube" },
                                                         { "blue_cube",
                                                           "cube" },
                                                         { "box", "bin" },
                                                         { "table", "" } };
    robotik::ObjectsByType const objects = robotik::objectsByType(domain, entities);
    EXPECT_THAT(objects.at("graspable"), ElementsAre("red_cube", "blue_cube"));
    EXPECT_THAT(objects.at("object"), ElementsAre("red_cube", "blue_cube", "box"));
    EXPECT_FALSE(objects.contains(""));

    // The PDDL reader keeps the comment of each predicate, even after the
    // parenthesis that closes :predicates.
    EXPECT_EQ(domain.predicates.at("in").comment, "resting inside the bin");
    EXPECT_EQ(domain.predicates.at("holding").comment, "held by the suction gripper");

    robotik::DialogTools tools;
    std::vector<std::string> const offered{ "in", "holding" };
    ASSERT_TRUE(robotik::bindGoals(tools, domain, offered));
    robotik::ToolSpec const* in = tools.findSpec("achieve_in");
    ASSERT_NE(in, nullptr);
    EXPECT_EQ(in->description, "Make (in ...) true: resting inside the bin.");
    ASSERT_EQ(in->params.size(), 2U);
    EXPECT_EQ(in->params[0].name, "graspable");
    EXPECT_EQ(in->params[1].name, "bin");
    EXPECT_TRUE(in->accepts_waived);

    robotik::Result<robotik::Launch> launch =
        tools.call("achieve_in", { { "graspable", "red_cube" }, { "bin", "box" } }, objects);
    ASSERT_TRUE(launch) << launch.error();
    ASSERT_EQ(launch.value().goal.literals.size(), 1U);
    EXPECT_EQ(robotik::toPddl(launch.value().goal.literals[0]),
              "(in red_cube box)");

    std::vector<std::string> const waived{ "bin" };
    launch = tools.call("achieve_in", { { "graspable", "red_cube" } }, objects, waived);
    ASSERT_TRUE(launch);
    EXPECT_EQ(robotik::toPddl(launch.value().goal),
              "(exists (?bin - bin) (in red_cube ?bin))");

    std::vector<std::string> const unknown{ "flying" };
    robotik::Result<void> const refused =
        robotik::bindGoals(tools, domain, unknown);
    ASSERT_FALSE(refused);
    EXPECT_THAT(refused.error(), HasSubstr("no predicate 'flying'"));
}

// -----------------------------------------------------------------------------
TEST(Conversation, TheRobotOpensAFormByItself)
{
    robotik::DialogTools const all = tools();
    ScriptedLanguageModel model(
        { { .heard = "The red one", .call = "put", .args = { { "object", "red_cube" } } },
          { .heard = "I don't know", .does_not_know = true } });
    Conversation talk(all, model, {});
    talk.tell("done", "It is done.");
    talk.ask("put", { { "bin", "box" } }, "object", "Which cube is broken?", "bob");
    EXPECT_TRUE(talk.hasToSpeak());

    Conversation::Step step = talk.update("", objects());
    auto const* words = std::get_if<Conversation::Say>(&step);
    ASSERT_NE(words, nullptr);
    EXPECT_EQ(words->code, "done");
    EXPECT_EQ(words->text, "It is done.") << "a script keeps the plain words";

    step = talk.update("", objects());
    auto const* ask = std::get_if<Conversation::Ask>(&step);
    ASSERT_NE(ask, nullptr);
    EXPECT_EQ(ask->question, "Which cube is broken?");
    EXPECT_THAT(ask->choices, ElementsAre("red_cube", "blue_cube"));
    EXPECT_TRUE(talk.isWaitingForAnswer());
    step = say(talk, "The red one", "bob");
    auto const* call = std::get_if<Conversation::Call>(&step);
    ASSERT_NE(call, nullptr);
    EXPECT_EQ(call->args.at("object"), "red_cube");
    EXPECT_EQ(call->args.at("bin"), "box") << "what the robot knew";

    // Nobody answers: the form is dropped, the next sentence starts afresh.
    talk.ask("put", {}, "object", "Which cube?", "bob");
    (void)talk.update("", objects());
    talk.drop();
    EXPECT_FALSE(talk.isWaitingForAnswer());
    EXPECT_TRUE(std::holds_alternative<Conversation::Idle>(talk.update("", objects())));
}

namespace
{
// ****************************************************************************
//! A model with a voice of its own: it takes a step to answer, and
//! translates what the robot has to say. It may be down.
// ****************************************************************************
class Translator final: public robotik::LanguageModel
{
public:

    // -----------------------------------------------------------------------------
    Ticket submit(Request p_request) override
    {
        last = std::move(p_request);
        m_polls = 0;
        return 1U;
    }

    // -----------------------------------------------------------------------------
    std::optional<robotik::Result<Reply>> poll(Ticket) override
    {
        if (m_polls++ == 0)
        {
            return std::nullopt;
        }
        if (down)
        {
            return robotik::Result<Reply>(robotik::failure("no server"));
        }
        return robotik::Result<Reply>(Reply{ "  C'est fait.\n", {} });
    }

    // -----------------------------------------------------------------------------
    void cancel(Ticket) override
    {
        ++cancelled;
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] std::string getName() const override
    {
        return "translator";
    }

    Request last;      //!< Last request.
    bool down = false; //!< The server does not answer.
    int cancelled = 0; //!< Requests nobody waits for any more.

private:

    int m_polls = 0;
};
} // namespace

// -----------------------------------------------------------------------------
TEST(Conversation, ARealModelChoosesTheWords)
{
    robotik::DialogTools const all = tools();
    Translator model;
    Conversation talk(all, model, { .system = "You are a waiter. Speak French." });
    for (bool const down : { false, true })
    {
        model.down = down;
        talk.tell("done", "It is done.");
        EXPECT_TRUE(std::holds_alternative<Conversation::Thinking>(talk.update("", objects())));
        EXPECT_THAT(model.last.messages[0].text, HasSubstr("You are a waiter"));
        EXPECT_EQ(model.last.messages[1].text, "It is done.");
        EXPECT_TRUE(model.last.tools.empty()) << "words only";
        (void)talk.update("", objects());
        Conversation::Step const step = talk.update("", objects());
        auto const* words = std::get_if<Conversation::Say>(&step);
        ASSERT_NE(words, nullptr);
        EXPECT_EQ(words->code, "done");
        EXPECT_EQ(words->text, down ? "It is done." : "C'est fait.")
            << "a robot whose server is down still speaks";
    }
}

// -----------------------------------------------------------------------------
TEST(Conversation, StopDoesNotWaitForTheModel)
{
    // The model thinks for a long time about the first sentence.
    robotik::DialogTools const all = tools();
    Translator model;
    Conversation talk(all, model, {});
    Conversation::Step step = say(talk, "Prends un cube");
    ASSERT_TRUE(std::holds_alternative<Conversation::Thinking>(step));
    talk.hear("operator", "Le rouge");
    step = say(talk, "Stop !");
    auto const* call = std::get_if<Conversation::Call>(&step);
    ASSERT_NE(call, nullptr) << "in the step that hears it";
    EXPECT_EQ(call->tool, "stop");
    EXPECT_EQ(model.cancelled, 1) << "nobody reads that answer";
    // What was said before it is no longer wanted.
    EXPECT_FALSE(talk.isThinking());
    EXPECT_FALSE(talk.hasUnread());
}

// -----------------------------------------------------------------------------
TEST(Tools, AConstantIsNotADefault)
{
    robotik::DialogTools all = tools();
    robotik::ObjectsByType known = objects();
    known["bin"].push_back("shelf");
    ASSERT_TRUE(all.setConstant("put", "bin", "box", known));
    EXPECT_FALSE(all.setConstant("put", "bin", "moon", known));

    // Not said, or said right: the constant. The robot does not ask.
    EXPECT_TRUE(all.check("put", { { "object", "red_cube" } }, known).empty());
    for (robotik::ToolArgs const& args :
         { robotik::ToolArgs{ { "object", "red_cube" } },
           robotik::ToolArgs{ { "object", "red_cube" }, { "bin", " Box " } } })
    {
        auto const launch = all.call("put", args, known);
        ASSERT_TRUE(launch) << launch.error();
        EXPECT_EQ(launch.value().goal.literals.at(0).atom.args.at(1), "box");
    }
    // Another value, although it exists: refused, and the message tells why.
    auto const other = all.call(
        "put", { { "object", "red_cube" }, { "bin", "shelf" } }, known);
    ASSERT_FALSE(other);
    EXPECT_NE(other.error().find("always box"), std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Conversation, OneRequestIsOnePerson)
{
    robotik::DialogTools const all = tools();
    ScriptedLanguageModel model({ { .heard = "Take a cube", .call = "put" },
                                  { .heard = "The red one",
                                    .call = "put",
                                    .args = { { "object", "red_cube" } } },
                                  { .heard = "The blue one",
                                    .call = "put",
                                    .args = { { "object", "blue_cube" } } } });
    Conversation talk(all, model, {});
    talk.hear("alice", "Take a cube");
    Conversation::Step step = talk.update("", objects());
    ASSERT_TRUE(std::holds_alternative<Conversation::Ask>(step));

    // Bob speaks first: his words are not the answer of Alice.
    talk.hear("bob", "The blue one");
    talk.hear("alice", "The red one");
    step = talk.update("", objects());
    auto const* call = std::get_if<Conversation::Call>(&step);
    ASSERT_NE(call, nullptr);
    EXPECT_EQ(call->args.at("object"), "red_cube");
    EXPECT_EQ(call->speaker, "alice");
    step = talk.update("", objects());
    call = std::get_if<Conversation::Call>(&step);
    ASSERT_NE(call, nullptr) << "then it is his turn";
    EXPECT_EQ(call->args.at("object"), "blue_cube");
    EXPECT_EQ(call->speaker, "bob");
    // Anybody may stop the robot.
    talk.hear("alice", "Take a cube");
    (void)talk.update("", objects());
    talk.hear("bob", "Stop!");
    step = talk.update("", objects());
    call = std::get_if<Conversation::Call>(&step);
    ASSERT_NE(call, nullptr);
    EXPECT_EQ(call->tool, "stop");
    EXPECT_EQ(call->speaker, "bob");
}
