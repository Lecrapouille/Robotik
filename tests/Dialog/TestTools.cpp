// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The tools a person may ask for (Autonomy/Dialog/Tools.hpp): the schema
// comes from the C++ signature, the values are checked before the call.

#include "main.hpp"

#include "RobotIK/Autonomy/Dialog/Tools.hpp"

using namespace robotik::literals;

namespace
{

//! A place a visitor may ask for.
enum class Place
{
    Toilets,
    MeetingRoom
};

} // namespace

//! The names of the places, for the model.
template <>
struct robotik::ToolChoices<Place>
{
    static constexpr std::array<std::pair<Place, std::string_view>, 2> values{
        { { Place::Toilets, "toilets" }, { Place::MeetingRoom, "meeting_room" } }
    };
};

// -----------------------------------------------------------------------------
//! The objects of the pick and place cell, by PDDL type (cube derives from
//! graspable, both from object).
static robotik::ObjectsByType pickObjects()
{
    return { { "cube", { "red_cube", "blue_cube" } },
             { "graspable", { "red_cube", "blue_cube" } },
             { "bin", { "box" } },
             { "object", { "red_cube", "blue_cube", "box" } } };
}

// -----------------------------------------------------------------------------
//! The tool "put" of the plan: an object into a bin, the box by default.
static void bindPut(robotik::DialogTools& p_tools)
{
    p_tools.bind(
        "put",
        "Put an object into a bin.",
        [](robotik::Entity<"graspable"> p_object, robotik::Entity<"bin"> p_bin)
        {
            return robotik::Launch::achieve(
                { robotik::Literal{ { "in", { p_object.id, p_bin.id } } } });
        },
        robotik::Param{ .name = "object",
                        .description = "The object to move",
                        .question = "Which object?" },
        robotik::Param{ .name = "bin",
                        .description = "Where to put it",
                        .fallback = "box" });
}

// -----------------------------------------------------------------------------
TEST(DialogTools, SchemaComesFromTheSignature)
{
    robotik::DialogTools tools;
    bindPut(tools);
    tools.bind(
        "check_in",
        "Register a visitor.",
        [](std::string, std::optional<robotik::TimeOfDay>, int, robotik::Length, Place, bool)
        { return robotik::Launch::skill("CheckIn"); },
        robotik::Param{ .name = "name" },
        robotik::Param{ .name = "time" },
        robotik::Param{ .name = "people" },
        robotik::Param{ .name = "distance" },
        robotik::Param{ .name = "place" },
        robotik::Param{ .name = "badge" });

    std::vector<robotik::ToolSpec> const specs = tools.getSpecs(pickObjects());
    ASSERT_EQ(specs.size(), 2U);

    robotik::ToolSpec const& put = specs[0];
    EXPECT_EQ(put.name, "put");
    ASSERT_EQ(put.params.size(), 2U);
    EXPECT_EQ(put.params[0].type, robotik::ParamType::Entity);
    EXPECT_EQ(put.params[0].kind, "graspable");
    EXPECT_THAT(put.params[0].choices, ElementsAre("red_cube", "blue_cube"));
    EXPECT_TRUE(put.params[0].required);
    EXPECT_EQ(put.params[0].question, "Which object?");
    EXPECT_EQ(put.params[1].fallback, std::optional<std::string>("box"));

    robotik::ToolSpec const& check_in = specs[1];
    EXPECT_EQ(check_in.params[0].type, robotik::ParamType::Text);
    EXPECT_EQ(check_in.params[1].type, robotik::ParamType::Time);
    EXPECT_FALSE(check_in.params[1].required);
    EXPECT_EQ(check_in.params[2].type, robotik::ParamType::Integer);
    EXPECT_EQ(check_in.params[3].type, robotik::ParamType::Number);
    EXPECT_EQ(check_in.params[3].unit, "m");
    EXPECT_EQ(check_in.params[4].type, robotik::ParamType::Choice);
    EXPECT_THAT(check_in.params[4].choices, ElementsAre("toilets", "meeting_room"));
    EXPECT_EQ(check_in.params[5].type, robotik::ParamType::Boolean);
}

// -----------------------------------------------------------------------------
TEST(DialogTools, CallsWithCheckedValuesAndFallback)
{
    robotik::DialogTools tools;
    bindPut(tools);

    robotik::Result<robotik::Launch> launch =
        tools.call("put", { { "object", " red_cube " } }, pickObjects());
    ASSERT_TRUE(launch) << launch.error();
    EXPECT_EQ(launch.value().kind, robotik::Launch::Kind::Achieve);
    ASSERT_EQ(launch.value().goal.literals.size(), 1U);
    EXPECT_EQ(robotik::toPddl(launch.value().goal.literals[0]),
              "(in red_cube box)");
}

// -----------------------------------------------------------------------------
TEST(DialogTools, AFallbackSetAfterTheBindIsUsed)
{
    // dialog.defaults: the scenario gives the value after the C++ bind.
    robotik::DialogTools tools;
    tools.bindGoal("achieve_in", "Make (in ...) true.", "in",
                   { robotik::ParamSpec{ .name = "graspable", .kind = "graspable" },
                     robotik::ParamSpec{ .name = "bin", .kind = "bin" } });
    ASSERT_TRUE(tools.setFallback("achieve_in", "bin", "box", pickObjects()));
    EXPECT_TRUE(tools.check("achieve_in", { { "graspable", "red_cube" } },
                            pickObjects())
                    .empty());
    robotik::Result<robotik::Launch> launch = tools.call(
        "achieve_in", { { "graspable", "red_cube" } }, pickObjects());
    ASSERT_TRUE(launch) << launch.error();
    ASSERT_EQ(launch.value().goal.literals.size(), 1U);
    EXPECT_EQ(robotik::toPddl(launch.value().goal.literals[0]),
              "(in red_cube box)");

    // A C++ tool reads the fallback set later too.
    bindPut(tools);
    ASSERT_TRUE(tools.setFallback("put", "object", "blue_cube", pickObjects()));
    launch = tools.call("put", {}, pickObjects());
    ASSERT_TRUE(launch) << launch.error();
    EXPECT_EQ(robotik::toPddl(launch.value().goal.literals[0]),
              "(in blue_cube box)");

    // Wrong names and values are errors for the scenario, never a throw.
    auto const error = [&tools](std::string_view p_tool,
                                std::string_view p_param,
                                std::string p_value)
    {
        robotik::Result<void> set =
            tools.setFallback(p_tool, p_param, std::move(p_value), pickObjects());
        return set ? std::string{} : set.error();
    };
    EXPECT_NE(error("fly", "bin", "box").find("fly"), std::string::npos);
    EXPECT_NE(error("put", "colour", "red").find("object, bin"),
              std::string::npos)
        << "lists the arguments of the tool";
    EXPECT_NE(error("put", "bin", "red_cube").find("red_cube"),
              std::string::npos)
        << "a cube is not a bin";
}

// -----------------------------------------------------------------------------
TEST(DialogTools, RefusesAnObjectOfAnotherType)
{
    robotik::DialogTools tools;
    bindPut(tools);

    robotik::Result<robotik::Launch> launch =
        tools.call("put", { { "object", "box" } }, pickObjects());
    ASSERT_FALSE(launch);
    EXPECT_THAT(launch.error(), HasSubstr("'box' is not a graspable"));
    EXPECT_THAT(launch.error(), HasSubstr("red_cube or blue_cube"));

    std::vector<robotik::ToolProblem> const problems =
        tools.check("put", { { "object", "green_cube" } }, pickObjects());
    ASSERT_EQ(problems.size(), 1U);
    EXPECT_EQ(problems[0].kind, robotik::ToolProblem::Kind::Invalid);
    EXPECT_EQ(problems[0].param, "object");
    EXPECT_THAT(problems[0].choices, ElementsAre("red_cube", "blue_cube"));
}

// -----------------------------------------------------------------------------
TEST(DialogTools, CheckListsWhatIsMissing)
{
    robotik::DialogTools tools;
    bindPut(tools);

    // The bin has a fallback: only the object is missing.
    std::vector<robotik::ToolProblem> problems =
        tools.check("put", {}, pickObjects());
    ASSERT_EQ(problems.size(), 1U);
    EXPECT_EQ(problems[0].kind, robotik::ToolProblem::Kind::Missing);
    EXPECT_EQ(problems[0].param, "object");

    // A waived argument is no longer missing; the call itself still fails.
    std::vector<std::string> const waived{ "object" };
    problems = tools.check("put", {}, pickObjects(), waived);
    EXPECT_TRUE(problems.empty());
    EXPECT_FALSE(tools.call("put", {}, pickObjects()));

    EXPECT_TRUE(tools.check("put", { { "object", "blue_cube" } }, pickObjects()).empty());
}

// -----------------------------------------------------------------------------
TEST(DialogTools, OptionalArgumentMayStayEmpty)
{
    robotik::DialogTools tools;
    std::optional<robotik::TimeOfDay> seen_time{ robotik::TimeOfDay{} };
    std::string seen_name;
    tools.bind(
        "check_in",
        "Register a visitor.",
        [&](std::string p_name, std::optional<robotik::TimeOfDay> p_time)
        {
            seen_name = p_name;
            seen_time = p_time;
            return robotik::Launch::skill("CheckIn");
        },
        robotik::Param{ .name = "name" },
        robotik::Param{ .name = "time" });

    EXPECT_TRUE(tools.check("check_in", { { "name", "Alice" } }, {}).empty());
    ASSERT_TRUE(tools.call("check_in", { { "name", "Alice" } }, {}));
    EXPECT_EQ(seen_name, "Alice");
    EXPECT_FALSE(seen_time.has_value());

    ASSERT_TRUE(tools.call("check_in", { { "name", "Alice" }, { "time", "10:30" } }, {}));
    ASSERT_TRUE(seen_time.has_value());
    EXPECT_DOUBLE_EQ(seen_time->since_midnight.value(), 10.5 * 3600.0);

    std::vector<robotik::ToolProblem> const problems =
        tools.check("check_in", { { "name", "Alice" }, { "time", "ten" } }, {});
    ASSERT_EQ(problems.size(), 1U);
    EXPECT_EQ(problems[0].param, "time");
    EXPECT_EQ(problems[0].kind, robotik::ToolProblem::Kind::Invalid);
}

// -----------------------------------------------------------------------------
TEST(DialogTools, ConvertsNumbersQuantitiesChoicesAndBooleans)
{
    robotik::DialogTools tools;
    int people = 0;
    double distance = 0.0;
    Place place = Place::Toilets;
    bool badge = false;
    tools.bind(
        "guide",
        "Guide visitors.",
        [&](int p_people, robotik::Length p_distance, Place p_place, bool p_badge)
        {
            people = p_people;
            distance = p_distance.value();
            place = p_place;
            badge = p_badge;
            return robotik::Launch::say("ok");
        },
        robotik::Param{ .name = "people" },
        robotik::Param{ .name = "distance" },
        robotik::Param{ .name = "place" },
        robotik::Param{ .name = "badge" });

    ASSERT_TRUE(tools.call("guide",
                           { { "people", "3" },
                             { "distance", "1.5" },
                             { "place", "Meeting_Room" },
                             { "badge", "oui" } },
                           {}));
    EXPECT_EQ(people, 3);
    EXPECT_DOUBLE_EQ(distance, 1.5);
    EXPECT_EQ(place, Place::MeetingRoom);
    EXPECT_TRUE(badge);

    std::vector<robotik::ToolProblem> const problems = tools.check(
        "guide",
        { { "people", "three" }, { "distance", "x" }, { "place", "kitchen" }, { "badge", "maybe" } },
        {});
    ASSERT_EQ(problems.size(), 4U);
    EXPECT_THAT(problems[2].why, HasSubstr("toilets or meeting_room"));
}

// -----------------------------------------------------------------------------
TEST(DialogTools, KeywordsCallWithoutTheModel)
{
    robotik::DialogTools tools;
    bindPut(tools);
    tools.bind("stop", "Stop at once.", [] { return robotik::Launch::skill("Stop"); });
    tools.keywords("stop", { "stop", "Arrête" });

    EXPECT_EQ(tools.matchKeyword("ARRÊTE tout !"), "");      // é vs Ê: no case folding beyond ASCII
    EXPECT_EQ(tools.matchKeyword("arrête tout !"), "stop");
    EXPECT_EQ(tools.matchKeyword("Stop!"), "stop");
    EXPECT_EQ(tools.matchKeyword("unstoppable"), "");
    EXPECT_EQ(tools.matchKeyword("prends le cube"), "");

    // A keyword cannot fill a required argument.
    EXPECT_THROW(tools.keywords("put", { "range" }), std::logic_error);
}

// -----------------------------------------------------------------------------
TEST(DialogTools, CodeMistakesThrow)
{
    robotik::DialogTools tools;
    bindPut(tools);
    EXPECT_THROW(bindPut(tools), std::logic_error); // duplicate
    EXPECT_THROW(
        tools.bind("twice", "",
                   [](std::string, std::string) { return robotik::Launch::say(""); },
                   robotik::Param{ .name = "a" },
                   robotik::Param{ .name = "a" }),
        std::logic_error);
    EXPECT_THROW((void)tools.check("unknown", {}, {}), std::logic_error);
    EXPECT_FALSE(tools.call("unknown", {}, {}));
}
