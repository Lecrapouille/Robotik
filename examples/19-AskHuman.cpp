// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 19-AskHuman.cpp
//! Resolve an ambiguous request before handing it to a planner.
//!
//! A person says "Pick a cube", but there are two cubes. The robot must ask
//! which one. A language model turns the sentence into a call of a tool, a
//! function with arguments. Conversation checks the arguments and asks for
//! those that are missing. A script replaces the model here.
// ****************************************************************************

#include "RobotIK/Autonomy/Dialog/Conversation.hpp"
#include "RobotIK/Autonomy/Dialog/DomainTools.hpp"

#include <cstdlib>
#include <exception>
#include <functional>
#include <iostream>
#include <string>
#include <variant>

// -----------------------------------------------------------------------------
int main(int p_argc, char* p_argv[])
{
    try
    {
        using robotik::Conversation;
        // Step 1: the objects that the robot knows, sorted by type.
        robotik::ObjectsByType const objects{
            { "graspable", { "red_cube", "blue_cube" } }, { "bin", { "box" } }
        };

        // Step 2: declare what a person can ask. The tool `put` has two
        // arguments. The types of the lambda say which objects are accepted.
        // `question` is said when the argument is missing. `fallback` is the
        // value used when the person does not give it.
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
                            .question = "Which cube?" },
            robotik::Param{ .name = "bin", .description = "Where", .fallback = "box" });

        // Step 3: the script of the model. For each sentence heard, the call that a
        // real model would make. "Unknown" says that the cube is not known.
        // Only the model is scripted: Conversation decides when to ask.
        robotik::ScriptedLanguageModel model(
            { { .heard = "Pick a cube", .call = "put", .args = { { "object", "Unknown" } } },
              { .heard = "red_cube", .call = "put", .args = { { "object", "red_cube" } } },
              { .heard = "blue_cube", .call = "put", .args = { { "object", "blue_cube" } } } });
        Conversation talk(tools, model, {});

        // One exchange: the person speaks, then the conversation answers. A Step
        // is a variant: it contains one answer among several types.
        std::function<Conversation::Step(std::string const&)> const say =
            [&](std::string const& p_text)
        {
            talk.hear("operator", p_text);
            return talk.update("I see red_cube and blue_cube.", objects);
        };

        // Step 4: the ambiguous request. The answer must be a question (Ask).
        // `get_if` gives a pointer, or null when the variant has another type.
        Conversation::Step const first = say("Pick a cube");
        Conversation::Ask const* ask = std::get_if<Conversation::Ask>(&first);
        if (!ask || ask->param != "object" || ask->choices.size() != 2)
        {
            std::cerr << "Expected a choice between two cubes\n";
            return EXIT_FAILURE;
        }
        std::cout << ask->question << ' ' << ask->choices[0] << " or " << ask->choices[1]
                  << '\n';

        // Step 5: the person answers. Automated runs answer immediately.
        // A terminal user can try either cube.
        std::string reply = "red_cube";
        if (p_argc == 2 && std::string(p_argv[1]) == "--interactive")
        {
            if (!std::getline(std::cin, reply) ||
                (reply != ask->choices[0] && reply != ask->choices[1]))
            {
                std::cerr << "Enter one of the two names shown above\n";
                return EXIT_FAILURE;
            }
        }

        // Step 6: the request is complete, so the answer is a call of the tool
        // (Call). The example stops here: nothing moves. In a mission, the
        // tool gives a goal to the planner (lesson 17).
        Conversation::Step const second = say(reply);
        Conversation::Call const* call = std::get_if<Conversation::Call>(&second);
        if (!call || call->tool != "put" || call->args.at("object") != reply)
        {
            return EXIT_FAILURE;
        }
        std::cout << "Ready to put " << reply << " into the box\n";
        return EXIT_SUCCESS;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
