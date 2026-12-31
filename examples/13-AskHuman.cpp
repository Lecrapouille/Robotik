// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 13-AskHuman.cpp
//! Resolve an ambiguous request before handing it to a planner.
// ****************************************************************************

#include "RobotIK/Autonomy/Dialog/Conversation.hpp"
#include "RobotIK/Autonomy/Dialog/DomainTools.hpp"

#include <exception>
#include <iostream>
#include <string>
#include <variant>

// -----------------------------------------------------------------------------
int main(int p_argc, char* p_argv[])
{
    try
    {
        using robotik::Conversation;
        robotik::ObjectsByType const objects{
            { "graspable", { "red_cube", "blue_cube" } }, { "bin", { "box" } }
        };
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

        // Only the language model is scripted. Conversation decides when to ask.
        robotik::ScriptedLanguageModel model(
            { { .heard = "Pick a cube", .call = "put", .args = { { "object", "Unknown" } } },
              { .heard = "red_cube", .call = "put", .args = { { "object", "red_cube" } } },
              { .heard = "blue_cube", .call = "put", .args = { { "object", "blue_cube" } } } });
        Conversation talk(tools, model, {});
        auto say = [&](std::string const& p_text)
        {
            talk.hear("operator", p_text);
            return talk.update("I see red_cube and blue_cube.", objects);
        };

        auto const first = say("Pick a cube");
        auto const* ask = std::get_if<Conversation::Ask>(&first);
        if (!ask || ask->param != "object" || ask->choices.size() != 2)
        {
            std::cerr << "Expected a choice between two cubes\n";
            return 2;
        }
        std::cout << ask->question << ' ' << ask->choices[0] << " or " << ask->choices[1]
                  << '\n';

        // Automated runs answer immediately. A terminal user can try either cube.
        std::string reply = "red_cube";
        if (p_argc == 2 && std::string(p_argv[1]) == "--interactive")
        {
            if (!std::getline(std::cin, reply) ||
                (reply != ask->choices[0] && reply != ask->choices[1]))
            {
                std::cerr << "Enter one of the two names shown above\n";
                return 1;
            }
        }

        // Stop at the tool boundary. Nothing moves in this example.
        auto const second = say(reply);
        auto const* call = std::get_if<Conversation::Call>(&second);
        if (!call || call->tool != "put" || call->args.at("object") != reply)
        {
            return 2;
        }
        std::cout << "Ready to put " << reply << " into the box\n";
        return 0;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
