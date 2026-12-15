// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Mission/ScenarioLogic.hpp"
#include "RobotIK/Package/Plugin/PluginAPI.hpp"

#include <string>

// ****************************************************************************
//! The scenario logic of the chatbot: it gives the language model its tools.
//!
//! A tool is a C++ function. Its parameters are the arguments the model
//! fills from what the person says; a missing one makes the robot ask the
//! question of its @c Param. The function returns what to do: words to say
//! (@c Launch::say) or a skill to run (@c Launch::skill).
// ****************************************************************************
class ChatLogic final: public robotik::ScenarioLogic
{
public:

    // -------------------------------------------------------------------------
    //! Binds the tools, then opens the model of the x.llm.yaml file.
    // -------------------------------------------------------------------------
    void setup(robotik::Mission& p_mission, robotik::SceneView* /*p_view*/) override
    {
        robotik::MissionDialog& dialog = p_mission.dialog();
        robotik::DialogTools& tools = dialog.tools();

        // A name is needed: the robot asks for it when nobody said it.
        tools.bind(
            "greet",
            "Greet the person by name.",
            [](std::string p_name)
            { return robotik::Launch::say("Nice to meet you, " + p_name + "."); },
            robotik::Param{ .name = "name",
                            .description = "First name of the person",
                            .question = "What is your name?" });

        // No argument: the generic Home skill moves the arm to its rest pose.
        tools.bind("home",
                   "Go back to the rest position.",
                   [] { return robotik::Launch::skill("Home"); });

    }
};

// ****************************************************************************
//! The plugin: one scenario, one scenario logic.
// ****************************************************************************
class ChatbotPlugin final: public robotik::ScenarioPlugin
{
public:

    // -------------------------------------------------------------------------
    //! The id must match plugin.id in plugin.yaml.
    // -------------------------------------------------------------------------
    static robotik::PluginInfo describe()
    {
        return { .id = "robotik.chatbot" };
    }

    // -------------------------------------------------------------------------
    //! Scenario id (as in plugin.yaml) -> the scenario logic it runs.
    // -------------------------------------------------------------------------
    ChatbotPlugin() : ScenarioPlugin({ { "chat", robotik::logic<ChatLogic>() } })
    {
    }
};

ROBOTIK_EXPORT_PLUGIN(ChatbotPlugin)
