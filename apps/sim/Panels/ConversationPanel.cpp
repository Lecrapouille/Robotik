// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.
#include "UI/Ui.hpp"

#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Simulation/Scenario/DialogFile.hpp"
#include "RobotIK/Simulation/Story/Story.hpp"

#include <imgui.h>
#include <imgui_stdlib.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <span>
#include <utility>
#include <vector>

// -----------------------------------------------------------------------------
//! True when @p_id names a robot of the cell: its words go on the right.
static bool isRobot(robotik::Simulation const& p_simulation,
                    std::string const& p_id)
{
    return p_simulation.cell().findRobot(p_id) != nullptr;
}

// -----------------------------------------------------------------------------
//! One line of the chat as plain text, to copy: "speaker (12.3 s): text".
static std::string asText(robotik::Utterance const& p_said)
{
    char time[32];
    std::snprintf(time, sizeof(time), "%.1f s", p_said.time.value());
    return p_said.speaker + " (" + time + "): " + p_said.text;
}

// -----------------------------------------------------------------------------
//! The items of the right-click menu of a bubble: copy its sentence, or the
//! whole chat (@p p_all), one line per sentence.
static void copyMenu(robotik::Utterance const& p_said,
                     std::span<robotik::Utterance const> p_all)
{
    if (ImGui::MenuItem("Copy the sentence"))
    {
        ImGui::SetClipboardText(p_said.text.c_str());
    }
    if (ImGui::MenuItem("Copy the whole chat"))
    {
        std::string all;
        for (robotik::Utterance const& said : p_all)
        {
            all += asText(said) + "\n";
        }
        ImGui::SetClipboardText(all.c_str());
    }
}

// -----------------------------------------------------------------------------
//! One sentence as a bubble: people on the left, robots on the right. A
//! right click copies the sentence, or the whole chat (@p p_all).
static void bubble(robotik::Utterance const& p_said,
                   bool p_robot,
                   std::span<robotik::Utterance const> p_all)
{
    float const width = ImGui::GetContentRegionAvail().x;
    float const bubble_width = width * 0.75F;
    if (p_robot)
    {
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + width - bubble_width);
    }
    ImVec4 const color = p_robot ? BLUE : GREEN;
    ImGui::PushStyleColor(ImGuiCol_ChildBg,
                          ImVec4(color.x, color.y, color.z, 0.18F));
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 6.0F);
    std::string const id = "##said" + std::to_string(p_said.time.value()) +
                           p_said.speaker + p_said.id;
    if (ImGui::BeginChild(id.c_str(),
                          ImVec2(bubble_width, 0.0F),
                          ImGuiChildFlags_AutoResizeY |
                              ImGuiChildFlags_AlwaysUseWindowPadding))
    {
        ImGui::TextColored(color,
                           "%s  %.1f s",
                           p_said.speaker.c_str(),
                           p_said.time.value());
        if (!p_said.to.empty())
        {
            ImGui::SameLine();
            ImGui::TextDisabled("to %s", p_said.to.c_str());
        }
        // A read-only text field: the mouse selects words, Ctrl+C copies
        // them. Without a frame, it looks like plain text.
        float const text_width = ImGui::GetContentRegionAvail().x;
        float const text_height =
            ImGui::CalcTextSize(p_said.text.c_str(), nullptr, false,
                                text_width - ImGui::GetStyle().FramePadding.x * 2.0F)
                .y +
            ImGui::GetStyle().FramePadding.y * 2.0F;
        ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.0F, 0.0F, 0.0F, 0.0F));
        std::string text = p_said.text;
        ImGui::InputTextMultiline("##text",
                                  &text,
                                  ImVec2(text_width, text_height),
                                  ImGuiInputTextFlags_ReadOnly |
                                      ImGuiInputTextFlags_WordWrap |
                                      ImGuiInputTextFlags_NoHorizontalScroll);
        ImGui::PopStyleColor();
        if (ImGui::BeginPopupContextItem("##copy"))
        {
            copyMenu(p_said, p_all);
            ImGui::EndPopup();
        }
        if (!p_said.asks.empty())
        {
            std::string asks = "asks:";
            for (std::string const& slot : p_said.asks)
            {
                asks += " " + slot;
            }
            ImGui::TextDisabled("%s", asks.c_str());
        }
        if (ImGui::BeginPopupContextWindow("##copy_bubble"))
        {
            copyMenu(p_said, p_all);
            ImGui::EndPopup();
        }
    }
    ImGui::EndChild();
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();
}

// -----------------------------------------------------------------------------
//! The sentences of the run, the "..." of a model that thinks, and the
//! field to speak for a person.
static void chatView(App& p_app)
{
    robotik::Simulation& simulation = *p_app.simulation;
    robotik::SimulatedMission& mission = simulation.mission();
    robotik::Story const* story = mission.story();
    robotik::MissionDialog const* dialog = mission.findDialog();

    float const footer = ImGui::GetFrameHeightWithSpacing() * 2.2F;
    if (ImGui::BeginChild("##chat", ImVec2(0.0F, -footer)))
    {
        if (story == nullptr || story->utterances().empty())
        {
            ImGui::TextDisabled("Nobody spoke yet.");
        }
        else
        {
            for (robotik::Utterance const& said : story->utterances())
            {
                bubble(said, isRobot(simulation, said.speaker), story->utterances());
            }
        }
        if (dialog != nullptr && !dialog->isReady())
        {
            ImGui::TextColored(ORANGE, "...");
            ImGui::SameLine();
            ImGui::TextDisabled("Loading %s: the run starts when it is ready",
                                dialog->getModel()->getName().c_str());
        }
        else if (dialog != nullptr && dialog->getConversation() != nullptr &&
                 dialog->getConversation()->isThinking())
        {
            ImGui::TextColored(ORANGE, "...");
            ImGui::SameLine();
            ImGui::TextDisabled("%s thinks",
                                dialog->getModel() != nullptr
                                    ? dialog->getModel()->getName().c_str()
                                    : "the model");
        }
        // Follow the last sentence unless the operator scrolled up.
        if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 4.0F)
        {
            ImGui::SetScrollHereY(1.0F);
        }
    }
    ImGui::EndChild();

    // --- Speak for a person of the story. -----------------------------------
    std::vector<std::string> actors;
    for (robotik::EntityDesc const& entity : simulation.cell().getDesc().entities)
    {
        if (entity.type == robotik::EntityDesc::Type::Actor)
        {
            actors.push_back(entity.id);
        }
    }
    if (actors.empty() || story == nullptr)
    {
        ImGui::TextDisabled("The world has no person to speak for.");
        return;
    }
    UiState& ui = p_app.ui;
    if (std::find(actors.begin(), actors.end(), ui.chat_actor) == actors.end())
    {
        ui.chat_actor = actors.front();
    }
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 7.0F);
    if (ImGui::BeginCombo("##as", ui.chat_actor.c_str()))
    {
        for (std::string const& actor : actors)
        {
            if (ImGui::Selectable(actor.c_str(), actor == ui.chat_actor))
            {
                ui.chat_actor = actor;
            }
        }
        ImGui::EndCombo();
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(-ImGui::GetFontSize() * 4.0F);
    bool send = ImGui::InputTextWithHint("##say",
                                         "Say something to the robot...",
                                         &ui.chat_text,
                                         ImGuiInputTextFlags_EnterReturnsTrue);
    ImGui::SameLine();
    send = ImGui::Button("Say") || send;
    if (send && !ui.chat_text.empty())
    {
        try
        {
            mission.sayAs(ui.chat_actor, ui.chat_text);
            ui.chat_text.clear();
        }
        catch (std::exception const& p_error)
        {
            p_app.error = p_error.what();
        }
        ImGui::SetKeyboardFocusHere(-1);
    }
    ImGui::TextDisabled("Heard by a microphone within range, while the run "
                        "plays.");
}

// -----------------------------------------------------------------------------
//! The tools offered, as the model receives them.
static void toolsView(App& p_app, robotik::MissionDialog const& p_dialog)
{
    robotik::SimulatedMission const& mission = p_app.simulation->mission();
    for (robotik::ToolSpec const& tool : p_dialog.getOfferedTools(mission))
    {
        if (!ImGui::TreeNodeEx(tool.name.c_str(),
                               ImGuiTreeNodeFlags_DefaultOpen))
        {
            continue;
        }
        ImGui::TextWrapped("%s", tool.description.c_str());
        for (robotik::ParamSpec const& param : tool.params)
        {
            ImGui::BulletText("%s (%s%s)%s%s",
                              param.name.c_str(),
                              robotik::toString(param.type),
                              param.required ? "" : ", optional",
                              param.fallback ? " = " : "",
                              param.fallback ? param.fallback->c_str() : "");
            if (!param.choices.empty())
            {
                std::string choices;
                for (std::string const& choice : param.choices)
                {
                    choices += (choices.empty() ? "" : ", ") + choice;
                }
                ImGui::Indent();
                ImGui::TextDisabled("one of: %s", choices.c_str());
                ImGui::Unindent();
            }
        }
        ImGui::TreePop();
    }
}

// -----------------------------------------------------------------------------
//! Chooses the language model of every dialog; the scenario loads again at
//! the next frame. The choice stays for the next scenarios.
static void chooseLlm(App& p_app, std::string p_name)
{
    if (p_app.llm != p_name)
    {
        p_app.llm = std::move(p_name);
        p_app.ui.pending_reload = true;
    }
}

// -----------------------------------------------------------------------------
//! Where a model runs, from its URL: "this computer" for localhost, else
//! the host (api.mistral.ai). The provider (openai) names only the format
//! of the messages, which Ollama and Mistral share: it misleads in a list.
static std::string whereItRuns(std::string const& p_url)
{
    std::size_t start = p_url.find("://");
    start = start == std::string::npos ? 0U : start + 3U;
    std::size_t const end = p_url.find_first_of(":/", start);
    std::string const host = p_url.substr(start, end - start);
    if (host == "localhost" || host == "127.0.0.1")
    {
        return "this computer";
    }
    return host;
}

// -----------------------------------------------------------------------------
//! The language model: the script, what the scenario says, or a model of
//! ~/.config/robotik/llms and data/llms. A model whose key is not in the
//! environment, or whose provider the simulator does not offer, cannot be
//! chosen.
static void modelChooser(App& p_app, robotik::MissionDialog const& p_dialog)
{
    std::string const current = p_dialog.getModel() != nullptr
                                    ? p_dialog.getModel()->getName()
                                    : std::string("no model");
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.6F);
    if (!ImGui::BeginCombo("Model", current.c_str()))
    {
        return;
    }

    // The choices that need no file.
    if (ImGui::Selectable("As the scenario says", p_app.llm.empty()))
    {
        chooseLlm(p_app, std::string());
    }
    if (ImGui::Selectable("Script (no network)",
                          p_app.llm == robotik::SCRIPTED_LLM))
    {
        chooseLlm(p_app, std::string(robotik::SCRIPTED_LLM));
    }
    ImGui::Separator();

    // Then the models described in files.
    auto const files = robotik::findLlmFiles();
    if (files.empty())
    {
        ImGui::TextDisabled("No x.llm.yaml in ~/.config/robotik/llms "
                            "nor data/llms");
    }
    for (auto const& [name, file] : files)
    {
        robotik::Result<robotik::LlmSpec> const spec =
            robotik::readLlmFile(file);

        // Why it cannot be used here, if so: a wrong file, no provider, no
        // key. It stays in the list, greyed, with the reason.
        std::string why;
        std::string label = name;
        if (!spec)
        {
            why = spec.error();
        }
        else
        {
            label += "  " + spec.value().model + " (" +
                     whereItRuns(spec.value().url) + ")";
            std::string const& key = spec.value().api_key_env;
            char const* value =
                key.empty() ? nullptr : std::getenv(key.c_str());
            if (!robotik::hasLanguageModelProvider(spec.value().provider))
            {
                why = "This simulator has no provider '" +
                      spec.value().provider +
                      "' (the web page talks to no server).";
            }
            else if (!key.empty() && (value == nullptr || *value == '\0'))
            {
                why = "Set the environment variable " + key +
                      " to the key of the API, then start the simulator.";
            }
        }
        if (ImGui::Selectable(label.c_str(),
                              p_app.llm == name,
                              why.empty() ? ImGuiSelectableFlags_None
                                          : ImGuiSelectableFlags_Disabled))
        {
            chooseLlm(p_app, name);
        }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        {
            ImGui::SetTooltip(
                "%s", why.empty() ? file.string().c_str() : why.c_str());
        }
    }
    ImGui::EndCombo();
}

// -----------------------------------------------------------------------------
void conversationPanel(App& p_app)
{
    if (!beginPanel(p_app, PanelKind::Conversation, "Conversation"))
    {
        ImGui::End();
        return;
    }
    if (!p_app.simulation)
    {
        emptyState("No scenario loaded.");
        ImGui::End();
        return;
    }
    robotik::MissionDialog const* dialog =
        p_app.simulation->mission().findDialog();
    if (dialog != nullptr)
    {
        badge("DIALOG", BLUE);
        ImGui::SameLine();
        modelChooser(p_app, *dialog);
    }
    else
    {
        ImGui::TextDisabled("No dialog: section; the story speaks alone.");
    }
    if (ImGui::BeginTabBar("##conversation"))
    {
        if (ImGui::BeginTabItem("Chat"))
        {
            chatView(p_app);
            ImGui::EndTabItem();
        }
        if (dialog != nullptr && ImGui::BeginTabItem("What the robot believes"))
        {
            // The text the model reads at this step: beliefs only.
            std::string const text = dialog->describe(p_app.simulation->mission());
            if (ImGui::BeginChild("##believes"))
            {
                ImGui::TextUnformatted(text.c_str());
            }
            ImGui::EndChild();
            ImGui::EndTabItem();
        }
        if (dialog != nullptr && ImGui::BeginTabItem("Tools"))
        {
            toolsView(p_app, *dialog);
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::End();
}
