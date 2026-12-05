// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The GRAFCET of the controller, drawn by the NetViewer of
// TimedPetriNetEditor: what the editor shows is what runs. Only this file
// of the simulator includes TimedPetriNetEditor.

#include "App.hpp"
#include "Colors.hpp"
#include "Ui.hpp"

#include "RobotIK/Autonomy/Grafcet/GrafcetController.hpp"

#include "Editor/NetViewer.hpp"
#include "PetriNet/GrafcetEngine.hpp"
#include "PetriNet/PetriNet.hpp"

#include <imgui.h>

#include <string>
#include <vector>

//! One viewer per graph (pan and zoom of the user), for one controller.
struct GrafcetViews
{
    robotik::GrafcetController const* controller = nullptr;
    std::vector<tpne::NetViewer> viewers;
};

//! What the viewer needs to tell if an action of a step runs.
struct GraphActions
{
    tpne::GrafcetEngine const* engine;
    tpne::Net const* net;
};

// -----------------------------------------------------------------------------
//! Called by the viewer for each action of each step.
static bool actionRuns(size_t p_place, size_t p_action, void* p_data)
{
    GraphActions const& graph = *static_cast<GraphActions const*>(p_data);
    return graph.engine->actionState(*graph.net, p_place, p_action).active;
}

// -----------------------------------------------------------------------------
//! The buttons of the operator desk: the inputs no skill nor observer gives.
static void operatorInputs(robotik::GrafcetController& p_grafcet)
{
    std::map<std::string, int> const inputs = p_grafcet.getOperatorInputs();
    if (inputs.empty())
    {
        return;
    }
    ImGui::TextUnformatted("Operator");
    ImGui::SameLine();
    helpMarker("Inputs no skill nor observer gives: the buttons of the "
               "operator desk. Click: push button (1 during one cycle of the "
               "GRAFCET, for Dcy, Rearm). Right click: latch or release (for "
               "an emergency stop AU).");
    for (auto const& [name, value] : inputs)
    {
        ImGui::SameLine();
        bool const on = (value != 0);
        if (on)
        {
            ImGui::PushStyleColor(ImGuiCol_Button, GREEN);
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.0F, 0.0F, 0.0F, 1.0F));
        }
        if (ImGui::SmallButton(name.c_str()))
        {
            p_grafcet.pulse(name);
        }
        if (ImGui::IsItemClicked(ImGuiMouseButton_Right))
        {
            p_grafcet.setInput(name, on ? 0 : 1);
        }
        if (on)
        {
            ImGui::PopStyleColor(2);
        }
        if (ImGui::IsItemHovered())
        {
            ImGui::SetTooltip("%s = %d\nclick: push, right click: %s",
                              name.c_str(),
                              value,
                              on ? "release" : "latch");
        }
    }
}

// -----------------------------------------------------------------------------
bool grafcetView(App& p_app)
{
    if (!p_app.simulation)
    {
        return false;
    }
    robotik::GrafcetController* grafcet = p_app.simulation->mission().grafcet();
    if (grafcet == nullptr)
    {
        return false;
    }
    std::vector<tpne::Net> const& graphs = grafcet->graphs();
    std::shared_ptr<GrafcetViews>& views = p_app.ui.grafcet_views;
    if (views == nullptr || views->controller != grafcet)
    {
        views = std::make_shared<GrafcetViews>();
        views->controller = grafcet;
        views->viewers.assign(graphs.size(), tpne::NetViewer{});
    }

    operatorInputs(*grafcet);
    std::string steps;
    for (std::string const& step : grafcet->getActiveSteps())
    {
        steps += (steps.empty() ? "" : "  ") + step;
    }
    ImGui::TextColored(ORANGE, "%s", steps.c_str());
    ImGui::SameLine();
    ImGui::TextDisabled("(%zu firings)", grafcet->countFirings());
    for (std::string const& warning : grafcet->getWarnings())
    {
        ImGui::TextColored(RED, "%s", warning.c_str());
    }

    tpne::GrafcetEngine const& engine = grafcet->engine();
    if (ImGui::BeginTabBar("##grafcet"))
    {
        for (size_t i = 0U; i < graphs.size(); ++i)
        {
            if (!ImGui::BeginTabItem(graphs[i].name.c_str()))
            {
                continue;
            }
            GraphActions actions{ &engine, &graphs[i] };
            tpne::NetViewer::Options options;
            options.initial_marking = &engine.initialMarking(graphs[i]);
            options.is_action_active = &actionRuns;
            options.data = &actions;
            ImGui::TextDisabled(
                "Drag to pan, wheel to zoom, double click to fit.");
            views->viewers[i].draw("##net", graphs[i], options);
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    return true;
}
