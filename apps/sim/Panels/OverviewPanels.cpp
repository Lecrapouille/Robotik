// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.
#include "UI/Ui.hpp"

#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Scenario/FileRole.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"

#include <imgui.h>

#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>
#include <string_view>
#include <vector>

// -----------------------------------------------------------------------------
//! Display name of an entity type.
static char const* typeOf(robotik::EntityDesc::Type p_type)
{
    switch (p_type)
    {
        case robotik::EntityDesc::Type::Robot:
            return "robot";
        case robotik::EntityDesc::Type::Tool:
            return "tool";
        case robotik::EntityDesc::Type::Body:
            return "body";
        case robotik::EntityDesc::Type::Prop:
            return "prop";
        case robotik::EntityDesc::Type::Actor:
            return "actor";
    }
    return "";
}

// -----------------------------------------------------------------------------
//! Display name of a sensor type.
static char const* typeOf(robotik::SensorDesc::Type p_type)
{
    switch (p_type)
    {
        case robotik::SensorDesc::Type::Camera:
            return "camera";
        case robotik::SensorDesc::Type::Imu:
            return "imu";
        case robotik::SensorDesc::Type::Range:
            return "range";
        case robotik::SensorDesc::Type::ForceTorque:
            return "force/torque";
        case robotik::SensorDesc::Type::Microphone:
            return "microphone";
    }
    return "";
}

// -----------------------------------------------------------------------------
//! Id of the entity this one is attached to, without the link.
static std::string parentOf(robotik::EntityDesc const& p_entity)
{
    if (!p_entity.attach)
    {
        return {};
    }
    std::string_view const parent = p_entity.attach->parent;
    return std::string(parent.substr(0, parent.find('.')));
}

//! Forward declaration: one entity and the devices hanging from it.
static void entityRow(App& p_app,
                      robotik::CellDesc const& p_world,
                      robotik::EntityDesc const& p_entity);

// -----------------------------------------------------------------------------
//! Rows of the entities attached to this parent.
static void children(App& p_app,
                     robotik::CellDesc const& p_world,
                     std::string const& p_parent)
{
    for (robotik::EntityDesc const& entity : p_world.entities)
    {
        if (parentOf(entity) == p_parent && entity.id != p_parent)
        {
            entityRow(p_app, p_world, entity);
        }
    }
}

// -----------------------------------------------------------------------------
//! Physics cell of an entity or an actuator: its level, then what the
//! physics backend makes of it. A level set in physics.overrides is bright,
//! the level of the scenario is grey.
static void
physicsCell(App const& p_app, std::string const& p_id, char const* p_engine)
{
    robotik::PhysicsSpec const& physics = p_app.simulation->scenario().cell.physics;
    bool const own = physics.overrides.contains(p_id);
    char const* const level = robotik::toString(fidelityOf(physics, p_id));
    if (own)
    {
        ImGui::TextUnformatted(level);
    }
    else
    {
        ImGui::TextDisabled("%s", level);
    }
    ImGui::SetItemTooltip(own ? "Set for %s in physics.overrides."
                              : "Level of the scenario (physics.fidelity).",
                          p_id.c_str());
    if (p_engine != nullptr)
    {
        ImGui::SameLine();
        ImGui::TextDisabled("· %s", p_engine);
    }
}

// -----------------------------------------------------------------------------
//! What the physics backend makes of an entity, read from the description
//! like the cell does when it builds the physics.
static char const* engineOf(App const& p_app,
                            robotik::EntityDesc const& p_entity)
{
    switch (p_entity.type)
    {
        case robotik::EntityDesc::Type::Robot:
            return "joints";
        case robotik::EntityDesc::Type::Tool:
            return "on the flange";
        case robotik::EntityDesc::Type::Body:
            return p_entity.physics == robotik::EntityDesc::Physics::Free
                       ? "free body"
                       : "fixed";
        case robotik::EntityDesc::Type::Actor:
            return "moved by the story";
        case robotik::EntityDesc::Type::Prop:
            if (!robotik::isRigidProp(p_app.simulation->cell().getDesc(), p_entity))
            {
                return "moved by the grasp";
            }
            return p_entity.shape->type == robotik::ShapeDesc::Type::Box
                       ? "free body"
                       : "static walls";
    }
    return "";
}

// -----------------------------------------------------------------------------
//! One childless row: name, type and a detail.
static void leaf(char const* p_name, char const* p_type, char const* p_detail)
{
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    ImGui::TreeNodeEx(
        p_name,
        ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen |
            ImGuiTreeNodeFlags_Bullet | ImGuiTreeNodeFlags_SpanFullWidth);
    ImGui::TableNextColumn();
    ImGui::TextDisabled("%s", p_type);
    ImGui::TableNextColumn();
    ImGui::TextUnformatted(p_detail);
    ImGui::TableNextColumn();
    ImGui::TableNextColumn();
}

// -----------------------------------------------------------------------------
//! One entity row and the sensors, actuators and children under it.
static void entityRow(App& p_app,
                      robotik::CellDesc const& p_world,
                      robotik::EntityDesc const& p_entity)
{
    robotik::Simulation const& simulation = *p_app.simulation;

    // A row unfolds when it carries something: a device, or an entity
    // attached to it.
    bool has_children =
        !p_entity.sensors.empty() || !p_entity.actuators.empty();
    for (robotik::EntityDesc const& other : p_world.entities)
    {
        has_children = has_children || (parentOf(other) == p_entity.id &&
                                        other.id != p_entity.id);
    }
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    ImGuiTreeNodeFlags flags =
        ImGuiTreeNodeFlags_SpanFullWidth | ImGuiTreeNodeFlags_DefaultOpen;
    if (!has_children)
    {
        flags |= ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen;
    }
    bool const open = ImGui::TreeNodeEx(p_entity.id.c_str(), flags);
    ImGui::TableNextColumn();
    ImGui::TextDisabled("%s", typeOf(p_entity.type));
    ImGui::TableNextColumn();

    // What it looks like: its model, or its box with its color and size.
    if (!p_entity.model_ref.empty())
    {
        ImGui::TextUnformatted(p_entity.model_ref.c_str());
    }
    else if (p_entity.shape)
    {
        robotik::Vector3 const& size = p_entity.shape->size;
        ImGui::ColorButton("##color",
                           ImVec4(p_entity.shape->color[0],
                                  p_entity.shape->color[1],
                                  p_entity.shape->color[2],
                                  1.0F),
                           ImGuiColorEditFlags_NoTooltip,
                           ImVec2(10.0F, 10.0F));
        ImGui::SameLine();
        ImGui::Text("%s %.2fx%.2fx%.2f m",
                    p_entity.shape->type == robotik::ShapeDesc::Type::Container
                        ? "container"
                        : "box",
                    size.x,
                    size.y,
                    size.z);
    }
    ImGui::TableNextColumn();
    physicsCell(p_app, p_entity.id, engineOf(p_app, p_entity));
    ImGui::TableNextColumn();

    // Where it is now. A tool in no hand has no pose.
    if (p_entity.type != robotik::EntityDesc::Type::Robot)
    {
        try
        {
            robotik::Vector3 const at =
                simulation.cell().requirePose(p_entity.id).position;
            ImGui::Text("%.2f %.2f %.2f", at.x, at.y, at.z);
        }
        catch (std::exception const&)
        {
            ImGui::TextDisabled(p_entity.type == robotik::EntityDesc::Type::Tool
                                    ? "stored"
                                    : "-");
        }
    }
    if (!has_children || !open)
    {
        return;
    }

    // Its devices, then the entities attached to it.
    for (robotik::SensorDesc const& sensor : p_entity.sensors)
    {
        leaf(sensor.name.c_str(), "sensor", typeOf(sensor.type));
    }
    for (robotik::ActuatorDesc const& actuator : p_entity.actuators)
    {
        leaf(actuator.name.c_str(), "actuator", typeOf(actuator));
        if (std::holds_alternative<robotik::ActuatorDesc::Vacuum>(
                actuator.kind))
        {
            // The level of a gripper says how it holds: the cell welds the
            // object at rigid, moves it with the tool at abstract.
            ImGui::TableSetColumnIndex(3);
            bool const rigid =
                fidelityOf(p_app.simulation->scenario().cell.physics,
                           actuator.name) != robotik::PhysicsFidelity::Abstract;
            physicsCell(p_app, actuator.name, rigid ? "welds" : "carries");
        }
    }
    children(p_app, p_world, p_entity.id);
    ImGui::TreePop();
}

// -----------------------------------------------------------------------------
std::string readShown(std::filesystem::path const& p_path)
{
    constexpr std::uintmax_t LIMIT = 2U * 1024U * 1024U;
    std::error_code error;
    std::uintmax_t const size = std::filesystem::file_size(p_path, error);
    if (error)
    {
        return "# Cannot read this file: " + error.message();
    }
    if (size > LIMIT)
    {
        return "# " + std::to_string(size / (1024U * 1024U)) +
               " MB: too large to show here.";
    }
    std::ifstream file(p_path, std::ios::binary);
    std::string text((std::istreambuf_iterator<char>(file)),
                     std::istreambuf_iterator<char>());
    if (text.find('\0') != std::string::npos)
    {
        return "# Binary file, " + std::to_string(size) + " bytes.";
    }
    return text;
}

// -----------------------------------------------------------------------------
void worldView(App& p_app)
{
    if (!p_app.simulation)
    {
        emptyState("No scenario loaded.");
        return;
    }
    robotik::CellDesc const& world = p_app.simulation->scenario().cell;
    robotik::PhysicsSpec const& physics = p_app.simulation->scenario().cell.physics;
    ImGui::TextDisabled("%s  ·  %zu entities  ·  %s  ·  physics %s, %zu "
                        "override%s",
                        world.id.c_str(),
                        world.entities.size(),
                        world.floor ? "physical floor" : "no physical floor",
                        robotik::toString(physics.fidelity),
                        physics.overrides.size(),
                        physics.overrides.size() == 1U ? "" : "s");
    ImGui::SameLine();
    helpMarker(
        "Physics: the level of each entity, then what the physics engine "
        "makes of it.\n\n"
        "abstract: a held object follows the tool, a released one is put "
        "down where it belongs. No contact, no fall.\n"
        "rigid: objects are bodies of the engine; a grasp welds the object "
        "to the tool, a release lets it fall.\n"
        "contact: the tool holds by force (suction, friction). Not built "
        "yet.\n\n"
        "Bright: set in physics.overrides of the scenario. Grey: the level "
        "of the scenario. A rigid gripper makes the boxes it may take free "
        "bodies, even at the abstract level.");
    ImGuiTableFlags const flags =
        ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV |
        ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY;
    if (beginTable("entities", 5, flags))
    {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn(
            "Entity", ImGuiTableColumnFlags_WidthStretch, 1.5F);
        ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn(
            "Model", ImGuiTableColumnFlags_WidthStretch, 1.5F);
        ImGui::TableSetupColumn(
            "Physics", ImGuiTableColumnFlags_WidthStretch, 1.3F);
        ImGui::TableSetupColumn(
            "Position (m)", ImGuiTableColumnFlags_WidthStretch, 1.3F);
        ImGui::TableHeadersRow();
        for (robotik::EntityDesc const& entity : world.entities)
        {
            std::string const parent = parentOf(entity);
            if (parent.empty() || robotik::findEntity(world, parent) == nullptr)
            {
                entityRow(p_app, world, entity);
            }
        }
        endTable();
    }
}

// -----------------------------------------------------------------------------
//! True when both paths name the same file.
static bool same(std::filesystem::path const& p_a,
                 std::filesystem::path const& p_b)
{
    std::error_code error;
    return !p_a.empty() && !p_b.empty() &&
           std::filesystem::equivalent(p_a, p_b, error);
}

// -----------------------------------------------------------------------------
//! Kind of a file: from its double extension (FileRole.hpp), else
//! from the first top-level key of a YAML file.
static FileTab kindOf(std::filesystem::path const& p_path,
                      std::string const& p_text)
{
    // The name of the file says its role: x.world.yaml, x.bt.yaml...
    switch (robotik::fileRole(p_path))
    {
        case robotik::FileRole::World:
            return FileTab::World;
        case robotik::FileRole::Scenario:
        case robotik::FileRole::Rl:
            return FileTab::Scenario;
        case robotik::FileRole::Tree:
            return FileTab::Tree;
        case robotik::FileRole::Grafcet:
            return FileTab::Grafcet;
        case robotik::FileRole::Experiment:
            return FileTab::Experiment;
        case robotik::FileRole::Domain:
            return FileTab::Planner;
        case robotik::FileRole::Trajectory:
        case robotik::FileRole::Story:
        case robotik::FileRole::Robot:
        case robotik::FileRole::Factory:
        case robotik::FileRole::Regressions:
        case robotik::FileRole::Llm:
        case robotik::FileRole::DialogScript:
        case robotik::FileRole::Mission:
            return FileTab::Other;
        case robotik::FileRole::Unknown:
            break;
    }

    // An older name (arm.yaml): the first key of the text tells.
    std::string const name = p_path.filename().string();
    if (!name.ends_with(".yml") && !name.ends_with(".yaml"))
    {
        return FileTab::Other;
    }
    std::string_view rest(p_text);
    while (!rest.empty())
    {
        std::size_t const end = rest.find('\n');
        std::string_view const line = rest.substr(0, end);
        rest = end == std::string_view::npos ? std::string_view{}
                                             : rest.substr(end + 1U);

        // Only a key at the start of a line counts.
        if (line.empty() || line.front() == '#' || line.front() == ' ')
        {
            continue;
        }
        if (line.starts_with("world:"))
        {
            return FileTab::World;
        }
        if (line.starts_with("scenario:"))
        {
            return FileTab::Scenario;
        }
        if (line.starts_with("experiment:"))
        {
            return FileTab::Experiment;
        }
        if (line.starts_with("BehaviorTree:"))
        {
            return FileTab::Tree;
        }

        // Another first key: not a file of RobotIK.
        break;
    }
    return FileTab::Other;
}

// -----------------------------------------------------------------------------
//! The file a tab shows: the one chosen in Files, else the loaded one.
static ShownFile shownIn(App const& p_app, FileTab p_tab)
{
    ShownFile const& chosen =
        p_app.ui.shown_files[static_cast<std::size_t>(p_tab)];
    if (!chosen.path.empty())
    {
        return chosen;
    }
    switch (p_tab)
    {
        case FileTab::Scenario:
            return { p_app.scenario_path, p_app.scenario_text };
        case FileTab::World:
            return { p_app.world_path, p_app.world_text };
        case FileTab::Tree:
            if (p_app.simulation)
            {
                return { p_app.simulation->scenario().mission.controller.behavior_tree,
                         p_app.tree_text };
            }
            return {};
        case FileTab::Grafcet:
            if (p_app.simulation &&
                p_app.simulation->scenario().mission.controller.grafcet)
            {
                return { p_app.simulation->scenario().mission.controller.grafcet->file,
                         p_app.grafcet_text };
            }
            return {};
        case FileTab::Planner:
        case FileTab::Experiment:
        case FileTab::Asset:
        case FileTab::Other:
            return {};
    }
    return {};
}

// -----------------------------------------------------------------------------
std::filesystem::path shownFile(App const& p_app, FileTab p_tab)
{
    return shownIn(p_app, p_tab).path;
}

// -----------------------------------------------------------------------------
//! Planner tab: not one file but the texts of the planner of a scenario
//! that plans, or a domain chosen in Files.
static void plannerTab(App& p_app)
{
    ShownFile& chosen =
        p_app.ui.shown_files[static_cast<std::size_t>(FileTab::Planner)];
    bool const plans =
        p_app.simulation &&
        p_app.simulation->mission().getDiagnostics().planner != nullptr;
    ImGuiTabItemFlags flags = 0;
    if (p_app.ui.select_tab == FileTab::Planner)
    {
        flags |= ImGuiTabItemFlags_SetSelected;
        p_app.ui.select_tab.reset();
    }
    if (ImGui::BeginTabItem("Planner###Planner", nullptr, flags))
    {
        if (p_app.ui.active_tab != FileTab::Planner)
        {
            p_app.ui.active_tab = FileTab::Planner;
            showView(p_app, FileTab::Planner, false);
        }
        if (chosen.path.empty() && !plans)
        {
            emptyState("This scenario does not plan.\nClick a .domain.pddl "
                       "in the Plugin panel to read it.");
        }
        else if (chosen.path.empty())
        {
            plannerTexts(p_app);
        }
        else
        {
            ImGui::TextColored(ORANGE,
                               plans ? "Not the domain of the loaded scenario."
                                     : "The loaded scenario does not plan.");
            if (plans)
            {
                ImGui::SameLine();
                if (ImGui::SmallButton("Show the planner"))
                {
                    chosen = {};
                }
            }
            if (!chosen.path.empty())
            {
                textView(chosen.path, chosen.text);
            }
        }
        ImGui::EndTabItem();
    }
}

// -----------------------------------------------------------------------------
//! Selects one package file and shows it in the text panel.
static void fileTab(App& p_app, FileTab p_tab, char const* p_label)
{
    std::size_t const index = static_cast<std::size_t>(p_tab);
    ShownFile const shown = shownIn(p_app, p_tab);
    // The Behavior tree tab stays, empty, for a scenario without a tree.
    if (shown.path.empty() && p_tab != FileTab::Tree)
    {
        return;
    }
    bool const loaded = p_app.ui.shown_files[index].path.empty();
    bool keep = true;
    // The Other tab may be closed; the others follow the loaded scenario.
    bool* const closable = p_tab == FileTab::Other ? &keep : nullptr;
    ImGuiTabItemFlags flags = 0;
    if (p_app.ui.select_tab == p_tab)
    {
        flags |= ImGuiTabItemFlags_SetSelected;
        p_app.ui.select_tab.reset();
    }
    // A scenario driven by a learned policy (x.rl.yaml) is titled RL.
    char const* const title =
        p_tab == FileTab::Scenario &&
                robotik::fileRole(shown.path) == robotik::FileRole::Rl
            ? "RL"
            : p_label;
    std::string const label = p_tab == FileTab::Other
                                  ? shown.path.filename().string() + "###other"
                                  : std::string(title) + "###" + p_label;
    if (ImGui::BeginTabItem(label.c_str(), closable, flags))
    {
        // The view panel follows the tab read here.
        if (p_app.ui.active_tab != p_tab)
        {
            p_app.ui.active_tab = p_tab;
            if (p_tab != FileTab::Other)
            {
                showView(p_app, p_tab, false);
            }
        }
        if (!loaded && p_tab != FileTab::Experiment && p_tab != FileTab::Other)
        {
            ImGui::TextColored(ORANGE, "Not the file of the loaded scenario.");
            ImGui::SameLine();
            if (ImGui::SmallButton("Show the loaded one"))
            {
                p_app.ui.shown_files[index] = {};
            }
        }
        if (shown.path.empty())
        {
            emptyState("This scenario has no behavior tree.\nClick a .bt.yaml "
                       "in the Plugin panel to read it.");
        }
        else
        {
            // A tree or a GRAFCET is also a graph, a factory a flowshop
            // table: Package details draws them.
            if (p_tab == FileTab::Tree || p_tab == FileTab::Grafcet ||
                robotik::fileRole(shown.path) == robotik::FileRole::Factory)
            {
                if (ImGui::SmallButton("Display"))
                {
                    p_app.ui.view = p_tab;
                    showPanel(p_app, PanelKind::PackageView);
                }
                if (ImGui::IsItemHovered())
                {
                    ImGui::SetTooltip(p_tab == FileTab::Other
                                          ? "Shows the flowshop table of this "
                                            "factory in Package details."
                                          : "Draws this file as a graph in "
                                            "Package details.");
                }
            }
            textView(shown.path, shown.text);
        }
        ImGui::EndTabItem();
    }
    if (!keep)
    {
        p_app.ui.shown_files[index] = {};
    }
}

// -----------------------------------------------------------------------------
//! Asset tab: the file clicked in the Assets panel.
static void assetTab(App& p_app)
{
    AssetPreview& preview = p_app.ui.asset_preview;
    ImGuiTabItemFlags flags = 0;
    if (p_app.ui.select_tab == FileTab::Asset)
    {
        flags |= ImGuiTabItemFlags_SetSelected;
        p_app.ui.select_tab.reset();
    }
    if (ImGui::BeginTabItem("Asset###Asset", nullptr, flags))
    {
        p_app.ui.active_tab = FileTab::Asset;
        if (preview.path.empty())
        {
            emptyState("No asset shown.\nClick a model or a file in the "
                       "Assets panel.");
        }
        else
        {
            ImGui::SetItemTooltip("%s", preview.path.string().c_str());
            assetView(p_app);
        }
        ImGui::EndTabItem();
    }
}

// -----------------------------------------------------------------------------
void selectExperiment(App& p_app,
                      std::filesystem::path const& p_path,
                      bool p_focus)
{
    UiState& ui = p_app.ui;
    ui.experiment_path = p_path;
    ui.experiment.reset();
    ui.experiment_error.clear();
    robotik::Result<robotik::Experiment> loaded =
        robotik::loadExperiment(p_path);
    if (loaded)
    {
        ui.experiment = loaded.take();
    }
    else
    {
        ui.experiment_error = loaded.error();
    }
    ui.shown_files[static_cast<std::size_t>(FileTab::Experiment)] = {
        p_path, readShown(p_path)
    };
    if (p_focus)
    {
        showView(p_app, FileTab::Experiment, true);
    }
}

// -----------------------------------------------------------------------------
//! First scenario of @p_package whose planner reads the domain
//! @p_domain, or null.
static std::filesystem::path const*
scenarioOfDomain(robotik::PluginPackage const& p_package,
                 std::filesystem::path const& p_domain)
{
    for (robotik::PluginScenario const& scenario : p_package.scenarios)
    {
        try
        {
            robotik::Result<robotik::ConfigNode> loaded =
                robotik::ConfigNode::load(scenario.file);
            if (!loaded)
            {
                continue;
            }
            robotik::ConfigNode const node = loaded.take();
            robotik::ConfigNode const& run = node.at("scenario");
            for (robotik::ConfigNode const& place :
                 { run.at("controller").at("planner"),
                   run.at("controller").at("knowledge"),
                   run.at("mission"),
                   run.at("mission").at("planning") })
            {
                std::string const domain = place.text("domain");
                if (!domain.empty() && same(p_package.root / domain, p_domain))
                {
                    return &scenario.file;
                }
            }
        }
        catch (std::exception const&)
        {
            // A broken scenario reads no domain; the Demos menu says why.
        }
    }
    return nullptr;
}

// -----------------------------------------------------------------------------
void showFile(App& p_app, std::filesystem::path const& p_path)
{
    robotik::PluginPackage const* package =
        p_app.plugins.catalog().matchScenario(p_app.scenario_path).package;
    if (package != nullptr)
    {
        // A scenario of the package: load it, as the Demos menu does.
        for (robotik::PluginScenario const& scenario : package->scenarios)
        {
            if (same(scenario.file, p_path))
            {
                if (!same(scenario.file, p_app.scenario_path))
                {
                    requestScenario(p_app, scenario.file);
                }
                p_app.ui.shown_files[static_cast<std::size_t>(
                    FileTab::Scenario)] = {};
                showView(p_app, FileTab::Scenario, true);
                return;
            }
        }
    }
    // The domain of the running planner: the Planner tab shows it with the
    // problems and plans made from it.
    if (p_app.simulation &&
        same(p_app.simulation->mission().getSpec().knowledge.domain, p_path))
    {
        p_app.ui.shown_files[static_cast<std::size_t>(FileTab::Planner)] = {};
        showView(p_app, FileTab::Planner, true);
        return;
    }
    // The domain of another scenario of the package: load that scenario, the
    // Planner tab then shows the domain with its plans.
    if (package != nullptr &&
        robotik::fileRole(p_path) == robotik::FileRole::Domain)
    {
        if (std::filesystem::path const* scenario =
                scenarioOfDomain(*package, p_path))
        {
            requestScenario(p_app, *scenario);
            p_app.ui
                .shown_files[static_cast<std::size_t>(FileTab::Scenario)] = {};
            p_app.ui
                .shown_files[static_cast<std::size_t>(FileTab::Planner)] = {};
            showView(p_app, FileTab::Planner, true);
            return;
        }
    }
    std::string text = readShown(p_path);
    FileTab const tab = kindOf(p_path, text);
    if (tab == FileTab::Experiment)
    {
        selectExperiment(p_app, p_path, true);
        return;
    }
    ShownFile& shown = p_app.ui.shown_files[static_cast<std::size_t>(tab)];
    shown = {};
    // The file the scenario loaded is shown as such, not as a choice.
    if (tab == FileTab::Other || !same(shownIn(p_app, tab).path, p_path))
    {
        shown = { p_path, std::move(text) };
    }
    showView(p_app, tab, true);
}

// -----------------------------------------------------------------------------
void filesPanel(App& p_app)
{
    if (!beginPanel(p_app, PanelKind::Files, "Files"))
    {
        ImGui::End();
        return;
    }
    UiState& ui = p_app.ui;
    if (ui.shown_for != p_app.scenario_path)
    {
        ui.shown_for = p_app.scenario_path;
        for (FileTab const tab : { FileTab::Scenario,
                                   FileTab::World,
                                   FileTab::Tree,
                                   FileTab::Grafcet,
                                   FileTab::Planner })
        {
            ui.shown_files[static_cast<std::size_t>(tab)] = {};
        }
    }
    if (ImGui::BeginTabBar("files", ImGuiTabBarFlags_FittingPolicyScroll))
    {
        fileTab(p_app, FileTab::Scenario, "Scenario");
        fileTab(p_app, FileTab::World, "World");
        fileTab(p_app, FileTab::Tree, "Behavior tree");
        fileTab(p_app, FileTab::Grafcet, "GRAFCET");
        plannerTab(p_app);
        fileTab(p_app, FileTab::Experiment, "Experiment");
        assetTab(p_app);
        fileTab(p_app, FileTab::Other, "File");
        ImGui::EndTabBar();
    }
    // A tab that has nothing to show is not waited for.
    ui.select_tab.reset();
    ImGui::End();
}

// -----------------------------------------------------------------------------
void assertionsView(App& p_app)
{
    if (!p_app.simulation)
    {
        emptyState("No scenario loaded.");
        return;
    }
    robotik::Simulation const& simulation = *p_app.simulation;

    // The summary: how many of each verdict.
    std::size_t passed = 0;
    std::size_t failed = 0;
    std::size_t ignored = 0;
    for (robotik::Check const& check : simulation.checks())
    {
        passed += check.verdict == robotik::Check::Verdict::Passed ? 1U : 0U;
        failed += check.verdict == robotik::Check::Verdict::Failed ? 1U : 0U;
        ignored +=
            check.verdict == robotik::Check::Verdict::NotApplicable ? 1U : 0U;
    }
    std::size_t const pending =
        simulation.checks().size() - passed - failed - ignored;
    ImGui::TextColored(GREEN, "%zu passed", passed);
    ImGui::SameLine();
    ImGui::TextColored(failed > 0U ? RED : GREY, "%zu failed", failed);
    ImGui::SameLine();
    ImGui::TextColored(GREY, "%zu pending", pending);
    if (ignored > 0U)
    {
        ImGui::SameLine();
        ImGui::TextColored(GREY, "%zu not applicable", ignored);
    }
    ImGui::SameLine();
    ImGui::TextDisabled("   run: %s   contacts seen: %d",
                        robotik::toString(simulation.outcome()),
                        simulation.cell().maxContacts());
    ImGui::SameLine();
    helpMarker("An assertion is a condition judged at a moment. A failed one "
               "keeps its value, "
               "its bound and its time; it does not stop the run unless it "
               "says stop: true. "
               "Pending rows show the live value: green when the condition "
               "holds now.");

    // One row per assertion, in the order of the scenario file.
    ImGuiTableFlags const flags =
        ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV |
        ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY;
    if (beginTable("assertions", 6, flags))
    {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("Status", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn(
            "Assertion", ImGuiTableColumnFlags_WidthStretch, 2.0F);
        ImGui::TableSetupColumn("When", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn(
            "Value", ImGuiTableColumnFlags_WidthStretch, 0.7F);
        ImGui::TableSetupColumn(
            "Expected", ImGuiTableColumnFlags_WidthStretch, 0.7F);
        ImGui::TableSetupColumn("At", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableHeadersRow();
        for (robotik::Check const& check : simulation.checks())
        {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();

            // The verdict; while it is pending, what the condition says now.
            switch (check.verdict)
            {
                case robotik::Check::Verdict::Passed:
                    badge("PASS", GREEN);
                    break;
                case robotik::Check::Verdict::Failed:
                    badge("FAIL", RED);
                    ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1,
                                           IM_COL32(120, 30, 30, 70));
                    break;
                case robotik::Check::Verdict::Pending:
                    badge(check.holds ? "holds" : "wait",
                          check.holds ? GREEN : GREY);
                    break;
                case robotik::Check::Verdict::NotApplicable:
                    badge("N/A", GREY);
                    break;
            }
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(check.text.c_str());
            if (!check.detail.empty())
            {
                ImGui::SetItemTooltip("%s", check.detail.c_str());
            }
            ImGui::TableNextColumn();
            ImGui::TextDisabled("%s", robotik::toString(check.phase));
            ImGui::TableNextColumn();
            ImGui::Text("%.4g", check.value);
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(check.expected.c_str());
            ImGui::TableNextColumn();
            ImGui::Text("%.2f s", check.time.value());
        }
        endTable();
    }
}

// -----------------------------------------------------------------------------
void assertionsPanel(App& p_app, char const* p_key)
{
    std::string const title = panelTitle("Assertions", p_key);
    if (beginPanel(p_app, PanelKind::Assertions, title.c_str()))
    {
        assertionsView(p_app);
    }
    ImGui::End();
}
