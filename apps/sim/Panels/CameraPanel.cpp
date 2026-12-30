// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.
#include "UI/Ui.hpp"

#include <imgui_internal.h>

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

// -----------------------------------------------------------------------------
std::vector<robotik::Camera*> robotCameras(App& p_app)
{
    std::vector<robotik::Camera*> cameras;
    if (!p_app.simulation)
    {
        return cameras;
    }
    // The cameras of the robot shown, then those fixed to the cell (once:
    // without robot, the robot shown is the devices of the cell).
    std::vector<robotik::RobotRuntime*> carriers{ &shownRuntime(p_app) };
    if (robotik::RobotRuntime* const devices =
            &p_app.simulation->cell().getDevices();
        devices != carriers.front())
    {
        carriers.push_back(devices);
    }
    for (robotik::RobotRuntime* carrier : carriers)
    {
        robotik::SensorSet& sensors = carrier->getSensors();
        for (std::size_t i = 0; i < sensors.countDevices(); ++i)
        {
            if (auto* camera = dynamic_cast<robotik::Camera*>(&sensors[i]))
            {
                cameras.push_back(camera);
            }
        }
    }
    return cameras;
}

// -----------------------------------------------------------------------------
robotik::ResourceId cameraResource(App& p_app, robotik::Camera const& p_camera)
{
    if (!p_app.simulation)
    {
        return robotik::NO_RESOURCE;
    }
    robotik::RoboticCell& cell = p_app.simulation->cell();
    std::vector<robotik::RobotRuntime*> carriers;
    for (std::unique_ptr<robotik::RobotRuntime> const& robot : cell.runtimes())
    {
        carriers.push_back(robot.get());
    }
    carriers.push_back(&cell.getDevices());
    for (robotik::RobotRuntime* carrier : carriers)
    {
        robotik::SensorSet const& sensors = carrier->getSensors();
        for (std::size_t i = 0; i < sensors.countDevices(); ++i)
        {
            if (&sensors[i] == &p_camera)
            {
                return sensors.getResource(i);
            }
        }
    }
    return robotik::NO_RESOURCE;
}

//! The picture of camera @p_index: the frame the robot got, else what its
//! camera last drew; a null texture when there is none yet.
struct Picture
{
    compages::gpu::Texture const* texture = nullptr;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
};

// -----------------------------------------------------------------------------
//! The picture to show for camera @p_index.
static Picture
pictureOf(App& p_app, robotik::Camera const& p_camera, std::size_t p_index)
{
    Picture picture;
    if (!p_app.scene_view)
    {
        return picture;
    }
    if (p_app.camera_pictures.show(p_index, p_camera.getFrame(), p_app.ui.camera_depth))
    {
        ShownPicture const& shown = p_app.camera_pictures.get(p_index);
        picture = { &shown.color, shown.width, shown.height };
    }
    else if (auto const* source =
                 dynamic_cast<robotik::RenderedCamera const*>(p_camera.getSource());
             source != nullptr && source->getTarget().valid())
    {
        // What its own renderer last drew (the cameras of every robot and
        // of the cell share the view, so not an index there).
        RenderTarget const& drawn = source->getTarget();
        picture = { &drawn.color(), drawn.width(), drawn.height() };
    }
    return picture;
}

// -----------------------------------------------------------------------------
//! What a camera without a picture shows: a camera without a source is not
//! drawn, because the scenario does not ask for its pictures.
static char const* emptyText(robotik::Camera const& p_camera)
{
    return p_camera.getSource() == nullptr
               ? "Not drawn: the scenario reads no picture (perception: truth)."
               : "No frame yet: press Play or Step.";
}

//! Longest time the last boxes stay drawn while the detector finds none.
static constexpr double HOLD_DETECTIONS_S = 0.3;

// -----------------------------------------------------------------------------
//! The detections of the perception, over the picture of the first camera
//! drawn at @p_at with the width @p_width; a dark veil on a camera in fault.
static void
overlay(App& p_app, robotik::Camera const& p_camera, ImVec2 p_at, ImVec2 p_size)
{
    robotik::Simulation& simulation = *p_app.simulation;
    ImDrawList* draw = ImGui::GetWindowDrawList();
    if (!simulation.cell().getResources().isAvailable(
            cameraResource(p_app, p_camera)))
    {
        draw->AddRectFilled(p_at,
                            ImVec2(p_at.x + p_size.x, p_at.y + p_size.y),
                            IM_COL32(0, 0, 0, 160));
        return;
    }
    // Perception runs on every camera: draw what it found on the camera of
    // the last detections only.
    if (&p_camera != simulation.mission().getDiagnostics().detection_camera)
    {
        return;
    }
    float const zoom =
        p_size.x / static_cast<float>(p_camera.getIntrinsics().width);
    // A detector may skip images: keep the last boxes until it runs again,
    // a short while only, so a box does not stay where nobody is.
    UiState& ui = p_app.ui;
    std::vector<robotik::Detection> const& found =
        simulation.mission().perception().detections().items;
    double const now = simulation.time().value();
    if (!found.empty())
    {
        ui.held_detections = found;
        ui.held_at = now;
    }
    else if (now - ui.held_at > HOLD_DETECTIONS_S || now < ui.held_at)
    {
        ui.held_detections.clear();
    }
    for (robotik::Detection const& item : ui.held_detections)
    {
        ImVec2 const top(p_at.x + static_cast<float>(item.box[0]) * zoom,
                         p_at.y + static_cast<float>(item.box[1]) * zoom);
        ImVec2 const end(p_at.x + static_cast<float>(item.box[2] + 1) * zoom,
                         p_at.y + static_cast<float>(item.box[3] + 1) * zoom);
        draw->AddRect(top, end, IM_COL32(80, 255, 120, 255), 0.0F, 0, 2.0F);
        // A tracked person shows its belief name (person_3).
        std::string const name =
            item.id >= 0 ? item.label + "_" + std::to_string(item.id)
                         : item.label;
        draw->AddText(ImVec2(top.x, std::max(p_at.y, top.y - 16.0F)),
                      IM_COL32(80, 255, 120, 255),
                      name.c_str());
    }
}

// -----------------------------------------------------------------------------
//! One camera: a title line and its picture, fitted in @p_cell
//! without changing the aspect ratio. Fitting both sides keeps the panel
//! free of scrollbars, so the picture does not shake.
static void cameraCell(App& p_app,
                       robotik::Camera& p_camera,
                       std::size_t p_index,
                       ImVec2 p_cell)
{
    robotik::Simulation& simulation = *p_app.simulation;
    robotik::ResourceManager const& resources =
        std::as_const(simulation.cell()).getResources();
    robotik::ResourceId const resource = cameraResource(p_app, p_camera);
    bool const available = resources.isAvailable(resource);
    // Its resource name says whose it is: right.wrist_camera, cell.top.
    std::string const name = resource == robotik::NO_RESOURCE
                                 ? p_camera.getName()
                                 : resources.getName(resource);
    ImGui::TextUnformatted(name.c_str());
    ImGui::SameLine();
    ImGui::TextDisabled(
        "%ux%u  fov %.0f°  #%llu",
        p_camera.getIntrinsics().width,
        p_camera.getIntrinsics().height,
        p_camera.getIntrinsics().getFov().value() * 180.0 / std::numbers::pi,
        static_cast<unsigned long long>(p_camera.getFrame().sequence));
    if (!available)
    {
        ImGui::SameLine();
        badge("FAULT", RED);
    }
    if (!p_camera.getFrame().depth.isEmpty())
    {
        ImGui::SameLine();
        ImGui::PushID(static_cast<int>(p_index));
        ImGui::Checkbox("Depth", &p_app.ui.camera_depth);
        ImGui::SetItemTooltip(
            "Show what the camera measures of the distance: "
            "near is white, far is dark, no measure is black.");
        ImGui::PopID();
    }

    // The picture, or a frame that says why there is none.
    Picture const shown = pictureOf(p_app, p_camera, p_index);
    compages::gpu::Texture const* picture = shown.texture;
    std::uint32_t const picture_width = shown.width;
    std::uint32_t const picture_height = shown.height;
    float const room =
        std::max(p_cell.y - ImGui::GetFrameHeightWithSpacing(), 16.0F);
    if (picture == nullptr || picture_width == 0)
    {
        ImGui::Dummy(ImVec2(p_cell.x, room));
        ImVec2 const min = ImGui::GetItemRectMin();
        ImVec2 const max = ImGui::GetItemRectMax();
        ImGui::GetWindowDrawList()->AddRect(
            min, max, ImGui::GetColorU32(ImGuiCol_Border), 4.0F);
        char const* text = emptyText(p_camera);
        ImVec2 const size = ImGui::CalcTextSize(text);
        ImGui::GetWindowDrawList()->AddText(
            ImVec2((min.x + max.x - size.x) * 0.5F,
                   (min.y + max.y - size.y) * 0.5F),
            ImGui::GetColorU32(ImGuiCol_TextDisabled),
            text);
        return;
    }

    // As large as the cell allows, in its proportions, centered.
    float const aspect =
        static_cast<float>(picture_height) / static_cast<float>(picture_width);
    float const width = std::min(p_cell.x, room / aspect);
    ImVec2 const size(std::floor(width), std::floor(width * aspect));
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() +
                         std::max(0.0F, (p_cell.x - size.x) * 0.5F));
    ImVec2 const at = ImGui::GetCursorScreenPos();
    ImGui::Image(ImTextureRef(static_cast<ImTextureID>(picture->nativeId())),
                 size,
                 ImVec2(0.0F, 1.0F),
                 ImVec2(1.0F, 0.0F));

    // The detections, drawn over it.
    overlay(p_app, p_camera, at, size);
}

// -----------------------------------------------------------------------------
void camerasPanel(App& p_app, char const* p_key)
{
    std::string const title = panelTitle("Cameras", p_key);
    if (!beginPanel(p_app,
                    PanelKind::Cameras,
                    title.c_str(),
                    ImGuiWindowFlags_NoScrollbar |
                        ImGuiWindowFlags_NoScrollWithMouse))
    {
        ImGui::End();
        return;
    }
    cameraView(p_app);
    ImGui::End();
}

// -----------------------------------------------------------------------------
void cameraInset(App& p_app, ImVec2 p_view_at, ImVec2 p_view_size)
{
    std::vector<robotik::Camera*> const cameras = robotCameras(p_app);
    if (cameras.empty() || !p_app.scene_view)
    {
        return;
    }
    // A small scene (beside the graph in SimulatedMission) keeps all its room, and
    // the Cameras panel, when shown, already has the pictures.
    if (p_view_size.x < 560.0F)
    {
        return;
    }
    if (ImGuiWindow const* panel = ImGui::FindWindowByName("Cameras");
        p_app.ui.panels[static_cast<std::size_t>(PanelKind::Cameras)] &&
        panel != nullptr && panel->WasActive && !panel->Hidden)
    {
        return;
    }
    UiState& ui = p_app.ui;
    float const margin = 12.0F;
    ImVec2 const corner(p_view_at.x + p_view_size.x - margin,
                        p_view_at.y + p_view_size.y - margin);
    if (!ui.inset_camera)
    {
        char const* label = "Camera";
        ImVec2 const size(ImGui::CalcTextSize(label).x + 18.0F,
                          ImGui::GetFrameHeight());
        ImGui::SetCursorScreenPos(ImVec2(corner.x - size.x, corner.y - size.y));
        if (ImGui::Button(label, size))
        {
            ui.inset_camera = true;
        }
        ImGui::SetItemTooltip("Show a robot camera over the scene.");
        return;
    }
    ui.inset_index = std::min(ui.inset_index, cameras.size() - 1U);
    robotik::Camera const& camera = *cameras[ui.inset_index];
    Picture const picture = pictureOf(p_app, camera, ui.inset_index);
    float const aspect = picture.width > 0U
                             ? static_cast<float>(picture.height) /
                                   static_cast<float>(picture.width)
                             : 0.75F;
    float const width = std::clamp(p_view_size.x * 0.28F, 180.0F, 380.0F);
    float const head = ImGui::GetFrameHeight();
    ImVec2 const image(std::floor(width), std::floor(width * aspect));
    if (image.y + head + 2.0F * margin > p_view_size.y)
    {
        return;
    }
    ImVec2 const min(corner.x - image.x, corner.y - image.y - head);
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(ImVec2(min.x - 1.0F, min.y - 1.0F),
                        ImVec2(corner.x + 1.0F, corner.y + 1.0F),
                        ImGui::GetColorU32(ImGuiCol_WindowBg),
                        5.0F);
    draw->AddRect(ImVec2(min.x - 1.0F, min.y - 1.0F),
                  ImVec2(corner.x + 1.0F, corner.y + 1.0F),
                  ImGui::GetColorU32(ImGuiCol_Border),
                  5.0F);

    // Title line: name, previous and next camera, hide.
    ImGui::PushID("inset");
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(5.0F, 1.0F));
    ImGui::SetCursorScreenPos(ImVec2(min.x + 6.0F, min.y + 3.0F));
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(camera.getName().c_str());
    float const buttons = cameras.size() > 1U ? 4.0F : 2.0F;
    ImGui::SameLine();
    ImGui::SetCursorScreenPos(
        ImVec2(corner.x - buttons * (ImGui::GetFrameHeight() + 4.0F) - 2.0F,
               min.y + 3.0F));
    if (cameras.size() > 1U)
    {
        if (ImGui::SmallButton("<"))
        {
            ui.inset_index =
                (ui.inset_index + cameras.size() - 1U) % cameras.size();
        }
        ImGui::SetItemTooltip("Previous camera");
        ImGui::SameLine(0.0F, 4.0F);
        if (ImGui::SmallButton(">"))
        {
            ui.inset_index = (ui.inset_index + 1U) % cameras.size();
        }
        ImGui::SetItemTooltip("Next camera");
        ImGui::SameLine(0.0F, 4.0F);
    }
    if (iconButton("large",
                   Icon::Expand,
                   "Show the camera over the whole "
                   "work area (double click)"))
    {
        showPanel(p_app, PanelKind::Cameras);
        toggleMaximized(p_app, "Cameras");
    }
    ImGui::SameLine(0.0F, 4.0F);
    if (iconButton("hide", Icon::Close, "Hide the camera"))
    {
        ui.inset_camera = false;
    }
    ImGui::PopStyleVar();

    // The picture; the mouse on it does not move the 3D view. A double
    // click shows it large.
    ImVec2 const at(min.x, min.y + head);
    ImGui::SetCursorScreenPos(at);
    ImGui::InvisibleButton("picture", image);
    if (ImGui::IsItemHovered() &&
        ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
    {
        showPanel(p_app, PanelKind::Cameras);
        toggleMaximized(p_app, "Cameras");
    }
    if (picture.texture == nullptr || picture.width == 0U)
    {
        char const* text = emptyText(camera);
        ImVec2 const size = ImGui::CalcTextSize(text);
        draw->AddText(ImVec2(at.x + (image.x - size.x) * 0.5F,
                             at.y + (image.y - size.y) * 0.5F),
                      ImGui::GetColorU32(ImGuiCol_TextDisabled),
                      text);
    }
    else
    {
        draw->AddImage(
            ImTextureRef(static_cast<ImTextureID>(picture.texture->nativeId())),
            at,
            ImVec2(at.x + image.x, at.y + image.y),
            ImVec2(0.0F, 1.0F),
            ImVec2(1.0F, 0.0F));
        overlay(p_app, camera, at, image);
    }
    ImGui::PopID();
}

// -----------------------------------------------------------------------------
void cameraView(App& p_app)
{
    std::vector<robotik::Camera*> const cameras = robotCameras(p_app);
    if (cameras.empty() || !p_app.scene_view)
    {
        emptyState("The robot has no camera.");
        return;
    }
    // Every camera at once, in the grid that gives the largest pictures
    // (4:3 assumed, plus the title line of each).
    ImVec2 const room = ImGui::GetContentRegionAvail();
    float const gap = ImGui::GetStyle().ItemSpacing.x;
    float const title = ImGui::GetFrameHeightWithSpacing();
    std::size_t const count = cameras.size();
    std::size_t columns = 1U;
    float best = 0.0F;
    for (std::size_t c = 1U; c <= count; ++c)
    {
        std::size_t const rows = (count + c - 1U) / c;
        float const w =
            (room.x - gap * static_cast<float>(c - 1U)) / static_cast<float>(c);
        float const h = (room.y - gap * static_cast<float>(rows - 1U)) /
                            static_cast<float>(rows) -
                        title;
        float const width = std::min(w, h * 4.0F / 3.0F);
        if (width > best)
        {
            best = width;
            columns = c;
        }
    }
    std::size_t const rows = (count + columns - 1U) / columns;
    ImVec2 const cell(
        std::floor((room.x - gap * static_cast<float>(columns - 1U)) /
                   static_cast<float>(columns)),
        std::floor((room.y - gap * static_cast<float>(rows - 1U)) /
                   static_cast<float>(rows)));
    for (std::size_t i = 0; i < count; ++i)
    {
        if (i % columns != 0U)
        {
            ImGui::SameLine(0.0F, gap);
        }
        ImGui::PushID(static_cast<int>(i));
        if (ImGui::BeginChild("camera",
                              cell,
                              ImGuiChildFlags_None,
                              ImGuiWindowFlags_NoScrollbar |
                                  ImGuiWindowFlags_NoScrollWithMouse))
        {
            cameraCell(p_app, *cameras[i], i, ImGui::GetContentRegionAvail());
        }
        ImGui::EndChild();
        ImGui::PopID();
    }
}
