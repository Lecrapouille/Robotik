// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "SimFrame.hpp"
#include "SimulatorDisplay.hpp"
#include "CameraPictures.hpp"
#include "RobotIK/Viewer/RenderedScene.hpp"

#include "Compages/Renderer/Render/RenderTarget.hpp"

//! A picture the Scene draws into (colour, depth): the 3D view, a preview.
using RenderTarget = compages::renderer::RenderTarget;

#include "RobotIK/Hal/Pacer.hpp"
#include "RobotIK/Simulation/Package/ExternalRuns.hpp"
#include "RobotIK/Simulation/Package/ExternalSession.hpp"
#include "RobotIK/Simulation/Package/Plugin/PluginSession.hpp"
#include "RobotIK/Simulation/Scenario/Experiment.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Robot/TeachPendant.hpp"
#include "RobotIK/Robot/TrajectoryPlayer.hpp"

#include "Compages/Renderer/Scene/Scene.hpp"
#include "Compages/World/World.hpp"

#ifdef ROBOTIK_HAS_HOST
#include "ExternalServer.hpp"
#endif

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

// ****************************************************************************
//! A preset arranges the same editors for one task. The current layout
//! and each editor's visibility are saved in simulator.ini.
// ****************************************************************************
enum class Workspace : std::uint8_t
{
    Plugin, //!< What is loaded: package, scenarios, world, assertions, files.
    Robot,  //!< Joints, limits, plots, teach pendant, cameras.
    SimulatedMission, //!< Execution, planning, timeline, resources.
    Autonomy,         //!< Beliefs against truth, perception.
};

inline constexpr std::size_t WORKSPACE_COUNT = 4U;

//! The frame whose path View > Tool path draws: the tool flange of the
//! URDF convention of industrial arms. A robot without it draws no path.
inline constexpr char const* TOOL_PATH_FRAME = "tool0";

// ****************************************************************************
//! Optional windows, available in every simulation workspace.
// ****************************************************************************
enum class PanelKind : std::uint8_t
{
    Scene,
    Graph,
    Plugin,
    Files,
    PackageView,
    Assets,
    Inspector,
    Joints,
    Plots,
    Teach,
    Cameras,
    Assertions,
    Timeline,
    Events,
    Resources,
    Planner,
    Beliefs,
    Perception,
    Flowshop,
    Conversation,
    Count
};

inline constexpr std::size_t PANEL_COUNT =
    static_cast<std::size_t>(PanelKind::Count);
using PanelVisibility = std::array<bool, PANEL_COUNT>;
//! Initial windows of a workspace; the operator may close and reopen each one.
PanelVisibility defaultPanels(Workspace p_workspace);

// ****************************************************************************
//! Recent joint states, for the plots. A ring buffer per series.
// ****************************************************************************
struct JointHistory
{
    static constexpr std::size_t CAPACITY = 3000U;

    std::vector<float> time;
    std::vector<std::vector<float>> position;
    std::vector<std::vector<float>> velocity;
    std::vector<std::vector<float>> acceleration;
    std::vector<std::vector<float>> effort;
    //! Change of the acceleration per second, from two samples.
    std::vector<std::vector<float>> jerk;
    //! What the joint loop was asked: the reference of a position or track
    //! command, the speed of a velocity command, else the measure (no error).
    std::vector<std::vector<float>> reference_position;
    std::vector<std::vector<float>> reference_velocity;
    std::vector<std::vector<float>> reference_acceleration;
    //! Index of the oldest sample once the buffer is full.
    std::size_t head = 0;
    std::size_t count = 0;

    void clear();
    void record(robotik::Robot const& p_robot, robotik::Seconds p_time);
    //! Index of the latest sample, or CAPACITY when empty.
    [[nodiscard]] std::size_t latest() const;
    //! Writes the samples, oldest first, in SI units, one column per joint
    //! and quantity. @return An error message, empty on success.
    [[nodiscard]] std::string saveCsv(robotik::JointSet const& p_joints,
                                      std::filesystem::path const& p_path) const;
};

// ****************************************************************************
//! A file or a folder of the loaded package (Package panel).
// ****************************************************************************
struct PackageEntry
{
    std::string name;
    std::filesystem::path path;
    std::uintmax_t size = 0;
    bool folder = false;
    std::vector<PackageEntry> children;
};

// ****************************************************************************
//! Tabs of the Files panel: one per kind of file.
// ****************************************************************************
enum class FileTab : std::uint8_t
{
    Scenario,
    World,
    Tree,
    //! A GRAFCET (x.grafcet.json), the controller of the scenario or one
    //! chosen in Files.
    Grafcet,
    //! The texts of the PDDL planner: domain, problem, output, tree; or a
    //! domain chosen in Files.
    Planner,
    Experiment,
    //! A file of an asset pack clicked in Assets: a model, a picture, a text.
    Asset,
    //! Another package file, such as plugin.yaml or a robot model.
    Other,
};

inline constexpr std::size_t FILE_TAB_COUNT = 8U;

// ****************************************************************************
//! A file shown read-only in the Files panel.
// ****************************************************************************
struct ShownFile
{
    std::filesystem::path path;
    std::string text;
};

// ****************************************************************************
//! Show one model, such as URDF, STL or glTF, in the Files asset tab. Give it a
//! separate world, scene and mouse-controlled camera.
// ****************************************************************************
struct ModelView
{
    std::unique_ptr<compages::world::World> world;
    std::unique_ptr<compages::renderer::Scene> scene;
    compages::world::Entity camera;
    RenderTarget target;
    ViewArea area;
    //! The main loop rendered the model at the size of @c target; until
    //! then the tab shows the background, not an empty texture.
    bool rendered = false;
};

// ****************************************************************************
//! A file of an asset pack shown in the Asset tab of Files: a model in 3D,
//! a picture, or its text.
// ****************************************************************************
struct AssetPreview
{
    std::filesystem::path path;
    std::string text;
    compages::gpu::Texture image;
    //! Set for a model; null for any other file.
    std::unique_ptr<ModelView> model;
    //! A model shows its text instead of the 3D view.
    bool show_text = false;
    //! Why the image could not be read; empty when it was.
    std::string error;
    //! File clicked in Assets, opened at the start of the next frame: the
    //! textures of the file shown may still be drawn in this one.
    std::filesystem::path pending;
    //! The tab was drawn this frame: only then the main loop renders the
    //! model. Cleared before the panels are drawn.
    bool visible = false;
};

// ****************************************************************************
//! A fault injected by hand in the Resources panel.
// ****************************************************************************
struct ManualFault
{
    std::string resource;
    //! Simulation time of the injection.
    double since = 0.0;
    //! Simulation time of the automatic restore; 0: none.
    double until = 0.0;
};

// ****************************************************************************
//! A resource seen in fault, sampled once a frame for the Timeline.
// ****************************************************************************
struct FaultSpan
{
    robotik::ResourceId resource = robotik::NO_RESOURCE;
    double start = 0.0;
    double end = 0.0;
    //! Still in fault at the last sample.
    bool open = true;
};

// ****************************************************************************
//! A composite or decorator of the behavior tree that failed, kept with the
//! time it was first seen so its mark stays put on the Timeline.
// ****************************************************************************
struct TreeFailure
{
    std::string label;
    double time = 0.0;
};

//! No phase selected on the Timeline.
inline constexpr std::size_t NO_PHASE = static_cast<std::size_t>(-1);

// ****************************************************************************
//! How the operator looks at the Timeline. Kept across scenario loads.
// ****************************************************************************
struct TimelineView
{
    //! The window of time ends at the present and moves with it.
    bool follow = true;
    //! The window shows the whole run (from 0 to now).
    bool whole_run = false;
    //! Width of the window of time, in simulated seconds.
    double window_s = 5.0;
    //! Left edge of the window when it neither follows nor shows the run.
    double start_s = 0.0;
    //! Hide the skills never requested.
    bool active_only = true;
    //! Show one row per resource.
    bool resources_open = false;
    //! Robots whose rows are folded into their header.
    std::vector<std::string> folded;
};

// ****************************************************************************
//! A step of the plan that ended (done, skipped or failed), seen at its
//! time: the executor keeps the state of the steps, not when they ended.
// ****************************************************************************
struct StepMark
{
    double time = 0.0;
    //! Plan it belongs to (1 for the first), step number in it (from 1).
    std::size_t plan = 0;
    std::size_t step = 0;
    //! The action, e.g. "(pick left a)".
    std::string action;
    bool skipped = false;
    bool failed = false;
};

// ****************************************************************************
//! What the Timeline remembers of the run. Cleared on load and replay.
// ****************************************************************************
struct TimelineMemory
{
    //! Phase of SkillScheduler::trace clicked, or NO_PHASE.
    std::size_t selected = NO_PHASE;
    std::vector<FaultSpan> faults;
    std::vector<TreeFailure> tree_failures;
    //! Tree the failures belong to.
    void const* tree = nullptr;
    //! Steps of the plans that ended, the plans seen, and the last status
    //! seen of each step of the current plan.
    std::vector<StepMark> steps;
    std::size_t plans = 0;
    std::vector<int> step_seen;
    //! Simulated time of the last sample; a smaller time is a replay.
    double sampled = -1.0;
};

// ****************************************************************************
//! What the operator looks at: a robot, a skill, a resource or an object of
//! the beliefs, by name (the
//! names stay valid across a replay). Every panel may set it; the Inspector
//! shows it and the Timeline highlights it. Choosing never commands the
//! robot.
// ****************************************************************************
enum class SelectionKind : std::uint8_t
{
    None,
    Robot,
    Skill,
    Resource,
    Object,
};

struct Selection
{
    SelectionKind kind = SelectionKind::None;
    //! Robot id, skill, resource or object name.
    std::string name;
};

// ****************************************************************************
//! Filters of the Events panel. Kept across scenario loads.
// ****************************************************************************
struct EventsView
{
    bool skills = true;
    bool resources = true;
    bool plan = true;
    bool verdicts = true;
    //! Failures, faults, refused skills, failed assertions only.
    bool problems_only = false;
    //! Lines that hold this text, whatever the case.
    std::array<char, 64> filter{};
    //! The list shows the last lines as they come.
    bool follow = true;
};

// ****************************************************************************
//! Operator interface state, kept across scenario loads.
// ****************************************************************************
struct UiState
{
    Workspace workspace = Workspace::SimulatedMission;
    //! Rebuild the dock layout of the current workspace.
    bool reset_layout = false;
    //! One visibility and identity per editor, shared by all layout presets.
    PanelVisibility panels = defaultPanels(Workspace::SimulatedMission);
    bool layout_checked = false;
    //! Workspace to show from the next frame (a click mid-frame).
    std::optional<Workspace> pending_workspace;
    //! What each workspace had when it was left: its open editors (saved in
    //! simulator.ini) and its dock layout (ini text, this session only).
    //! Empty: the workspace was never left, its defaults apply.
    std::array<std::optional<PanelVisibility>, WORKSPACE_COUNT>
        workspace_panels;
    std::array<std::string, WORKSPACE_COUNT> workspace_layouts;
    //! Layout version read from simulator.ini (see LAYOUT_VERSION).
    unsigned settings_version = 0;
    //! Tabs a new layout shows in front, and for how many frames already.
    std::vector<std::string> front_tabs;
    int front_frames = 0;
    //! Extra plugin editors use the same opening and closing rules.
    std::map<std::string, bool> plugin_panels;
    //! Dock the plugin panels in the current workspace, then focus them.
    bool place_plugin_panels = false;
    bool focus_plugin_panel = false;
    bool show_shortcuts = false;
    bool show_open = false;
    //! Draw the path of the tool frame of each robot (View menu).
    bool tool_path = false;
    //! Scenario to load at the start of the next frame.
    std::filesystem::path pending_scenario;
    //! The scenario shown loads again at the start of the next frame (a
    //! language model chosen in the Conversation panel).
    bool pending_reload = false;
    std::string open_path;
    //! Package panel: the files of the package, read once per package.
    std::filesystem::path package_root;
    PackageEntry package_tree;
    //! Files panel: a file shown in a tab instead of the loaded one (empty
    //! path: the loaded one). Scenario, World and Tree are reset when
    //! another scenario is loaded.
    std::array<ShownFile, FILE_TAB_COUNT> shown_files;
    std::filesystem::path shown_for;
    //! Tab to bring to the front on the next frame.
    std::optional<FileTab> select_tab;
    //! Experiment panel: the experiment chosen in Files, read once.
    std::filesystem::path experiment_root;
    std::filesystem::path experiment_path;
    std::optional<robotik::Experiment> experiment;
    std::string experiment_error;
    //! The panel beside Files shows one view: Scenario, World, Tree,
    //! Planner or Experiment. It follows the tab chosen in Files.
    FileTab view = FileTab::Scenario;
    std::optional<FileTab> active_tab;
    //! Assets panel: text filter, and only the packs of the running scenario.
    std::array<char, 64> asset_filter{};
    bool assets_in_use = false;
    //! Asset tab of Files, and the files of each pack opened in the
    //! Assets panel (pack folder to paths relative to it), read once.
    AssetPreview asset_preview;
    std::map<std::filesystem::path, std::vector<std::filesystem::path>>
        pack_files;
    //! Planner: plan whose texts are shown (-1: the last one), result of
    //! Save PDDL, and the beliefs filter.
    int planner_record = -1;
    std::string planner_saved;
    bool beliefs_only_true = false;
    //! Resources panel: resources ticked for the next fault, its duration
    //! and the faults injected by hand.
    std::vector<bool> fault_pick;
    float fault_duration = 0.0F;
    std::vector<ManualFault> manual_faults;
    //! The item chosen in any panel, and the one the Inspector keeps
    //! (kind None: the Inspector follows the selection).
    Selection selection;
    //! Id of the robot that the Joints, Teach Pendant and Cameras panels
    //! show. Set at load to the first robot of the world file; with
    //! several robots, the operator chooses it in the Joints panel.
    std::string robot;
    Selection pinned;
    //! Windows to bring to the front once the panels are drawn (a click
    //! in the status bar, a new layout), in this order.
    std::vector<std::string> focus_windows;
    //! Timeline: the view chosen and what it recorded of the run.
    TimelineView timeline;
    TimelineMemory timeline_memory;
    //! Expansion is applied between frames; the original layout is restored
    //! before normal saving, including when the application exits expanded.
    std::string maximized_window;
    std::optional<std::string> pending_maximized;
    std::string saved_layout;
    char const* settings_filename = nullptr;
    std::string focused_window;
    //! Expand/restore buttons of the editors drawn this frame (window,
    //! box, state); drawn over their content, then emptied.
    struct Corner
    {
        std::string window;
        float x = 0.0F;
        float y = 0.0F;
        float size = 0.0F;
        bool expanded = false;
        bool hovered = false;
    };
    std::vector<Corner> corners;
    //! Events: the filters.
    EventsView events;
    //! Execution graph: the tree instead of the plan, a list (default)
    //! instead of boxes and arrows.
    bool graph_tree = false;
    bool graph_list = true;
    //! Viewers of the graphs of a GRAFCET controller (pan and zoom), made
    //! by @c grafcetView; opaque here so that only GrafcetView.cpp sees
    //! TimedPetriNetEditor. Dropped at each scenario load.
    std::shared_ptr<struct GrafcetViews> grafcet_views;
    //! Package details: the graphs of a GRAFCET file drawn by Display when
    //! it is not the controller of the loaded scenario.
    std::shared_ptr<struct GrafcetFileView> grafcet_file;
    //! Flowshop panel: the last measure of the chronometer and the copy of
    //! the scenario that runs for an estimate; opaque here so that only
    //! FlowshopView.cpp sees TimedPetriNetEditor. Dropped at each load.
    std::shared_ptr<struct FlowshopState> flowshop;
    //! Conversation: the person the operator speaks for, and the words
    //! being typed.
    std::string chat_actor;
    std::string chat_text;
    //! Execution graph: the selection it last brought into sight.
    std::string graph_seen;
    //! Scene: a robot camera over its corner, and which one.
    bool inset_scene = true;
    bool inset_camera = true;
    std::size_t inset_index = 0;
    //! Cameras: show the depth of a depth camera instead of its colours.
    bool camera_depth = false;
    //! Keep the latest detection boxes visible between detector updates. A
    //! detector can run at 10 Hz while its camera runs at 30 Hz. Also keep the
    //! detection time. This prevents boxes from blinking between images.
    std::vector<robotik::Detection> held_detections;
    double held_at = -1.0;
    //! Joints drawn in the plots.
    std::vector<bool> plotted;
    //! Joint controls start with position only; other columns stay optional.
    bool joint_details = false;
    //! One quantity at a time (PlotQuantity in RobotPanel.cpp); the last
    //! one shows six plots together.
    int plot_quantity = 0;
    //! Draw the reference of the joint loop as a faded line.
    bool plot_reference = true;
    //! Result of the last CSV export, shown next to its button.
    std::string plot_saved;
    float plot_window_s = 10.0F;
    //! Simulated seconds per real second, smoothed.
    float realtime_factor = 0.0F;
};

struct TeachWatch
{
    bool manual = false;
    bool loop = false;
    float joint_step = 0.05F;
    float linear_step = 0.01F;
    float angular_step = 0.05F;
    float duration = 2.0F;
    std::string label;
    robotik::TeachPendant pendant;
    //! Replays the waypoints of the pendant.
    robotik::TrajectoryPlayer player;
    //! File written by the Save button of the Teach Pendant panel.
    std::string save_path = "taught.trajectory.yaml";
    //! What the last save did.
    std::string save_status;
    std::vector<compages::world::Entity> markers;
    std::uint32_t marker_serial = 0;
    //! X, Y, Z arrows on the frame the pendant moves (Robot workspace).
    bool show_axes = true;
    bool axes_made = false;
    std::array<compages::world::Entity, 3> axes{};
};

struct App
{
    std::filesystem::path scenario_path;
    std::string scenario_title;
    std::string scenario_text;
    std::filesystem::path world_path;
    std::string world_text;
    std::string tree_text;
    //! Text of the GRAFCET of the loaded scenario, or empty.
    std::string grafcet_text;
    std::string error;
    //! The loaded package advances time inside its own update.
    bool owns_clock = false;
    //! --external: the TCP port on which another simulator plays the
    //! scenario (0: one the system chooses); none: the simulator plays it.
    std::optional<unsigned short> external_port;
    //! --exit-with-client: close the window when the other simulator ends
    //! its session; otherwise the window stays, with the verdict.
    bool exit_with_client = false;
    //! Print the time of the run at each simulated second (--progress): a
    //! check of the web page sees that it goes on.
    bool progress = false;
    //! Last second printed by @ref progress.
    int progress_second = 0;
    //! The other simulator ended its session (quit, or left); a new client
    //! clears it.
    bool client_left = false;
    //! The other simulator asked for the run of the scenario (method next):
    //! the next @c next answers that none is left. A new session clears it.
    bool run_announced = false;
    //! The end-of-run window was dismissed; a new run shows it again.
    bool end_notice_dismissed = false;
    //! Close the window at the next frame.
    bool close_requested = false;
#ifdef ROBOTIK_HAS_HOST
    //! The socket of the other simulator, open for the whole program.
    std::unique_ptr<robotik::ExternalServer> external_server;
#endif

    robotik::PluginSession plugins;

    std::unique_ptr<compages::world::World> world;
    //! The 3D view of the simulation; it owns the Compages scene.
    std::unique_ptr<robotik::RenderedScene> scene_view;
    //! The scene of @ref scene_view; null before the first load.
    compages::renderer::Scene* scene = nullptr;
    //! The pictures of the robot cameras shown by the panels.
    CameraPictures camera_pictures;
    std::unique_ptr<robotik::Simulation> simulation;
    //! Plays the messages of the other simulator on @ref simulation; null
    //! without --external. Declared after it: it goes first.
    std::unique_ptr<robotik::ExternalSession> external_session;
    TeachWatch teach;
    UiState ui;
    JointHistory history;
    compages::world::Entity view_camera;

    RenderTarget view;
    bool view_hovered = false;
    //! Top-left corner and size of the 3D view on the screen (ImGui pixels):
    //! the camera rig turns the mouse into a point of the ground.
    float view_x = 0.0F;
    float view_y = 0.0F;
    float view_w = 1.0F;
    float view_h = 1.0F;

    bool playing = false;
    //! --screenshot: the PNG to save of the 3D view, then quit; empty: none.
    std::filesystem::path screenshot;
    //! --screenshot-ui: the PNG to save of the whole window, then quit.
    std::filesystem::path screenshot_ui;
    //! --screenshot: simulated seconds to play before the picture.
    double screenshot_at = 3.0;
    bool step_once = false;
    //! Speed of the run while playing: simulated seconds per wall second.
    float speed = 1.0F;

    //! @return The pace of the run while playing: real time, times
    //!   @ref speed.
    [[nodiscard]] robotik::Pacer pace() const
    {
        return { robotik::Pacer::Mode::RealTime, static_cast<double>(speed) };
    }
    std::uint64_t seed = 0;
    //! When set, replaces the tool read from the world file on the robot
    //! @c tool_override_robot.
    bool tool_override = false;
    std::string tool_override_name;
    std::string tool_override_robot;
    //! The language model of every dialog, chosen in the Model list of the Conversation panel or with
    //! --llm (a name of robotik::findLlmFiles); empty: the model of each
    //! scenario. Kept from one scenario to the next.
    std::string llm;

    //! Stops the plugin before the simulation it listens to is freed.
    ~App();

    //! Loads @c scenario_path again from its files: a new world, view and
    //! simulation. On failure, @c error says why and there is no simulation.
    //! @param p_keep_tool Keep the tool chosen in the Teach Pendant panel.
    void load(bool p_keep_tool = false);
    //! Replays the run with another seed, and plays it.
    void reset(std::uint64_t p_seed);
    //! Advances the run by the wall time of a frame, at the pace chosen.
    void advance(robotik::Seconds p_elapsed);

private:

    //! Prints the seconds that went by (@ref progress), and the verdict once
    //! at the end of the run.
    //! @return True when the run ended since the last call.
    bool reportProgress();

    void step(robotik::Seconds p_elapsed);
    //! One step of SIMULATOR_DT_S: the teach pendant, the simulation, the
    //! plugin and the plots.
    void stepFixed();
    //! Stops the plugin, frees the simulation, then the plugin library.
    void closeSimulation();
    //! Forgets the run: plots, faults by hand, timeline, lag, report.
    void forgetRun();
    //! Forgets the scenario: its texts, the run, the selection, the teach
    //! pendant and, unless kept, the tool chosen by hand.
    void forgetScenario(bool p_keep_tool);
#ifdef ROBOTIK_HAS_HOST
    //! Answers a request "runs" or "next" of the other simulator.
    //! @return The answer (empty for a notification), or nothing when the
    //!   session must handle the line.
    std::optional<std::string> answerRunRequest(std::string const& p_line);
#endif
    //! With --external: opens the port and the session of the loaded
    //! scenario, or says why it cannot.
    void connectExternal();
    //! Plays the messages the other simulator sent since the last frame.
    void stepExternal();
    //! A new session on the loaded simulation: its steps move the plugin
    //! and the joint history too.
    void openExternalSession();

    robotik::Seconds m_lag{ 0.0 };
    bool m_reported = false;
};

void drawPanels(App& p_app);
