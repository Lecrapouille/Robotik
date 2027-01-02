---
name: robotik-simulator
description: >-
  Change the RobotIK simulator interface (apps/sim/, Dear ImGui): add or move a panel, a workspace layout, a Files tab, a status color, or work toward editing scenarios from the interface. Use for any change under apps/sim/.
---

# RobotIK simulator (ImGui host)

Use nouns for RobotIK C++ reads (`robot.joints()`, `robot.sensors()`,
`mission.cell()`). Do not introduce `getXxx()` aliases. Keep `setXxx`,
`isXxx`, `hasXxx`, `countXxx`, `findXxx` and `requireXxx`. Keep external
library names unchanged. See the naming rules in AGENTS.md.

## Check the required information

Before making changes, check that the request and the available project sources
provide all information needed for the task. Read the relevant files first.
If required information is still missing or ambiguous, ask the user precise
questions and wait for their answers before making changes that depend on them.
Do not replace missing information with assumptions. Work that does not depend
on those answers can continue.

`apps/sim/` is a host, not the library: it reads `robotik::Simulation`, it
never adds robot logic. Everything must also work headless, so a feature the
operator needs in a run (faults, metrics, verdicts) belongs in the core or in
scenario YAML, and the simulator only shows or triggers it.

## Map

Folders of `apps/sim/`: `Panels/`, `Views/` (drawings a panel shows), `Workspace/`,
`Display/` (window, pictures), `UI/` (widgets, colors), `web/`, `tests/`. An include
starts at `apps/sim/` (`"UI/Ui.hpp"`); same folder: the name alone.

| File | Holds |
|------|-------|
| App.hpp / App.cpp | `App` (load, reset, step loop, Manual mode), `UiState` (all panel state), `FileTab` |
| Workspace/Workspace.cpp | `PANELS` (every editor), the 4 workspaces (`defaultPanels`, `layout`, `dockRest`), `beginPanel`/`beginEditor` (expand icon in the corner), expand/restore, menu bar, tab alerts (red), run bar, status bar (links), shortcuts |
| UI/Ui.hpp | declaration of every panel and shared widget; read it first |
| UI/Widgets.cpp | `badge`, `helpMarker`, `emptyState`, `beginTable`, `textView`, `rangeBar`, `iconButton` / `drawIconBox` (Expand, Restore, Close drawn with lines: no icon font) |
| Panels/ScenePanel.cpp | 3D scene and Execution graph editors, live 3D inset while another editor is expanded, 3D view, click to select (`Scene::pick`), boxes of the selected object (truth, belief), run frame color (`runColor`), emergency stop (`toggleEmergency`) |
| Panels/PackagePanels.cpp / Panels/OverviewPanels.cpp | Plugin workspace: Plugin, Files (tabs), View, Assets, Assertions |
| Panels/RobotPanel.cpp / Panels/TeachPanel.cpp | Joints (+ plots), Teach Pendant |
| Panels/MissionPanels.cpp / Panels/PlannerPanel.cpp | Resources (one table: holders, needs, faults, inject), Planner (goal, Beliefs/History tabs, execution preview) |
| Panels/InspectorPanel.cpp | Inspector (skill, resource, robot, object, overview), each view: `header` (kind, Pin, Overview, name, state), one `sentence` of what it does now, a `beginFacts` table; `selectItem` / `isSelected` / `itemLink` / `showInspector` |
| Display/UiScreenshot.cpp | `--screenshot-ui`: PNG of the whole window (check a change without a person: `--at`, `--workspace`, `--select`) |
| Panels/EventsPanel.cpp | Events: the run as dated lines (skill phases, faults, plans and steps, tree failures, verdicts), filters, repeated lines merged; built each frame from the trace, the checks and `TimelineMemory` (steps of the plan recorded by `sampleTimeline`) |
| Views/GraphView.cpp | Execution graph: plan steps (or tree nodes) with their skills, as a folding list colored by state (priority, resources, why, Request/Cancel; default; replaces the old Skills panel) or as boxes and arrows (priority and resources after each skill) |
| Panels/TimelinePanel.cpp | Timeline (time window, zoom, rows by robot, resource rows); `sampleTimeline` records faults and tree failures every frame |
| Panels/AutonomyPanels.cpp / Panels/CameraPanel.cpp | World model (objects + symbolic beliefs), Perception, Cameras, the camera inset of the scene (`cameraInset`) |
| UI/PluginUi.cpp | Tutorials and Demos menus, plugin menus and panels (`RobotIKCanvas`) |

## Rules

- A panel is a free function `void xxxPanel(App&)` declared in `Ui.hpp`; its
  content without the window is `xxxView(App&)` when another panel reuses
  it (e.g. `plannerView` in ScenarioLogic and in the Plugin View panel), or when
  it can fill the main area or the work area (`ViewKind`: `drawView`,
  `mainPanel` and its selector, `toggleMaximized`, `maximizedWindow`). Such
  a panel draws `viewNote` instead of its view when `viewElsewhere` says it
  is shown elsewhere, and sets `UiState::hovered_view` when hovered. A new
  view: add it to `ViewKind`, `drawView`, `viewName` and `MAIN_VIEWS`.
- Panel state lives in `UiState` (App.hpp), never in a `static` that outlives
  a scenario load. Reset it in `App::load` (and `App::reset` if it depends
  on the run).
- A new or renamed panel: add it to `PanelKind` and `PANELS`, dock it in
  `layout()` (or let `dockRest` place it), and **bump `LAYOUT_VERSION`** so
  saved layouts are rebuilt. A workspace `anchor` must name an existing
  window.
- Each workspace has its own shape (Robot: small scene and Joints above,
  Joint plots along the whole width below; Mission: Execution graph and optional Planner tabs in the middle; Autonomy:
  scene and Cameras the same size, World model and Perception below). No
  workspace opens the Inspector by default (`itemLink` opens it). Do not give
  two workspaces the same layout; open a panel from Windows instead. Its
  default editors are in `defaultPanels`, the tab shown in front of each
  group is named with `front()` in `layout()`.
- Switching workspace never resets: `switchWorkspace` keeps the editors
  and dock layout of the one left (`workspace_panels`, `workspace_layouts`)
  and is applied between frames (`pending_workspace`). Only clicking the
  current workspace or Layout > Restore brings the defaults back.
- Window actions are not rows of buttons: expand/restore is the icon that
  `beginEditor` puts in the top-right corner (keep that corner free), close
  is the tab cross. Use `iconButton` for small actions over a view.
- One selection for every panel (`UiState::selection`: robot, skill,
  resource or object, by name). A panel that names one of them draws it with
  `itemLink` so a click shows it in the Inspector. Selecting never acts.
- Check a visual change with `--screenshot-ui x.png --at <s>` (and
  `--select`), then read the PNG; do not capture the desktop.
- Status colors only from `Colors.hpp`: GREY idle, ORANGE running/held,
  GREEN success, RED failure/fault, BLUE info/paused/shared.
- Never write the truth into what skills see; panels may read the truth
  (`SimulatedCell::requirePose`) to compare with beliefs.
- Manual mode (`App::teach.manual`): the scenario logic is suspended and the robot
  steps even when paused. Any manual command calls `takeArm(App&)` first.
- The simulator knows no demo: no object id, tool kind or joint name of a
  plugin in a panel (see "Core stays agnostic" in robotik-plugin). A panel
  for one demo is a plugin panel (`addPanel`).
- Update doc/tutorials/01-getting-started.md (workspace table) when a panel changes.

## Real time

The window is not real time, but it must not slow or change a run: it
reads after `Simulation::step`, never inside it. A panel that needs a
value at every frame keeps a handle (`JointId`, `LinkRef`, device pointer)
found when the scenario opens, not a name searched each frame. Never add
to the core a hook that the simulator calls inside the step (the removed
`SceneHooks` was one): put the drawing in `Simulation/Scene/`
(`RobotScene::followRobot`, `publishReadings`), after the robots moved.
Rules of the cycle: robotik-plugin skill, "Real-time design".

## Toward a scenario editor (planned, not built)

Goal: create and edit worlds and scenarios from the interface. Keep these
hooks when you touch the Files panel or the views:

1. **Model**: edit `robotik::ScenarioSource` (Scenario.hpp): it already
   keeps the scenario and world as editable `ConfigNode` trees and has
   `override("world.entities.<id>.<key>", value)`. Missing: a YAML writer
   for `ConfigNode` (rapidyaml can emit) that keeps comments where possible.
2. **Validate** without running: `Scenario::read(source, assets)` throws with
   a message; show it in the Plugin tab alert (`alertOf` in Workspace.cpp).
3. **Views become forms**: World view (entity tree) → add/remove entity, pose
   gizmo in the 3D view; Scenario view → assertions, faults (reuse the
   Resources fault form), controller (tree file or planner goal).
4. **Files stay text**: `textView` is read-only today; an editable text tab
   must re-validate on save and reload with `requestScenario`.
5. **Package rules still apply**: a new scenario must be added to
   `plugin.yaml` `scenarios.entries` and use package-relative paths
   (PackagePath.hpp), with the role suffix (`*.scenario.yaml`,
   `*.world.yaml`, see robotik-scenario).
6. **LLM**: the Planner view keeps the goal on top: a sentence → PDDL goal
   step goes there, before the planner.

## C++ comments and headers

Use `//!` for Doxygen comments and `//!<` for trailing member comments.
Keep ordinary comments and separator banners as `//`.
Frame each `//! @file` comment block with `// ` followed by 76 asterisks,
immediately before and after the block.
Leave one blank line between the closing banner and `#pragma once`.

## C++ function separators

In `.cpp` files, put `// ` followed by 77 dashes before each named function
or method definition, above its attached comments. Keep lambdas unchanged.
After editing C++ sources, run the [separator script](../../../tests/scripts/add_cpp_separators.py)
on the files you changed, from the repository root:

```bash
python3 tests/scripts/add_cpp_separators.py path/to/file.cpp
python3 tests/scripts/add_cpp_separators.py --check path/to/file.cpp
```

Requires Python 3 and Universal Ctags with JSON support (`universal-ctags`
on Debian). Directory arguments recurse, excluding `external/` and `build/`.
The script keeps existing separators and can run again without adding duplicates.
Review macro-generated definitions manually.
