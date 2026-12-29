# 🖥 sim: the simulator

[⏫ The programs](../README.md)

`robotik-sim` shows a run while it happens: where the robot is, what it believes, what it plans and why it waits. It is a client of the libraries. Everything it shows also exists without a window, so a run of the CI is the run that you see here.

![UML package diagram of apps/sim: main and MainLoop use Display, step App and draw the Workspace; Workspace places the Panels; Panels show the Views; both use the widgets of UI, over Dear ImGui.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../doc/README.md#-read-the-diagrams).

## 📄 Folders

| Folder | What it holds |
|--------|---------------|
| this folder | `main` (the command line), `MainLoop` (one turn: events, step, drawing), `App` (the run, and `UiState`: the state of every panel) |
| `Panels/` | one file per panel or group of panels: scene, robot, planner, timeline, inspector, conversation… |
| `Views/` | the drawings that a panel shows: the execution graph, a GRAFCET, the event graph of a cell |
| `Workspace/` | the menus, the run bar, the four workspaces and the place of each panel |
| `Display/` | the window, the pictures of the robot cameras, `--screenshot-ui` |
| `UI/` | the shared widgets, the colors, the text editor, the panels of the plugins; `Ui.hpp` names every panel |
| `web/` | the page around the web version |
| `tests/` | the panels without a window (`robotik-sim-tests`) |

## ➕ Add a panel

1. Write `void myPanel(App&)` in `Panels/MyPanel.cpp`, and declare it in `UI/Ui.hpp`.
2. Add it to `PanelKind` and to the table `PANELS` of `Workspace/Workspace.cpp`.
3. Increase `LAYOUT_VERSION` in the same file: the saved layouts are then built again.

Keep the state of the panel in `UiState`, not in a `static` variable: a new scenario must start clean.

## 🔗 See also

- [Getting started](../../doc/tutorials/01-getting-started.md): the panels, for a user
- [Hosts and plugins](../../doc/architecture/12-hosts-and-plugins.md)
- [src/viewer/](../../src/viewer/README.md): the 3D view that the scene panel shows
