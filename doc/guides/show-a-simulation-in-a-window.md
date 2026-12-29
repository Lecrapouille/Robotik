# 🪟 Show a simulation in a window

[⏫ Guides](README.md)

You run a scenario from your own C++ program, and you want to see the robots move. robotik-sim shows the scenario, but with all its panels, and it runs its own loop. This guide opens the same 3D scene in a plain window, from a loop that your program keeps. It also takes a picture of the scene on a computer without a screen.

The window and the pictures come from `librobotik-viewer`. It is the only RobotIK library that links OpenGL ([The layers](../architecture/02-the-layers.md)). A program that does not draw does not link it.

## 🧪 Try the example

The example program [examples/ViewScenario.cpp](../../examples/ViewScenario.cpp) is built with the project. Give it a scenario of a plugin:

```bash
make robotik-example-view robotik_pick_and_place
./build/linux-gcc-debug/bin/robotik-example-view build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place.scenario.yaml
```

A window opens and the arm moves the cubes. Turn the camera with the left button of the mouse, move it with the right button, and bring it closer with the wheel. The program stops when you close the window, or when the scenario ends. Its exit code is the one of `robotik-run`: 0 when the run passed, 2 when it failed, 1 when it could not start.

## 🪟 Open the window, then watch the simulation

Open the window first: it makes the OpenGL context. Then open the simulation, which knows no view, and let the window watch it.

```cpp
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"
#include "RobotIK/Viewer/Viewer.hpp"

using namespace robotik::literals;

ROBOTIK_TRY_LET(viewer, robotik::Viewer::open({ .title = "RobotIK view" }));
ROBOTIK_TRY_LET(simulation, robotik::StandaloneSimulation::openPlugin(scenario));
viewer.watch(simulation.getFeed());
```

`getFeed()` gives the feed of the simulation (`SceneFeed`): its world, the time of each step and the robot cameras that wait for pictures. `watch` makes a view (`RenderedScene`) on that world and attaches it to the feed. The view puts the floor and the camera where the `host.view` section of `plugin.yaml` asks ([plugin.yaml](../reference/01-plugin.md)); `openPlugin` copies that section into the feed.

The world does not need the view. The simulation loads the robots and puts the objects in the world, each with what it looks like as data: the visuals of the robot links, the shape and the colour of an object, the model and the clip of a person, the picture of the ground, the ink of a sheet. The view draws that data when it attaches, and what changed after each step. The world is the same with and without a view. A view attaches before the first step or while the simulation runs, and `RenderedScene::detach` stops it at any time. Attach it before the first step when the scenario reads the pictures of its robot cameras: the view gives them their pictures, and it must stay until the end of the run.

## 🔁 Write the loop

Your program keeps the pace. The window adds no clock, and `draw` does not wait for the refresh of the screen: it shows the picture at once. Without a wait, the loop runs as fast as it can. To watch in real time, wait after each step until the wall clock reaches the time of the simulation, as [examples/ViewScenario.cpp](../../examples/ViewScenario.cpp) does. (A window that waited for the screen would stop the loop under Wayland, where the desktop gives no refresh to a window it does not show.)

```cpp
auto const start = std::chrono::steady_clock::now();
while (viewer.isOpen() && !simulation.simulation().finished())
{
    simulation.step(0.01_s);
    viewer.draw(simulation.simulation().time());
    std::this_thread::sleep_until(
        start + std::chrono::duration<double>(simulation.simulation().time().value()));
}
```

`draw` gets the time of the simulation. The people of a story play their clips for the time that the simulation moved, so they stop when you stop the steps. Step the simulation on the thread that opened the window: the OpenGL context is current there.

The window owns the view. When the simulation closes first, the view detaches and draws nothing more; destroy the simulation or the window in any order.

A world has one view at a time: the meshes that a view adds to the world use the GPU resources of that view. A second `RenderedScene` on the same world throws `std::logic_error`. Destroy the first view before you make another one: the destructor removes from the world what the view added (meshes, floor, light, cameras), and the new view draws the whole world again. A view that only detaches keeps its meshes, and draws at once when it attaches again.

## 📷 Take a picture without a screen

A server, a test or a report has no screen. `OffscreenGpu` makes an OpenGL context without a window (EGL, Linux only). `RenderedScene::takePicture` draws the camera of the view into an image:

```cpp
#include "RobotIK/Viewer/OffscreenGpu.hpp"
#include "RobotIK/Viewer/RenderedScene.hpp"

ROBOTIK_TRY_LET(gpu, robotik::OffscreenGpu::open());
ROBOTIK_TRY_LET(simulation, robotik::StandaloneSimulation::open(scenario));
robotik::RenderedScene view(simulation.getWorld());
view.attach(simulation.getFeed());
simulation.step(0.1_s);
ROBOTIK_TRY_LET(picture, view.takePicture(simulation.simulation().time(), 640, 480));
```

The picture is RGB, top row first, as the pictures of the robot cameras. `takePicture` waits for the GPU. Take one for a report or for each step of a recorded episode, not for each physics step. The test [tests/Viewer/TestRenderedScene.cpp](../../tests/Viewer/TestRenderedScene.cpp) does the same.

## 👁 Watch without changing the run

A view never changes a run. The scenario decides whether the robot cameras get pictures, with its perception level: a `sensed` scenario has its cameras drawn by the view, a `truth` scenario has none drawn, with or without a view ([Simulated and real sensors](../concepts/12-simulated-and-real-sensors.md)). An episode of a learning environment is then the same whether someone watches it or not ([Build reinforcement learning environments](reinforcement-learning.md)).

Without a view, a `sensed` scenario whose cameras need pictures opens, but its first step fails: the run would be blind, so the error gives the fix. Each step does the same check: when the view that drew the cameras goes during the run (`detach`, the view destroyed), the next step fails with the same message. A window that the user closes only hides itself, so its run continues. `SimulatedMission::checkPictures` gives the same message before the run; the hosts call it after they attach their view. Attach a view in a window or with an `OffscreenGpu`, or write `perception.fidelity: truth` when the cameras are not under test.

A pool of environments stepped by threads must not draw on its workers, where no OpenGL context is current. Call `SceneFeed::setDeferred(true)` on the feed of each copy, then `SceneFeed::renderCameras()` after each step of the pool, on the thread of the context. The picture then shows the world at the end of the step before, and its time and its pose say so (`CameraFrame::stamp`, `CameraFrame::pose`). The C interface does it for `rk_pool_open`.

## ⏱ What runs on the GPU, and when

After a step, the view reads what changed in the world: paint on a sheet, the clip of a person, a speech bubble. This only changes memory of the CPU. The GPU work waits for `draw`, `takePicture` or the next robot camera, which first send what changed (`RenderedScene::upload`). A step draws nothing: the test `RenderedScene.StepsWithoutDrawing` counts the passes and the draws of the GPU during ten steps, and finds none.

The robot cameras are the exception. The robot needs its picture during the step, so a camera draws the scene when the robot samples it. This is why the steps run on the thread of the OpenGL context.

## 🧩 Several copies side by side

A learning program steps tens of copies of one scenario (`EnvironmentPool`). To see how they differ, give the window a grid: `Viewer::open({ .grid = { .columns = 4, .rows = 4 } })`. Each call of `viewer.watch(feed)` attaches the scene of the next tile, in reading order: the first 16 copies watched fill the grid. `draw` then draws every scene into its tile of the same picture (`Mosaic`, [Mosaic.hpp](../../include/RobotIK/Viewer/Mosaic.hpp)). The same mouse turns the cameras of every tile, so the copies stay under the same point of view. A thin dark line separates the tiles.

The pool builds its copies on the thread that calls it, where the OpenGL context is current, then steps them on its threads. That is safe when the scenario draws no camera (`perception: truth`): a step of a copy changes the memory of its own scene, and draws nothing. A `sensed` scenario defers its cameras, as the section above says. Draw between two steps of the pool, never during one. Without a window, a `Mosaic` and an `OffscreenGpu` give a picture of the whole grid (`Mosaic::takePicture`), for a video of the training. The test `Mosaic.EachSimulationTakesTheNextTile` shows the order of the tiles, and `ViewerCApi.AGridShowsTheCopiesOfAPool` four copies stepped by four threads.

When the grid is full, the next call of `watch` starts again at the first tile. Call `getMosaic().forget()` before the copies close when the window stays open. A tile that goes this way never makes a run blind: when its scene draws the cameras of a simulation that still runs, the mosaic keeps it out of the grid, as eyes, until that simulation closes (the test `Mosaic.ATileThatGoesLeavesTheCamerasTheirPictures`).

For speech bubbles, call `viewer.getMosaic().setFont(fontPath)` with a TrueType file before `watch`. If you create a `RenderedScene` directly, call `setFont` before `attach`.

## ✏ Draw the path of a tool

Call `viewer.getMosaic().setTrail("tool0")` to draw the path of the URDF link `tool0` on each robot. The setting applies to all current and future tiles. For one tile, call `setTrail("tool0")` on the scene that `viewer.watch(feed)` returns. An empty name removes the path. To mark a target, call `viewer.getMosaic().addMark(pose)`. The three axes stay visible until you call `clearMarks()`.

The feed signals each step (`SceneFeed::stepped`), when the entities have the poses of the physics. `RenderedScene` then reads the place of the frame, found once by its name, into a buffer reserved at the start. It adds a point only when the frame moved by 1 mm or more, and drops the oldest quarter when the buffer is full (2000 points by default, or 500 with `setTrail("tool0", 500)`). A time earlier than the last one means a reset: the path starts again. The lines go to the debug drawing of Compages just before each picture, so the robot cameras never see them (`Camera::sees_helpers`). A headless run has no view and pays nothing. The test `ViewerCApi.ThePathOfTheToolAndTheMarksAreDrawn` compares pictures with and without the path and a mark. In robotik-sim, the menu View > Tool path draws the path of `tool0`.

## 🤖 A robot alone

`StandaloneRobot` has a feed too: `viewer.watch(robot.getFeed());` after `StandaloneRobot::open`. The camera starts at its default place, because a robot alone has no package to frame it.

## 🐍 From C and from Python

`librobotik-c` does not link OpenGL, so its open functions take the view as a pair of a C function and a pointer: `rk_view_maker`, an argument of `rk_robot_open`, `rk_simulation_open`, `rk_pool_open` and `rk_run`. NULL opens without a view. The open calls the function with the feed of the new object, after the open and before the first step; the function attaches a view and returns it. `rkv_window_open` and `rkv_offscreen_open` take the columns and rows of the grid. The scenario chooses whether its robot cameras see, not the view: a `sensed` scenario has its cameras drawn by the scene of `rkv_maker`, a `truth` scenario has none drawn. The second argument of `rkv_maker` is ignored, kept for the ABI. A program that wants the pictures without showing anything opens a context without a window for them (`rkv_offscreen_open(1, 1)`). The scene draws a camera after the step in which the camera asked for a picture, and the camera takes it at its next sample; the time and the pose of the picture are those of the world drawn. `rk_sensors` lists the sensors of a robot, and `rk_camera_frame` copies the last picture of a camera (the test `ViewerCApi.TheScenarioChoosesWhetherItsCamerasSee` shows the calls). `rk_run` plays the whole run in C++: it calls its `rk_stepped` function after each step with the clock and the scene of the run, so that the caller draws the window, or draws the run itself. The function returns 0 to go on, another value to stop the run there: the user closed the window. A pool gives a view to its environments `0 … p_shown-1` (`p_shown` of `rk_pool_open`: 1 for one tile, the number of tiles for a grid). Its workers step the copies on threads where no OpenGL context is current. For a `sensed` scenario, give `rk_pool_open` the maker `rkv_eyes(view)` too (a copy without a scene does not load): every copy then gets a scene in the context of the view, and `rk_pool_step` draws all the cameras after the step of the workers, on the calling thread. `rk_pool_camera_frame` copies the picture of a copy (the test `ViewerCApi.EveryCopyOfAPoolSeesWhenThePoolHasEyes`). A second library, `librobotik-viewer-c` ([robotik_viewer_c.h](../../bindings/c/robotik_viewer_c.h)), makes the pair: `rkv_window_open` or `rkv_offscreen_open`, then `rkv_maker`, then `rkv_draw` or `rkv_picture`. `rkv_trail`, `rkv_mark` and `rkv_clear_marks` draw the path of a tool and the marks. It keeps its own error message (`rkv_last_error`). The test `ViewerCApi.PicturesOfARobotWithoutAScreen` shows the calls in order.

A program can also draw the robots itself, without this library: a plot, a log, another 3D engine. `rk_robot_scene`, `rk_simulation_scene` and `rk_pool_scene` give the scene of an object, and the `rk_stepped` function of `rk_run` receives the scene of the run. `rk_scene_bodies` lists its bodies as JSON (the root and the links of each robot with their parent, the boxes and bins with their size and colour, the actors), and `rk_scene_poses` writes their poses in the world (z up), 7 numbers per body, in one call per picture. The test `CApi.TheSceneOfARobotListsItsLinksWhereTheKinematicsPutsThem` shows the calls.

PyRobotIK wraps them: `rk.Window` (a window of this library) and `rk.Offscreen` (with `grid=(4, 4)` for a `VectorEnv`, `trail="tool0"` and `mark` for the path of a tool), given as `view=` to `Robot`, `Mission.load`, `rl.VectorEnv` and `rk.run`, and the `render_mode` of Gymnasium on `rl.Environment`. Its guide "Watch a robot in 3D" (`doc/guides/watch-in-3d.md` of PyRobotIK) gives the steps.

## 🚧 Limits

- One window per program.
- The window has no panel and no text: no number on the tiles of a grid, no return of the episode. For the panels, use robotik-sim.
- A grid shows the first copies of a pool, not copies chosen by their index.
- The window is not tested in the web page. `OffscreenGpu` does not exist there.

## 🔗 See also

- [The layers](../architecture/02-the-layers.md): why only `librobotik-viewer` links OpenGL.
- [robotik_viewer_c.h](../../bindings/c/robotik_viewer_c.h): the view from C.
- [Viewer.hpp](../../include/RobotIK/Viewer/Viewer.hpp), [RenderedScene.hpp](../../include/RobotIK/Viewer/RenderedScene.hpp) and [OffscreenGpu.hpp](../../include/RobotIK/Viewer/OffscreenGpu.hpp): the contracts.
