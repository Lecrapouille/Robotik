---
name: robotik-plugin
description: Create, rename or extend a RobotIK plugin (a folder under demos/ with plugin.yaml, Makefile, src/Plugin.cpp, scenario logics). Use when adding a demo, a scenario to a plugin, a menu/panel/key binding, or debugging "scenario is not in a plugin package", id mismatch, library not found.
---

# RobotIK plugin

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

Template to copy: `doc/tutorials/HelloWorld/` (4 lessons: ScenarioLogic only, joints/FK,
IK, skill + behavior tree; panel, menu, key 'H'). Reference demo with
perception + BT: `demos/PickAndPlace/`.

## New plugin checklist

1. `cp -r doc/tutorials/HelloWorld demos/<Name>`; drop unused `src/` files,
   `experiments/`, scenarios.
2. Keep these names consistent (otherwise the host refuses the package):
   - `<Name>.mk`: `TARGETS += robotik_<snake>` → builds `librobotik_<snake>.so`;
     `robotik_<snake>.SOURCES := src/*.cpp`;
     `$(eval $(call ROBOTIK_PLUGIN,robotik_<snake>,<Name>))`; add `<Name>` to
     `PLUGINS` of the root `Makefile`. Not for the web page (a library
     missing there): `EXCLUDE_OS := Emscripten` at the top of `<Name>.mk`.
     Data made by a rule: `robotik_<snake>.STAGE_DEPENDS := <file>`.
   - `plugin.yaml`: `plugin.id: robotik.<snake>`, `api_version: 1`,
     `library.entrypoint: librobotik_<snake>.so`, `resources.packs` used by
     the worlds, `scenarios.entries[] {id, name, file}`.
   - `src/Plugin.cpp`: `describe()` returns `{ .id = "robotik.<snake>" }`;
     `setup(host, scenario)` handles every scenario `id`, else
     `host.error(...)` + `return ROBOTIK_PLUGIN_ERR_SETUP`.
   - each `scenarios/<s>.scenario.yaml`: `scenario.id` = the entry id.
3. One `.cpp` ends with `ROBOTIK_EXPORT_PLUGIN(<Class>)`.
4. Every new file starts with the SPDX header (copy from HelloWorld).
5. Build + run:
   ```bash
   make <target>
   ./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/<Name>/scenarios/<s>.scenario.yaml --trace
   ```
   The root `make` builds the plugins listed in `PLUGINS` (root `Makefile`).

## Skeleton

Use `setup(robotik::Mission&)` for skills, planning and dialog shared with
hardware. Override `setup(robotik::Simulation&)` instead when setup needs
parameters, story actions or a simulated cell. Its default calls the mission
overload. Keep the clock in the host and use `simulation.mission()` to reach
the same job from an episode callback. Rebuild plugins after changing this ABI.

```cpp
class MyLogic final: public robotik::ScenarioLogic
{
public:
    void setup(robotik::Mission& p_mission) override; // register skills and detectors
    void reset(robotik::Simulation& p_mission, robotik::Seed p_seed) override;      // clear episode state
    void act(robotik::RobotContext& p_ctx, Seconds p_dt) override;         // command: robot + beliefs, no truth
    void simulate(robotik::SimulatedCell& p_cell, Seconds p_dt) override;           // the world itself (conveyor, ink); sim only
    void observe(robotik::Simulation const& p_mission, Seconds p_dt) override;      // truth, read only: count for metrics
    void measure(robotik::Simulation const& p_mission, robotik::Metrics& p_m) const override; // p_m.set("my.x", v)
    [[nodiscard]] robotik::Status status(robotik::RobotContext const& p_ctx) const override; // only without BT
};

// The common case: one logic for every scenario (they differ by their files).
using MyPlugin = robotik::LogicPlugin<MyLogic, "robotik.my">;
ROBOTIK_EXPORT_PLUGIN(MyPlugin)

// Another logic for some scenarios, a menu or a panel: derive.
class MyPlugin final: public robotik::ScenarioPlugin
{
public:
    static robotik::PluginInfo describe() { return { .id = "robotik.my" }; }
    MyPlugin() : ScenarioPlugin(robotik::logic<MyLogic>(),              // every scenario
                                { { "other", robotik::logic<OtherLogic>() } }) {} // but these
    // Optional: menus, panels. Call the base first.
    void setup(robotik::Host& p_host, std::string_view p_scenario) override
    {
        ScenarioPlugin::setup(p_host, p_scenario);   // creates + binds
        p_host.addPanel("my", "My", [this](robotik::Canvas const& c) { c.text(scenario()); });
    }
};
ROBOTIK_EXPORT_PLUGIN(MyPlugin)
```

Plugin methods return `void` and throw on error (caught at the C border:
`ERR_SETUP` from setup, `ERR_RUNTIME` otherwise); `update` gets `Seconds`;
`logic<T>()` gives the typed scenario logic, `scenario()` its id.

Lifecycle: manifest read → dlopen on scenario choice → `setup` (no
simulation yet) → Simulation built (`ScenarioLogic::setup`, `reset`) → `start` →
[`Simulation::step` (→ `Mission::update` → `SimulatedCell::step`, then `ScenarioLogic::act|simulate|observe`) → `Plugin::update`]* → `stop` →
`shutdown` (simulation already destroyed).

Host services: `bindLogic`, `simulation()` (null before attach), `log`,
`error`, `subscribe(ROBOTIK_EVENT_KEY_PRESSED | _SCENARIO_STARTED |
_SCENARIO_STOPPED | _SKILL_COMPLETED | _SKILL_FAILED | _ASSERTION_CHANGED)`,
`addMenuItem(menu, item, [this] { ... })`,
`addPanel(id, title, [this](robotik::Canvas const& c) { ... })`: lambdas,
kept alive by `Host` on the plugin side; their exceptions are reported. The
canvas (`text`, `textColored`, `button`, `checkbox`,
`radio`, `sliderInt`, `separator`), valid only during the draw.

## Rules

- Do not judge in C++: publish metrics, assert in YAML. Prefix metric names.
- Do not keep pointers to world entities across resets/shutdown; use
  `cell.entity("id")`, `cell.requirePose("id")`.
- SI types in every public function of a plugin or the core: `Seconds`,
  `Length`, `Radians`, `Vector3m`, `Vector3rad`, `Revolute`/`Prismatic`
  handles, never a bare `double` for a quantity; write values with
  `using namespace robotik::literals;` (`0.01_m`, `2.0_s`).
- `friend` declarations go at the top of the class body, before `public:`,
  never after a `private:`; one `//` line says why:
  ```cpp
  class VacuumGripper final: public Actuator
  {
      // The runtime writes the measured vacuum (RobotRuntime::measureHolding).
      friend class RobotRuntime;

  public:
      ...
  ```
- Must run headless (no view). Cameras are drawn only for `perception.fidelity: sensed` (robotik-run refuses it: use `truth` unless the test is about the camera); a camera given `setSource` in `setup` is real and never drawn (doc/concepts/12-simulated-and-real-sensors.md).
- `host.clock: plugin` (or `clock: plugin` on one scenario entry) → `update(dt)` must advance the simulation itself.
- Models are asset ids (`robotik.robots.generic.arm6.robot_6axis`), never paths; a
  plugin-local pack goes in `demos/<Name>/data/pack.yaml` +
  `resources.directory: data`.

## Real-time design (every new design)

RobotIK must run on a robot, not only in the simulator
(doc/architecture/14-the-real-time-core.md, ROADMAP-TEMPS-REEL.md). Ask
for each new class or feature: does it run at every control period? If
yes, it is in the cycle and these rules hold. If no (load, setup, planner,
dialog, UI), say so in its `@par Contract`.

- Allocate before the cycle. Memory is reserved in the constructor, in
  `prepare()` (a sensor: `Sensor::prepare`), in `ScenarioLogic::setup`, or
  in the skill constructor and `Skill::reset`; never in `step`, `tick`, `write`, `read`, `sample`,
  `act`. No `push_back` past `reserve`, no `std::string` built from text,
  no `std::map` insert, no container returned by value, no `new`, no
  `std::make_unique`/`make_shared` in the cycle. A buffer that may fill:
  fixed capacity from the model, drop the oldest and count it
  (`LatencyBuffer::countDropped`), never grow silently.
- Find by name once. Keep a handle (`JointId`, `Revolute`, `LinkRef`,
  `ResourceId`, frame index, device pointer) found at setup or `start`;
  never `require*`/`find*` by name in the cycle.
- Output into the caller's memory: `std::span<double>` + `bool`/status
  (`Kinematics::solveIK(frame_id, target, seed, solution, goal)`), work
  buffers reserved with the model. Keep a by-name, allocating overload only
  for tools and tests, outside the cycle.
- Report, do not throw, in the cycle: a status (`StepStatus`,
  `Status::FAILURE`), a driver's `health()` (its `why` is a
  `char const*` the driver owns: a string literal, never a built string). Skills and trees are not
  real time yet (same step as the motors, see the page): `fail(code, why)`
  builds strings and is accepted on failure, but a skill's `tick` on the
  success path allocates nothing, so that the decisions can move to their
  own thread later. Throw
  only for a mistake in the code, before the cycle (`require*` at setup).
- Plugin contract of the devices: the cycle virtuals are `noexcept`
  (`RobotBackend::write`, `read`, `time`, `health`; `Sensor::sample`;
  `TypedSensor::simulate`; `SensorSource::capture`, `FrameSource::capture`;
  `Actuator::disable`; `Clock::now`): an override writes `noexcept`, and an
  exception there ends the program. `Actuator::bind` and `Sensor::prepare`
  return `robotik::Result<void>`: `return robotik::failure("unknown link
  'x'")`, never throw; look up with `find*` (`robot.findLink`,
  `joints.find`), not `require*`.
- Code of librobotik-runtime (Common, Hal, Robot): no `throw`, `try` nor `raise`
  in a `.cpp`; a check for a mistake of the caller is an `inline` header
  function calling `robotik::raise<E>` (Common/Raise.hpp). Check with
  `make check-no-exceptions`.
- Callbacks in the cycle: function pointer + `void*`
  (`RobotIo::Control`). `std::function` and `Signal` only for events
  outside the cycle (a skill ends, a plugin loads).
- No lock, no file, no socket, no `std::chrono`, no log line built with
  `std::to_string` in the cycle. Time comes from the mission clock.
- A device or a robot is added while the runtime is `CONFIGURED` (a
  logic's `setup`); after `activate` it throws `std::logic_error`. Do not
  work around it.
- Keep the simulation out of robotik-runtime: Common/Hal/Robot see no MuJoCo, no
  Compages World, no YAML, no hook of the scene. A simulation-only
  behaviour goes through `PhysicsWorld` (null on hardware) or lives in
  `Simulation/`.
- Check: `make rt-witness` (it fails when a check
  fails; the CI runs it); extend the witness in tests/scripts/check_rt_witness.py
  when a new device or move enters the cycle; `make check-layers`;
  `make check-no-exceptions`.
- Say what is not real time yet in the header (`Limits:`) and in
  ROADMAP-TEMPS-REEL.md, instead of hiding it.

## Core stays agnostic of the demos

The demo plugins exist to prove that RobotIK fits **any** robot project
(arm, humanoid, fly, mobile robot, hexapod...). So the core (`src/`,
`include/`) and the hosts (`apps/sim/`, `apps/run/`, `apps/host/`) must not know a demo:

- no demo name, object id, joint name, tool kind or task in core code
  (`red_cube`, `drill_spindle_joint`, "painting"...);
- a feature one demo needs goes in its plugin; it goes in the core only as
  a generic concept that a second, different project could use too;
- a core concept keeps a generic name (`ecs::Shape`, not `SceneObject` of a
  pick and place).

When you meet a leak, fix it or list it below and tell the user.

Known leaks (October 2026), to fix:

| Where | Leak | Generic direction |
|-------|------|-------------------|
| `Simulation/Cell/Grasp/AbstractGrasp.cpp`, `Simulation/Cell/SimulatedCell.cpp` `trackPropPenetration` | the abstract level puts a released box at the centre of the container below (vacuum only) | done for `rigid` (`RigidGrasp`); a gripper interface for fingers (`contact`, doc/reference/04-scenario-file.md "Physics fidelity") |
| `Simulation/Cell/SimulatedCell.cpp` `(holding g)` | only for `VacuumGripper` | a gripper interface (`holding`, `label`, `SimulatedCell::held`) for any grasping actuator |
| `Simulation/Cell/SimulatedCell.hpp` `openCanvas`, `ink` (`ecs::Canvas`) | the Painter sheet as a component of the cell | a generic dynamic texture on an entity |
| `Mission/Mission.cpp` built-in `Home` | needs an arm joint group; no sense for a humanoid or a fly | `Home` only when the robot declares a `home:` pose |
| `apps/sim/Panels/TeachPanel.cpp` `triggerTool` | knows vacuum, gripper, drill and `drill_spindle_joint` | each tool declares its trigger (actuator) in its pack |
| `ecs::Shape` | box and container only | sphere, cylinder, mesh |
| `Autonomy/Beliefs.cpp` monocular estimate | objects on a known top plane (tabletop) | a depth source or a declared support |

## Errors

| Message | Fix |
|---------|-----|
| `scenario is not in a plugin package` | list the file in `plugin.yaml` |
| `plugin id does not match plugin.yaml` | `describe().id` = `plugin.id` |
| `plugin library not found: ...` | `entrypoint` = `lib` + target name + `.so`; build it |
| `built for plugin API N` | `api_version: 1` |
| `Unknown Pinocchio frame: tcp` | no tool mounted: use `robot.tool0` |

Tests touching plugins: `tests/Plugin/TestPlugin.cpp` (HelloWorld ids,
panel text `updates=N keys=N homes=N`, scenario names). Update them if you
change HelloWorld.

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
