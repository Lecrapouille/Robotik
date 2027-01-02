---
name: robotik-scenario
description: Write or fix RobotIK world (worlds/*.world.yaml), scenario (scenarios/*.scenario.yaml) and experiment (experiments/*.experiment.yaml) files — entities, sensors, actuators, faults, assertions, trajectories, seeds, overrides. Use for any YAML under plugins/*/worlds|scenarios|experiments.
---

# RobotIK YAML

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

World = what exists. Scenario = what happens, when it stops, what is
checked. Experiment = variants × seeds. Paths are relative to the package root (folder of plugin.yaml); `..` and symlinks are allowed but the canonical path must stay in the package; absolute paths are refused.
Scenario/experiment files must be listed in the plugin `plugin.yaml`.
Unknown keys are refused at load (exit 1, "did you mean"): a new key is one line
of its reader, the name and the variable that gets it: `node.read(where, { { "duration", spec.duration } })`.
Free values of the scenario logic go under `scenario.parameters` (not checked). Quote a
text with a comma inside a flow map `{ name: "a, b" }`.
`mission:` (section or `x.mission.yaml`) replaces `controller:` for a robot with a role
(`domain`, `facts`, `rules`: what it knows; `serve`, `rest`, `goals`, `keep`: what you
want; `planning`: how it searches; no steps): doc/concepts/13-roles.md. Smallest
example: `doc/tutorials/Sorter/`. A tree reads facts too: `controller.knowledge: { domain, facts, rules }`.
`recipes:` of a mission: `{ achieves: (in ?cube box), when: ..., behavior_tree: | grafcet:, exclusive, timeout }`,
tried before the planner; the object of `?cube` is the key `cube` of the tree.
`keep: (tidy ?toy)`: what must stay true, restored one object at a time (`demos/TidyRoom`);
assert `mission.keep.satisfied|violated|unknown`. `rules: x.pl`: rules in Prolog.
Edit `demos/...` (or `doc/tutorials/HelloWorld/...`), then `make <target>` (it overwrites `build/`).
File names carry their role (doc/concepts/02-worlds-scenarios-experiments.md): `x.world.yaml`, `x.robot.yaml`, `x.scenario.yaml`,
`x.rl.yaml` (RL scenario), `x.bt.yaml`, `x.domain.pddl`,
`x.trajectory.yaml`, `x.story.yaml` (imported by a story), `x.experiment.yaml`; `.yaml`, never `.yml`. id = name without `.yaml`
and `.scenario`, other dots → `_` (`pick.rl.yaml` → `pick_rl`,
`hello.experiment.yaml` → `hello_experiment`). `robotik::fileRole` /
`roleStem` (FileRole.hpp).

## World

```yaml
world:
  id: cell
  floor: { friction: 0.8 }            # needed for free bodies (else they fall forever)
  entities:
    - id: robot                        # one or more robots (see below)
      type: robot
      model: robotik.robots.generic.arm6.robot_6axis    # <pack>.<key> from data/packs/*/pack.yaml
      pose: { position: [0, 0, 0], rpy: [0, 0, 0] }
      home: { joint1: 0.0, joint2: 0.3 }
      sensors:
        cam: { type: camera, parent: link6, position: [0.05, 0, 0], fov: 70,
               resolution: [320, 240], frequency: 15, noise: 0.01 }
        imu: { type: imu, parent: base_link, frequency: 200, latency: 0.002,
               accelerometer: { sigma: 0.02, bias: 0.05, saturation: [-160, 160] } }
        lidar: { type: range, parent: base_link, beams: 180, fov: 360, max_range: 10 }
        ft: { type: force_torque, link: link6, force: 0.5, torque: 0.02 }
        ear: { type: microphone, range: 4.0 }       # perfect transcript of the story within range
      actuators:
        arm: { type: joint_group }                  # all joints if none listed
        wheel: { type: motor, joint: left_wheel_joint }
        voice: { type: speaker }                    # Speaker::say -> story utterance, (said robot id)
    - id: arm2                         # robot file x.robot.yaml: robots: { name: {model|use, home, sensors, actuators} }
      use: robotik.robots.generic.arm6.arm_6axis    # pack id (pack.yaml robots: [files]) or worlds/x.robot.yaml (1 robot)
      pose: { position: [0, 1, 0] }
      home: { joint2: 0.5 }            # maps merge key by key; lists/values replace; ~ removes; no model: here
      sensors: { wrist_camera: ~ }     # resource = <robot>.<device>: arm2.arm, arm2.wrist_camera
    - id: vacuum                       # mounted tool (one per robot at a time)
      type: tool
      model: robotik.tools.vacuum
      attach: { parent: robot.flange, frame: tool_mount }
      actuators: { gripper: { type: vacuum } }
    - { id: drill, type: tool, model: robotik.tools.drill }   # stored (no attach)
    - id: cube                         # prop: kinematic, exact, moves only when grasped
      type: prop
      shape: { type: box, size: [0.04, 0.04, 0.04] }   # pose = centre
      color: [0.9, 0.1, 0.1]
      pose: { position: [0.40, 0.20, 0.02] }
      randomize: { x: [-0.02, 0.02], y: [-0.02, 0.02] }   # true pose shifted per seed
    - { id: box, type: prop, shape: { type: container, size: [0.16, 0.16, 0.08] },
        pose: { position: [0.40, -0.20, 0.04] } }        # wall/floor 5 mm
    - id: easel                        # body: physics (free|fixed); URDF model or box+mass
      type: body
      model: robotik.painter.easel
      physics: free
      friction: 0.6
    - { id: canvas, type: body, shape: { type: box, size: [0.02, 0.4, 0.5] }, mass: 0.5,
        physics: free, attach: { parent: easel.canvas_mount, transform: { position: [0.011, 0, 0.251] } } }
```

Each sensor/actuator name is also a resource (skills reserve it, faults
disable it). Noise: a sigma, or `{sigma, bias, resolution, saturation}`.
A free `body` settles at start (initial pose taken after settling) and may
drift ~1 cm: prefer `prop` for exact tutorials/tests.


Several robots (`demos/DualArm/worlds/*.world.yaml`): one entity
`type: robot` each, each with its tool (`attach: { parent: <robot>.flange,
frame: tool_mount }`); a device belongs to its robot: resource
`<robot>.<device>` (`left.arm`; a tool's devices: robot that carries it,
`left.gripper`); unique per robot only. Scenarios write `left.gripper`
(faults, physics.overrides, `(holding left.gripper)`); the short name is
accepted when one robot only has it. Queries take the robot id:
`(collision_count left)`, `pose(right.tcp)`; a contact with another robot is
a collision. Core skills become `left.Home`, `left.Stop`. Two `body`
entities may share a model. A tool that works by contact lists its
workpieces: `touches: [tray]` (those contacts are not collisions). A
`joint_group` without `joints` includes the tool joints (drill spindle).
A vacuum cup takes a box by its top or bottom face.

Devices of the cell (fixed to the cell, no robot): world key `cell:` beside
`entities:` (`demos/DualArm/worlds/tray_cell.world.yaml`):

```yaml
cell:
  sensors:                             # camera, range, microphone only; pose in the world frame, no parent
    top_camera: { type: camera, pose: { position: [0.6, 0, 1.8], rpy: [3.14159, 0, 0] },
                  fov: 70, rate: 10 }
  actuators: { horn: { type: speaker } }
```

Resource `cell.top_camera` (faults, `requireSensor` on
`SimulatedCell::devices().robot()`); entity id `cell` is reserved.
Doc: doc/reference/02-world-file.md#-devices-of-the-cell.
## Scenario

```yaml
scenario:
  id: main                             # = plugin.yaml entry id = Plugin::setup string
  description: ...
  world: worlds/cell.world.yaml
  seed: 42
  controller: { behavior_tree: scenarios/main.bt.yaml }   # omit → ScenarioLogic::status ends the run
  # or instead of a tree (doc/concepts/08-pddl-planner.md); entities need `kind: <pddl type>`:
  # mission: { domain: scenarios/x.domain.pddl, facts: [ (before red black) ], goals: [ (in red_cube box) ] }
  # or its short form for one goal, with the settings of the search at the same level:
  # controller:
  #   planner:
  #     domain: scenarios/x.domain.pddl
  #     facts: [ (before red black) ]   # one literal per item
  #     goal:
  #       - (in red_cube box)
  #     replan: { max: 3, delay: 0.5 }   # verify: true, search: lama, timeout: 10
  trajectories: { red: scenarios/trajectories/red.trajectory.yaml }
  perception: { fidelity: truth }      # sensed (default: cameras drawn by the GPU, refused by robotik-run) | noisy_truth | truth (no picture); overrides: { id: level }; applies to props and actors (WorldPerson named after the actor id); `blind` is removed
  faults:
    - { at: 1.0, resource: arm, action: disable }
    - { at: 2.0, resource: arm, action: restore }
    - { resource: gripper, rate: 0.01 }          # random, per second
  physics: { fidelity: abstract, overrides: { red_cube: rigid } }   # abstract (default) | rigid; rigid props need a real mass:
  timeout: 60
  stop_when: (inside cube box)
  assertions: [...]
```

Run ends on: controller success/failure, `stop_when`, `timeout`, failed
assertion with `stop: true`.

## Actors and story (doc/reference/07-story-file.md)

People/vehicles moved by data, not C++. World entity:

```yaml
- id: woman
  type: actor                          # no physics, no attach
  model: robotik.reception.woman       # glTF/GLB with clips; optional (or shape: box, or none)
  pose: { position: [8, 0.4, 0], rpy: [0, 0, 3.14159] }   # faces +X of its frame
  randomize: { y: [-0.5, 0.5] }
  actor: { height: 1.7, radius: 0.25, walk_speed: 1.2, run_speed: 3.0, turn_rate: 3.0,
           turn_radius: 0.4, model_yaw: 3.14159, model_scale: 1.0, fade: 0.3,
           clips: { idle: Idle, walk: Walk, run: Run, talk: Idle }, frames: { head: [0, 0, 1.6] } }
```

Scenario section:

```yaml
  story:
    places: { counter: [1.6, 0.0] }
    variables: { registered: 0 }
    events:
      - id: arrive                     # (event_started|running|done|failed|cancelled|count arrive)
        actor: woman                   # one event per actor at a time
        start: (> time 1)              # rising edge; none = at once
        after: [other]                 # events done first
        delay: 0.5
        repeat: 1                      # whole count, or forever
        interrupt: false               # true cancels the actor's running event
        stop_when: (> time 60)
        actions:                       # one keyword each; short or long form
          - walk_to: counter           # run_to, follow_path, follow (beside: left/right), turn_to, teleport
          - turn_to: robot             # target = place | entity | entity.frame | [x, y]
          - say: { id: hello, text: "Hello", to: robot }   # (said woman hello)
          - wait: [1, 3]               # wait_until, play, expression, show/hide, move_object: { object: id, to: [x, y] | entity }, set/add, start/stop, choose
          - parallel:                  # branches at once (one action, or a list); one channel each:
              - walk_to: desk          #   body (moves, play, teleport, show), voice (say), face (expression)
              - say: "On my way"       # a say beside a move does not turn to its listener
          - race: [ { wait_until: (said robot hi) }, [ { wait: 15 }, { walk_to: door } ] ]   # first branch to end wins
          - jam: 3                     # any other keyword: added by the plugin (Mission::addStoryAction)
          - call: { behavior: ask, args: { text: Hi } }   # expanded at read: its actions, ${text} replaced
```

Behaviors: `story.behaviors: { ask: { parameters: [text] | { text: default, x: ~ }, actions: [...] } }`;
`${p}` alone takes the whole argument (a point), inside a text a scalar; in a
flow map `{ }` quote it (`"${p}"`). `story.imports: [scenarios/hall.story.yaml]`
(places, variables, behaviors; no events). Example: demos/Reception.

Queries: `(story_var v)`, `(said who id)`, `(speaking a)`, `(shown a)`,
`(actor_speed a)`, `(expression a name)`, `(at a target [tol])`,
`(heading_error a target)`. Moves fail on `timeout` (`event_failed`);
`stop_when`, `stop` and `interrupt` cancel (`event_cancelled`). Neither ends
the run (assert `(not (event_failed e))`). A keyword of the plugin is checked
when the mission is built (`unknown action` lists the added ones). `--trace`
prints the story log.

## Assertions

```yaml
  - controller.success                                   # phase end (default)
  - { condition: (== (collision_count robot) 0), phase: always }
  - { condition: (< reach.error 0.02), within: 5.0 }
  - { condition: (holding gripper), eventually: true }
  - { condition: (> time 1), at: 2.0 }
  - { name: order, sequence: [ (skill_succeeded Home), (skill_started Wave) ] }
  - { condition: (joint_limits_respected robot), phase: always, stop: true }
```

Grammar (PDDL notation, operator first): `(op a b)` with `< <= > >= = == !=`,
`(and ...)`, `(or ...)`, `(not c)`, or a value alone (≠ 0); `;` comments.
A goal may leave the choice of an object to the planner: `(in ?cube box)`, or alone
`(exists (?c - cube) (and (clean ?c) (in ?c box)))`; "the cube that is in a now, in b":
`(and (now (in ?c a)) (in ?c b))`, the robot asks when several fit.
Planner `facts:`/`goal:` use the same notation: `(in red_cube box)`,
`(not (holding a))`; the old `in(a, b)` is refused with a hint.
Values: `time`, `controller.success`, plugin metrics, `(pose_error e)` (m),
`(orientation_error e)` (rad), `(distance a b)` (entities or `robot.tool0`,
`robot.tcp` only with a tool, `entity.link`), `(inside a b)` (rests on
container floor ±1 mm), `(on a b)`, `(touching a b)`, `(collision_count e)`,
`(tool_is_attached t robot.flange)`, `(joint_limits_respected robot)`,
`(holding g [obj])`, `(skill_started|succeeded|failed name)`.
Belief vs truth (catch a wrong belief when it happens, not by its effect):
`(believed (p a b))` (what the robot believes; needs a PDDL domain),
`(belief_error e)` (m; no answer when unseen, too old or carried),
`(base_error robot)` (estimated vs true base, see `localization:`). Beliefs
are late: add `for: t` (`phase: always` only, false at most t s in a row)
and `unknown: skip` (steps without answer not judged; never answered still
fails). Example: demos/PickAndPlace/scenarios/pick_and_place_pddl.scenario.yaml.
Every condition is compiled at load (Common/Condition.hpp): unknown metric,
query or entity, wrong arity → exit 1 with "did you mean". A metric must be
published from the first step (`ScenarioLogic::measure`). A value missing during
the run → the assertion fails with the reason. Plugins add queries with
`SimulatedCell::addQuery` in `ScenarioLogic::setup`; C++ asks `cell.requireQuery("inside", {a, b})`.

## Trajectory file

```yaml
trajectory:
  type: cartesian            # or joint (+ joints: [...])
  frame: easel.canvas_mount  # world if empty
  orientation: { rpy: [1.5708, 0, -1.5708] }
  tool_frame: tcp           # link moved; robot work frame if empty
  path: linear              # joint (default) | linear (straight line, IK each step)
  duration: 1.0             # default per point; none: player uses joint speed limits
  points: [ [0.18, 0.12, 0.16], { label: end, position: [0.06, 0.08, 0.16], rpy: [1.5708, 0, -1.5708], seed: { joint3: 1.2 } } ]
# joint: points [v1, v2] (with joints:) or { label, duration, posture: { joint1: 0.5 } };
# units from the URDF of the world (rad / m); unknown joint = load error.
```

C++: `Mission::requireTrajectory(name[, robot])` → `Trajectory` (variant of
`JointTrajectory` / `CartesianTrajectory`, poses moved to the robot base);
`toPoses`, `toJoint`, `toCartesian`; replay with `TrajectoryPlayer`;
`saveTrajectory` writes one (Teach Pendant panel: Save).
Doc: doc/concepts/05-waypoints-and-trajectories.md.

## Experiment

```yaml
experiment:
  id: bench
  seeds: [1, 2, 3]
  world: worlds/other.world.yaml          # optional: replaces every world
  cases:
    - { id: nominal, scenario: scenarios/main.scenario.yaml }
    - id: variant
      scenario: scenarios/main.scenario.yaml
      controller: { behavior_tree: scenarios/retry.bt.yaml }
      overrides:                       # dotted paths, list segment = element id
        world.entities.cube.randomize: { x: [-0.05, 0.05] }
        scenario.timeout: 90
      setup:
        - inject_fault: { resource: cam, at: 0.0, action: disable }
  evaluation:
    assertions: [ { condition: (joint_limits_respected robot), phase: always } ]
    metrics: [ time, (collision_count robot) ]
```

## Factory (doc/reference/09-factory-file.md)

Several cells (one scenario each, own physics) on one clock, joined by
buffers; `factories/<f>.factory.yaml` (staged by `make`; not listed in
`plugin.yaml`, but its scenarios are):

```yaml
factory:
  id: line
  parts: 5                             # the job; 0 = no limit
  timeout: 40
  cells:                               # one input and one output buffer at most, no loop
    - { id: load, scenario: scenarios/load.scenario.yaml, cycle: 2 }   # cycle: for factory.cycle only
    - { id: weld, scenario: scenarios/weld.scenario.yaml, cycle: 3 }
  buffers:
    - { id: belt, from: load, to: weld, capacity: 2, transit: 1.5 }
  assertions: [ (== factory.produced 5), (== factory.errors 0), { condition: (<= belt.level 2), phase: always } ]
```

The cell logic reads `(memory parts_waiting)`, `(memory output_room)`
(`Factory::WAITING`, `ROOM`; `1e6` when no buffer) and publishes
`factory.parts_in`, `factory.parts_out`. Metrics: `factory.started|produced|wip|throughput|cycle|errors`,
`<cell>.parts_in|out`, `<buffer>.level|ready`. Example: `demos/FactoryLine`.
`robotik-run` only (no `--seed`, no `--report`); the simulator opens one cell.

## Verify

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/<Name>/scenarios/<s>.scenario.yaml --trace
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/<Name>/experiments/<e>.experiment.yaml --report r.json
```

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
