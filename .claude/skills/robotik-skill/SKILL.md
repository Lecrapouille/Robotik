---
name: robotik-skill
description: Write a RobotIK skill (robotik::Skill), register it on the SkillScheduler with resources/priority/preconditions, call it from a BlackThorn behavior tree (.bt.yaml), or make a tree react to faults. Use for skill code, *.bt.yaml files, preemption and fault-recovery questions.
---

# RobotIK skills and behavior trees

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

Tree decides *what*, scheduler decides *if now*, skill knows *how*.

## Skill

```cpp
class WaveSkill final: public robotik::Skill
{
public:
    void prepare(robotik::Robot const& p_robot) override;                     // optional, once at `add`: find joints and links, take memory
    void reset() override;                                                    // each new run
    robotik::Status tick(robotik::RobotContext& p_context, Seconds p_dt) override; // RUNNING/SUCCESS/FAILURE
    void cancel(robotik::RobotContext& p_context) override;                   // safe stop: joints().hold()
    robotik::Status stopping(robotik::RobotContext&, Seconds) override;       // optional: RUNNING keeps the resources until safe
};
// A failing tick: return fail("not_seen", "cube not seen within 2 s");
// code (plugin's own, snake_case) -> blackboard "<skill>.failure"; why -> trace, UI, planner.
// Composite: return status == FAILURE ? fail(m_child.failure()) : status;
```

`RobotContext : CellContext { Robot& robot; }`; `CellContext { Beliefs&
beliefs; Seconds time, dt; span<Robot const* const> robots; Robot*
devices; }` — no simulator, no ground truth. A teammate:
`findRobot(context, id)` / `requireRobot`; `onlyRobot(context)` throws
with several robots. A skill that drives no robot (a belt, a cell camera)
derives from `robotik::CellSkill` and overrides `tick/cancel/stopping` on
`CellContext&`; its `SkillSpec::robot` stays empty and it has no
precondition (`logic_error` otherwise). Example: DualArm `ConveySkill`
(`demos/DualArm/src/Conveyor.hpp`). A robot skill with an empty `robot`
runs on the only robot; with several robots the scheduler throws. Read objects with
`p_context.beliefs.find("cube")` (`observed()`, `position`, `size`,
`confidence`). Reuse inside skills: `MoveTCPSkill(frame = robot.tool(),
target)` + `setGoal(pose)` (IK once per goal), `MoveJointSkill(joint, target)`,
`MoveJointsSkill({{"joint1", 0.5}})`, `HomeSkill(group)`; each takes
`(…, tolerance = 1e-2, speed = SETTLED_SPEED)`: infinity = pass through.
Joints: prefer `joints.requireRevolute("j")` / `requirePrismatic` (typed,
Radians / Length) in a public API; `joints.find("j")` (id, doubles) only inside; `moveTo`, `spin`, `push`, `hasReached(j, tol[, speed])` (also
|velocity| <= SETTLED_SPEED), `hold()`. Path through waypoints:
`MoveTCPSkill::setSettlingSpeed(AngularVelocity(inf), LinearVelocity(inf))` on the inner points (Painter `follow`).
Writes are checked: commanding a joint/pump whose resource another skill
holds throws `std::logic_error` (WriterScope set by the scheduler). A free
resource is writable; a ScenarioLogic that must keep joints takes a lease
(`resources.acquire`) and commands them in a `WriterScope(lease)`.
A `tick` that returns FAILURE is stopped as a cancelled run: `cancel`, then
`stopping` until the hardware is still, then Failed. A model or a search that
lasts longer than a step never blocks `tick`: another thread computes, the two
exchange with `LatestValue`, each answer carries the number of its run and its
time (late or old: dropped), and the skill alone commands
(`tests/Runtime/TestSlowModelSkill.cpp`).
Resumable: a preempted skill (wait = true) starts again from `reset()`:
reset clears all run state, tick reads joints/beliefs now.
Example: `doc/tutorials/HelloWorld/src/WaveSkill.cpp`; bigger: `demos/Painter/src/PainterSkills.cpp`.
Vacuum cup: `isHolding()` is measured (the vacuum), not what is held. The
grasp skill writes what it went to take with `cup->setLabel("red_cube")` once
`isHolding()` is true (`GraspSkill` writes the other object, and fails with
`wrong_object`, when the beliefs show that the cup touches that one); losing
the vacuum clears it. Observers read
`isHolding()` for "hand empty" and `label()` for "holding X". The entity really
held is truth: `SimulatedCell::held(cup)`, for metrics and the simulator only.

## Register (in ScenarioLogic::setup)

One skill for every object, never a loop over the world:

```cpp
skills.add({ .name = "Pour(?cup)", .resources = { { arm } }, .priority = robotik::priority::TASK },
           [this](robotik::Args a) { return std::make_unique<PourSkill>(a[0]); }); // null: cannot serve it
```

A tree, a plan or `skills.obtain("Pour(mug)")` makes `Pour(mug)` once; `find`
looks only among those made. A vacuum cup: `addGripperSkills(skills, robot,
{ .prefix = "left." })` gives `Hover|Reach|Grasp(?object)` and `Release`
(`ObjectSkills.hpp`, with `DetectSkill`, `AboveSkill`, `findGripper`,
`heldObject`): do not write them again in a demo. One name, one run:

```cpp
robotik::SkillSpec d;
d.name = "Wave";                                       // = BT Action name, unique
d.resources = { p_sim.robot().resources().require("arm"),
                p_sim.robot().resources().require("cam", robotik::Access::Shared) };
d.priority = robotik::priority::TASK; // BACKGROUND < EXPRESSIVE < INTERACTION < TASK < OPERATOR < STOP (urgent only)
d.wait = true;             // wait when busy/precondition false (else fail at once)
d.cancellable = true;      // false: neither preempted nor stopped by Mission::stop, only by its author
d.urgent = false;          // true: victims end at once, no stopping phase (built-in Stop)
                           // d.resources: the skill may command these only, a free one too is refused
d.stop_timeout = Seconds(1.0); // longest stopping phase, then forced
d.preconditions = { { "gripper empty", [](robotik::RobotContext const& c) { return ...; } } };
p_sim.skills().add<WaveSkill>(std::move(d) /*, ctor args */);
```

Built-in per simulation: `Home` (needs a `joint_group`), `Stop` (all
actuators, top priority, never ends). Every skill becomes a BT `Action` of
the same name automatically (`registerSkills`). Custom nodes:
`p_mission.factory().registerNode("Dip", []{...})` (see Painter `registerNodes`);
include `RobotIK/Autonomy/Skills/SkillNodes.hpp`, the only header that brings
BlackThorn (others name `bt::` types via `TreeTypes.hpp`; `Mission::status()`
is a `robotik::Status`, `toStatus(bt::Status)` converts).

States: Idle, Waiting, Running, Stopping, Succeeded, Failed, Cancelled.
Reasons: Busy, Queued (another run of the same skill), Preempting (waits for
victims to stop), Unavailable (fault before start), Precondition,
ResourceLost (fault while running, ends at once), Preempted (wait = true:
back to Waiting; else Cancelled), Cancelled, Failed. `--trace` prints them.
Direct use: `RunId run = skills.request(skills.find("Home"))`, `state(run)`,
`cancel(run)` (own run only); `cancelAll(id)` every run of a skill;
`cancelAll()` everything at once. One run per skill, others queued.
Preemption is all or nothing (every holder of every conflict, or none).

## Behavior tree (BlackThorn YAML)

```yaml
BehaviorTree:
  Sequence:
    name: Main
    children:
      - Action: { name: Home }
      - UntilSuccess:            # retry until the fault clears
          attempts: 1000
          child:
            - Action: { name: Wave }
      - Selector:                # fallback: first child that succeeds
          children:
            - Action: { name: Grasp(red_cube) }
            - Action: { name: Home }
```

Nodes: `Sequence`, `Selector` (not "Fallback"), `ReactiveSequence`,
`ReactiveSelector` (re-tick the children before the running one), `Parallel`
(`success_threshold`, `failure_threshold`), `Inverter`, `ForceSuccess`,
`ForceFailure`, `UntilSuccess`/`UntilFailure` (`attempts`), `Repeater`
(`times`), `Action` (`name`). Composites: `children:`; decorators: `child:`
(one-element list). Action maps Waiting/Running/Stopping→RUNNING,
Succeeded→SUCCESS, Failed/Cancelled→FAILURE; leaving a running node cancels
its own ticket only. At the end of a run the node writes `<skill>.state`
(`FAILED`), `<skill>.reason` (`resource lost`, `cancelled`...) and
`<skill>.failure` (code of `fail`, empty unless reason `failed`) on the
blackboard: a condition can tell a fault from a failure, and one failure
from another. `SkillScheduler::failure(RunId)` gives it in C++.

Condition on the beliefs: `Condition: { name: "(approaching ${person})" }`.
A name starting with `(` is compiled at tree load by `Mission::loadTree`
(`registerConditions`, Autonomy/Skills/SkillNodes.hpp) with the belief
vocabulary only (private header src/autonomy/BeliefQueries.hpp): `seen p`,
`person_distance p`, `approach_speed p`, `approaching p`, `heard p id`,
`memory k`, `time`. Typo or truth query (`distance`) = load error.
`${key}` = string on the blackboard each tick (missing key: FAILURE).
Also in the name of an `Action`: `Detect(${object})` (read when the node starts;
default in the `Blackboard:` section, `controller.arguments` in the scenario). Prefer it to
a tree per object.
Reactive behaviors (Half-Life schedules): `ReactiveSelector` of branches,
first = most urgent; `ReactiveSequence [Condition, skills]` stops when the
condition turns false, `Sequence [Condition, skills]` tests it once. Example:
`demos/Reception/scenarios/reception.bt.yaml`. Robot memory:
`Beliefs::remember(k, v)` / `recall(k)`. What a person told:
`Beliefs::learn({ predicate, args, speaker, time })` / `told()` (the planner
reads it as a fact, unless the domain observes the predicate). People: `Beliefs::persons()`,
`approachSpeed`, `floorDistance`. Speak: `Speaker::say` (actuator); hear:
`Microphone::heard()` (sensor, written by the mission).

`Timeout`, `Delay`, `Wait`, `Cooldown` count the clock of the mission: `Mission`
and `PlanExecutor` give the tree their clock (`bt::Tree::clock`), so they
are reproducible. A tree you build yourself keeps the wall clock unless you
call `clock()`.

Faults: declare in scenario `faults:` or experiment `setup: inject_fault`.
No fault code in skills; the tree reacts (retry, fallback, abort).
Verified pattern: `doc/tutorials/HelloWorld/scenarios/skills_retry.bt.yaml`.

## PDDL planner instead of a tree

Scenario `mission: { domain, facts, rules, goals | serve | keep | rest }` (or the
short form `controller.planner` for one goal) + `scenarios/<x>.domain.pddl` + world
`kind:`. Smallest example, 20 lines of C++: `doc/tutorials/Sorter/`.
In `ScenarioLogic::setup`: `p_mission.planning().observe("holding",
robotik::observers::isHolding)` per predicate; ready to use in `Observers.hpp`:
`isHolding`, `isHandEmpty`, `isInside`, `isSeen`. Your own:
`[](CellContext const& c, Args a){ return ...; }`, a `bool` or a `Truth`
(the cell context, `Mission::cellContext()`: name the robot from `a` with
`findRobot(c, a[0])`, or `onlyRobot(c)` for a lone robot; beliefs only; `Truth::Unknown` when not observable), and
`bind("pick", {"Approach({0})", "Grasp({0})"}, {{"color", "{0}"}})` per
action (BT node names; parameters go to the step blackboard). No `bind` when
the action runs the skill of the same name and number of arguments
(`pick_up` -> `PickUp(?cup, ?place)`). An action and its skills in one place, not in
the file: `planning().action({ .name = "pick", .parameters = "?t - toy", .precondition =
{ "(hand_empty)" }, .effect = { "(holding ?t)", "(not (hand_empty))" }, .run = { "Grasp(?t)" } })`
(types, predicates and rules stay in the file). Missing observer/binding/kind → scenario refused with the list. Examples:
`demos/PickAndPlace/src/PickPlacePlanning.cpp`, Painter `registerPlanning`.
A predicate that follows from others: a `:derived` rule in the domain when an
action changes it (planner and robot read the same rule), else a file
`rules: x.pl` (Prolog, optional library) or `planning().derive("full",
[](Facts const& f, Args a){...})` (value of now only). Read a fact with
`Mission::evaluate("(p a)")` / `knowledge()->query(...)`. Give a goal from C++:
`Mission::submit("(on tea table)")` → `Result<GoalId>`, `goalState`, `cancel(id)`,
`cancel()`; any object: `"(on ?cup table)"`, `"(exists (?c - cup) (and (clean ?c) (on ?c table)))"`;
the one that is there now: `"(and (now (on ?c table2)) (on ?c table))"` (asks when several fit);
with types (`Words.hpp`): `on(any<Cup>("c"), table)`; `run(goal, limit)` waits for the end: the only way to give a goal (needs a domain, and no tree nor GRAFCET in
charge). A tree or a GRAFCET reads facts with `controller.knowledge: { domain, facts, rules }`.
Metrics `planner.plans|replans|steps|done`. Details: doc/concepts/08-pddl-planner.md.
`method: pabt` (PA-BT): no search, a reactive tree grows from the goal with
the same observers and bindings (`src/autonomy/Planning/Backchaining.hpp`, private); reads
only plain preconditions, reaches the goal conditions one after the other.

Independent steps run together (`planner.parallel: true`, default): order
from what each end of an action reads/changes + exclusive resources of the
bound skills; durative actions give required concurrency (`over all`).
Several robots: `SkillSpec::robot = "left"`, name skills `left.X(...)`,
bind `"{0}.X({1})"` with the arm as first PDDL argument; observers see the
other robots in `context.robots`; beliefs are in the world frame (bring them
into the base: `context.robot.base().pose.inverse() * p`). Example:
`demos/DualArm/src/ConveyorScenario.cpp`, `TrayScenario.cpp`.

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
  `Status::FAILURE`), a driver's `health()`. Skills and trees are not
  real time yet (same step as the motors, see the page): `fail(code, why)`
  builds strings and is accepted on failure, but a skill's `tick` on the
  success path allocates nothing, so that the decisions can move to their
  own thread later. Throw
  only for a mistake in the code, before the cycle (`require*` at setup).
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
  when a new device or move enters the cycle; `make check-layers`.
- Say what is not real time yet in the header (`Limits:`) and in
  ROADMAP-TEMPS-REEL.md, instead of hiding it.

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
