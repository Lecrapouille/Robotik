---
name: robotik-skill
description: Write a RobotIK skill (robotik::Skill), register it on the SkillScheduler with resources/priority/preconditions, call it from a BlackThorn behavior tree (.bt.yaml), or make a tree react to faults. Use for skill code, *.bt.yaml files, preemption and fault-recovery questions.
---

# RobotIK skills and behavior trees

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
beliefs; Seconds time, dt; span<Robot const* const> team; Robot*
devices; }` — no simulator, no ground truth. A teammate:
`findTeammate(context, id)` / `requireTeammate`; `onlyRobot(context)` throws
with several robots. A skill that drives no robot (a belt, a cell camera)
derives from `robotik::CellSkill` and overrides `tick/cancel/stopping` on
`CellContext&`; its `SkillSpec::robot` stays empty and it has no
precondition (`logic_error` otherwise). Example: DualArm `ConveySkill`
(`demos/DualArm/src/Conveyor.hpp`). A robot skill with an empty `robot`
runs on the only robot; with several robots the scheduler throws. Read objects with
`p_context.beliefs.find("cube")` (`observed()`, `position`, `size`,
`confidence`). Reuse inside skills: `MoveTCPSkill(frame = robot.getTool(),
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
(`resources.acquire`, owner ANONYMOUS).
Resumable: a preempted skill (wait = true) starts again from `reset()`:
reset clears all run state, tick reads joints/beliefs now.
Example: `doc/tutorials/HelloWorld/src/WaveSkill.cpp`; bigger: `demos/Painter/src/PainterSkills.cpp`.
Vacuum cup: `isHolding()` is measured (the vacuum), not what is held. The
grasp skill writes what it went to take with `cup->setLabel("red_cube")` once
`isHolding()` is true; losing the vacuum clears it. Observers read
`isHolding()` for "hand empty" and `getLabel()` for "holding X". The entity really
held is truth: `RoboticCell::held(cup)`, for metrics and the simulator only.

## Register (in ScenarioLogic::setup)

```cpp
robotik::SkillSpec d;
d.name = "Wave";                                       // = BT Action name, unique
d.resources = { p_sim.robot().getResources().require("arm"),
                p_sim.robot().getResources().require("cam", robotik::Access::Shared) };
d.priority = 100;          // higher admitted first, may preempt (Stop = highest)
d.wait = true;             // wait when busy/precondition false (else fail at once)
d.cancellable = true;      // false: cannot be preempted
d.urgent = false;          // true: victims end at once, no stopping phase (built-in Stop)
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
vocabulary only (private header src/RobotIK/Autonomy/BeliefQueries.hpp): `seen p`,
`person_distance p`, `approach_speed p`, `approaching p`, `heard p id`,
`memory k`, `time`. Typo or truth query (`distance`) = load error.
`${key}` = string on the blackboard each tick (missing key: FAILURE).
Reactive behaviors (Half-Life schedules): `ReactiveSelector` of branches,
first = most urgent; `ReactiveSequence [Condition, skills]` stops when the
condition turns false, `Sequence [Condition, skills]` tests it once. Example:
`demos/Reception/scenarios/reception.bt.yaml`. Robot memory:
`Beliefs::remember(k, v)` / `recall(k)`. People: `Beliefs::persons()`,
`approachSpeed`, `floorDistance`. Speak: `Speaker::say` (actuator); hear:
`Microphone::getHeard()` (sensor, written by the mission).

`Timeout`, `Delay`, `Wait`, `Cooldown` count the clock of the mission: `Mission`
and `PlanExecutor` give the tree their clock (`bt::Tree::clock`), so they
are reproducible. A tree you build yourself keeps the wall clock unless you
call `clock()`.

Faults: declare in scenario `faults:` or experiment `setup: inject_fault`.
No fault code in skills; the tree reacts (retry, fallback, abort).
Verified pattern: `doc/tutorials/HelloWorld/scenarios/skills_retry.bt.yaml`.

## PDDL planner instead of a tree

Scenario `controller.planner` (goal) + `scenarios/<x>.domain.pddl` + world
`kind:`. In `ScenarioLogic::setup`: `p_simulation.planning().observe("holding",
[](CellContext const& c, Args a){ return truth(...); })` per predicate
(the cell context, `Mission::getCellContext()`: name the robot from `a` with
`findTeammate(c, a[0])`, or `onlyRobot(c)` for a lone robot; beliefs only; `Truth::Unknown` when not observable), and
`bind("pick", {"Approach({0})", "Grasp({0})"}, {{"color", "{0}"}})` per
action (BT node names; parameters go to the step blackboard). Missing
observer/binding/kind → scenario refused with the list. Examples:
`demos/PickAndPlace/src/PickPlacePlanning.cpp`, Painter `registerPlanning`.
Metrics `planner.plans|replans|steps|done`. Details: doc/concepts/05-pddl-planner.md.
`method: pabt` (PA-BT): no search, a reactive tree grows from the goal with
the same observers and bindings (`src/RobotIK/Autonomy/Planning/Backchaining.hpp`, private); reads
only plain preconditions, reaches the goal conditions one after the other.

Independent steps run together (`planner.parallel: true`, default): order
from what each end of an action reads/changes + exclusive resources of the
bound skills; durative actions give required concurrency (`over all`).
Several robots: `SkillSpec::robot = "left"`, name skills `left.X(...)`,
bind `"{0}.X({1})"` with the arm as first PDDL argument; observers see the
other robots in `context.team`; beliefs are in the world frame (bring them
into the base: `context.robot.getBase().pose.inverse() * p`). Example:
`demos/DualArm/src/ConveyorLogic.cpp`, `TrayLogic.cpp`.

## C++ comments and headers

Use `//!` for Doxygen comments and `//!<` for trailing member comments.
Keep ordinary comments and separator banners as `//`.
Frame each `//! @file` comment block with `// ` followed by 76 asterisks,
immediately before and after the block.
Leave one blank line between the closing banner and `#pragma once`.

## C++ function separators

In `.cpp` files, put `// ` followed by 77 dashes before each named function
or method definition, above its attached comments. Keep lambdas unchanged.
After editing C++ sources, run the [separator script](../../../scripts/add_cpp_separators.py)
on the files you changed, from the repository root:

```bash
python3 scripts/add_cpp_separators.py path/to/file.cpp
python3 scripts/add_cpp_separators.py --check path/to/file.cpp
```

Requires Python 3 and Universal Ctags with JSON support (`universal-ctags`
on Debian). Directory arguments recurse, excluding `external/` and `build/`.
The script keeps existing separators and can run again without adding duplicates.
Review macro-generated definitions manually.
