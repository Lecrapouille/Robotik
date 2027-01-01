# 🌳 Skills, the scheduler and behavior trees

[⏫ Concepts](README.md)

Lesson 4 of [Your first plugin](../tutorials/04-your-first-plugin.md) showed a skill called by a behavior tree. This page explains the three pieces, how they talk, and how to write your own. Skills are the lowest of the [decision layers](README.md#-decide-what-to-do): the planner of the next page and the language model of the page after it both end in skills.

The one sentence to remember:

> **The behavior tree decides *what* to do next. The scheduler decides *if it can run now*. The skill knows *how* to do it.**

![The behavior tree requests a skill, the scheduler starts and ticks it, the skill commands the robot API.](images/tree-scheduler-skill-robot.svg)

## 🔧 What is a skill?

A skill is **one capability** of the robot: `Home`, `MoveJoint`, `Detect`, `Grasp`, `FollowLine`. It can be very small (move one joint) or bigger (`Pick` = detect, approach, reach, grasp, lift).

A skill is **not a thread**. It is an object with a `tick` method, called once per simulation step until it returns `SUCCESS` or `FAILURE`. Hundreds of skills can exist without one thread each.

```cpp
class Skill
{
public:
    virtual void prepare(Robot const&);                            // once, when the skill is added
    virtual void reset();                                          // a new run starts
    virtual Status tick(RobotContext& p_context, Seconds p_dt) = 0; // one step of work
    virtual void cancel(RobotContext& p_context);                   // ask for a safe stop
    virtual Status stopping(RobotContext& p_context, Seconds p_dt); // RUNNING until safe
};
```

| Method | Called | Your job |
|--------|--------|----------|
| `prepare(robot)` | Once, when the skill is added to the scheduler | Find the joints and the links by name, take the memory. The runs then start without a search |
| `reset()` | Each time the skill starts | Clear the state of the last run |
| `tick(context, dt)` | Each step while running | Command the robot a little; return `RUNNING`, `SUCCESS` or `FAILURE` |
| `cancel(context)` | When cancelled, preempted, or a resource is lost | Ask for a safe state (hold the joints, open the gripper...) |
| `stopping(context, dt)` | After `cancel`, each step while the run is `Stopping` | Return `RUNNING` until the hardware is safe; the default stops at once. Skipped after a lost resource or an urgent stop |

A tick that fails returns `fail("grasp_not_confirmed", "suction holds nothing after 2 s")`: a short code for the tree and words for a person (`SkillFailure`).

A skill sees only the `RobotContext`:

```cpp
struct CellContext                             // what every skill of the cell sees
{
    Beliefs& beliefs;                          // what the robot believes about the objects
    Seconds time{};                            // clock of the cell at the start of the tick
    Seconds dt{};                              // duration of the tick
    std::span<Robot const* const> robots{};      // every robot of the cell, read only
    Robot* devices = nullptr;                  // the devices fixed to the cell, if any
    std::string_view id{};                     // id of the cell (world file)
    Seconds time_of_day{};                     // the hour, for a story or a dialog
};

struct RobotContext: CellContext
{
    Robot& robot;                              // the robot this skill drives
};
```

There is **no simulator in there**. A skill cannot tell MuJoCo from a real robot, and it cannot read the ground truth. This is on purpose: the same skill must work on a real robot.

### 🧰 Built-in skills

| Skill | Class | Notes |
|-------|-------|-------|
| `Home` | `HomeSkill` | Added by every simulation that has a `joint_group` actuator. Moves the joints to `home`. One per robot, `left.Home`, when the world has several |
| `Stop` | `StopSkill` | Added by every simulation. Reserves **all** actuators with the highest priority and holds the joints: an emergency stop. It never ends by itself (always `RUNNING`). One per robot, `left.Stop`, when the world has several |
| — | `MoveJointSkill(joint, target)` | One joint to an angle |
| — | `MoveJointsSkill(posture)` | Several joints: `JointPosture{ .angles = { { "joint1", 0.5_rad } } }` (angles for the joints that turn, `.lengths` for those that slide) |
| — | `MoveTCPSkill(frame)` + `setGoal(pose)` | A frame to a pose (IK once per goal): a joint move. Useful **inside** your own skills |
| — | `MoveLinearSkill(frame, pose)` + `setGoal(pose)` | A frame to a pose on a straight line, planned before the arm moves ([Joint and linear moves](06-joint-and-linear-moves.md)) |

| — | `DetectSkill(object)` | Waits until a sensor sees an object |
| — | `AboveSkill(object, clearance)`, `GraspSkill(object)`, `ReleaseSkill()` | A vacuum cup above an object or on it, then the vacuum on, then off (`ObjectSkills.hpp`). `addGripperSkills(skills, robot)` adds them for every object: `Hover(?object)`, `Reach(?object)`, `Grasp(?object)`, `Release` |

`ApproachSkill`, which also reaches into an open box, is in `demos/PickAndPlace/src`.

## 📝 Register a skill: `SkillSpec`

A skill is added to the scheduler with a description:

```cpp
// in ScenarioLogic::setup(robotik::Simulation& p_mission, ...)
robotik::ResourceManager const& resources = p_mission.cell().robot().resources();

robotik::SkillSpec grasp;
grasp.name = "Grasp(red_cube)";                       // unique; also the BT action name
grasp.resources = { resources.require("arm"),
                    resources.require("gripper"),
                    resources.require("wrist_camera", robotik::Access::Shared) };
grasp.priority = robotik::priority::TASK;             // higher runs first, may preempt
grasp.wait = true;                                    // wait while busy (default)
grasp.cancellable = true;                             // may be preempted (default)
grasp.preconditions = {
    { "gripper is empty",
      [](robotik::RobotContext const& c) { return !gripperHolds(c); } } };

p_mission.skills().add<robotik::GraspSkill>(std::move(grasp), /* constructor args */ "red_cube");
```

Do this in `ScenarioLogic::setup`. The simulation then makes every skill a behavior tree action with the same name.

| Field | Meaning |
|-------|---------|
| `name` | Unique name. The behavior tree calls the skill by this name |
| `resources` | What the skill holds for its whole run. `Exclusive` (default) or `Shared` |
| `priority` | Who asks, by name ([below](#-who-asks-the-priority)). Higher first. A higher-priority request may **preempt** a running skill |
| `wait` | `true`: wait while a resource is busy or a precondition is false. `false`: fail at once |
| `cancellable` | `false` for a skill that only its author may end, such as the balance of a walking robot: neither a higher priority nor `Mission::stop` ends it. The tree, the GRAFCET or the program that asked for it still can |
| `urgent` | `true` for a skill that stops a robot (`Stop`): the skills it preempts end at once, without their stopping phase, and a failed resource does not refuse it |
| `emergency` | `true` for the emergency button (`EmergencyStop`): it also ends the skills that are not `cancellable`. A walking robot may fall |
| `stop_timeout` | Longest stopping phase (1 s by default); after it the run ends anyway, and the trace says the stop was forced |
| `preconditions` | Conditions checked before the start. The text is shown when the skill is blocked |
| `robot` | Id of the robot the skill drives (`left`). The skill gets the `RobotContext` of that robot. Empty: the skill drives no robot (a belt) and reads the shared beliefs, or it drives the robot of a cell that has one |
| `description` | What the skill does, for a person: "Go back to the rest pose." A skill with a description can be asked for by a person ([below](#-what-a-language-model-sees)) |
| `keywords` | Words that start the skill at once, without the language model ("stop"); needs a `description` |

### 🥇 Who asks: the priority

A priority is a number, and two plugins that choose 100 and 150 alone give an order that nobody decided. So write a name of `robotik::priority`. It says who asks:

| Name | Value | Who asks |
|------|-------|----------|
| `BACKGROUND` | 0 | Nobody: what the robot does when it is free, such as the eyes that follow a person. The default |
| `EXPRESSIVE` | 25 | A gesture that shows something: a wave, a laugh |
| `INTERACTION` | 50 | An exchange with a person: a sentence, a question |
| `TASK` | 100 | The work: grasp, carry, drive, `Home` |
| `OPERATOR` | 200 | The person who runs the robot, now: a button of a panel |
| `STOP`, `EMERGENCY` | 1000, 2000 | `Stop` and `EmergencyStop` |

A number between two names is accepted: `priority::TASK + 1` passes before the other tasks, and the simulator shows `task + 1`. A skill that is not `urgent` cannot reach `STOP`: `add` throws, because nothing may refuse a stop.

The trace of a run (`--trace`) names both sides of a conflict: `preempted: robot.arm, by Grasp` for the skill that lost the arm, `busy: robot.arm, held by Grasp` for the one that waits.

### 📦 A name for several resources

A skill that carries needs the arm and the gripper. Give them one name in the world file, in the robot: `groups: { arm_and_gripper: [arm, gripper] }`. In C++, `requireAll` takes names of resources and of groups:

```cpp
carry.resources = resources.requireAll({ "arm_and_gripper", "m1" });
```

The group is not a resource. The skill holds the arm and the gripper, so it conflicts with a skill that holds the arm alone.

### 🧩 One skill for every object

A cell with four cubes and two boxes would need a loop over the objects, and one skill for each. Write one instead, with a variable in its name, and a function that makes the skill for the objects it gets:

```cpp
skills.add({ .name = "Grasp(?object)", .resources = { { cup } } },
           [](robotik::Args p_args)
           { return std::make_unique<robotik::GraspSkill>(p_args[0]); });
```

Nothing is made at that moment. When a tree, a plan or a program asks for `Grasp(red_cube)` the first time, the scheduler makes the skill and keeps it: from then on it is a skill as any other, with its state and its trace. The function may return null for an object that the skill cannot serve; the name is then unknown.

A person or a tree writes the name with the objects. A program does the same with `skills.obtain("Grasp(red_cube)")`, which returns its id. `skills.find` looks among the skills that exist already, and makes nothing.

### 👥 Several robots

In a world of several robots ([Several robots](../reference/02-world-file.md#-several-robots)), each skill drives the robot of its `robot` field: `p_context.robot` is that robot. Name the skills after the robot (`left.Hover(p3)`), so that a behavior tree or a planner binding (`"{0}.Hover({1})"`) picks the right one. From `demos/DualArm/src/ConveyorScenario.cpp`:

```cpp
// left.Hover(?object), left.Reach(?object), left.Grasp(?object), left.Release
robotik::addGripperSkills(skills, robot, { .prefix = robot.id() + "." });
```

- The resources are shared by the robots: a skill may hold an arm of each (a move of both arms at once).
- `p_context.robots` lists every robot: a skill reads what the others measure of themselves (joints, tool pose), as a real cell shares it on its network. The drill of the DualArm tray follows the tool of the carrying arm this way. Command another robot only with its resources held.
- The beliefs are in the world frame: bring them into the base of your robot with `toBase(p_context, belief)`.
- A skill that names no robot runs on the only robot of the cell; with several robots, the scheduler throws. No robot is implicit.

### 🏭 Skills of the cell

A belt that carries a part between two arms belongs to neither of them. Such a skill derives from `CellSkill` and gets the `CellContext`: the beliefs, the time, the robots (read only) and the devices of the cell, with no robot. `CellSkill` stands beside `Skill`, not below it, so a method with a robot does not exist there. It leaves `robot` empty and has no precondition. From `demos/DualArm/src/Conveyor.hpp`:

```cpp
class ConveySkill final: public robotik::CellSkill
{
public:
    robotik::Status tick(robotik::CellContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::CellContext& p_context) override;
};
```

The planner, its observers and the conditions of a tree read the same context (`Mission::cellContext()`). Why: [Cells and factories](11-cells-and-factories.md).

## 🔒 Resources

A resource is a part of the robot that skills must share: an actuator or a sensor. Each actuator and each sensor of the world file is a resource **with the same name**: `arm`, `gripper`, `wrist_camera`.

![Grasp reserves the arm and the gripper (exclusive) and the camera (shared); LookAround reserves the head camera (shared).](images/skill-resources.svg)

- `Grasp` and `LookAround` can run **at the same time**: no conflict.
- `MoveArm` (arm) and `Grasp` (arm) **cannot**: the second one waits, or fails, or preempts the first (if its priority is higher).
- Two skills can share a camera stream (`Shared`).

In the simulator, the **Timeline** panel (Mission workspace, under the scene, full width) draws one row per skill, grouped by robot when there are several: blue when it waits (the text says for which resource), orange when it runs, green when it succeeded, red when it failed, grey when it was cancelled. Hover a phase to read why and how long; click it to keep its details on the line under the rows. By default the window of time follows the present and keeps its width (**Follow**); **Whole run** shows it from the start. The wheel zooms, a drag or Shift+wheel moves in time, a double-click follows the present again. The row **Resources** says who holds what now; click it to get one row per resource: orange when a skill holds it, blue when skills share it, red when it is in fault. Small marks under the times of the ruler show the plans, the steps of the plan that end, the faults, the failures of the tree and the verdicts of the assertions (the lines of the **Events** tab without the skills); hover one to read it. The simulation cannot go back: the mouse on a past time only reads what ran then, on the line under the rows. The **Resources** panel is one table: who holds each resource, who needs it, its fault; tick one or more resources, give a duration (ever: until you restore them), then press *Inject*.

## 📅 The scheduler

`SkillScheduler` is the referee. It does not know how to move an arm. It knows **if and when** a skill may run.

At each update it:

1. stops the runs that lost a resource (fault), and the cancelled runs;
2. admits waiting requests by priority, if resources and preconditions allow;
3. preempts lower-priority skills when needed;
4. ticks the running skills.

![A requested skill is Waiting, then Running, then Succeeded, Failed, or Stopping then Cancelled; a preempted skill that may wait goes back to Waiting.](images/skill-states.svg)

| `SkillState` | Meaning |
|--------------|---------|
| `Idle` | Never requested since the last reset |
| `Waiting` | Requested, not started (busy resource, false precondition, or another run of the same skill) |
| `Running` | Holds its resources, ticked each update |
| `Stopping` | Cancelled or preempted, keeps its resources until `Skill::stopping` says it is safe |
| `Succeeded` / `Failed` / `Cancelled` | End of the run |

`SkillReason` says why: `Busy`, `Queued`, `Preempting`, `Unavailable`, `Precondition`, `ResourceLost`, `Preempted`, `Cancelled`, `Failed`. `--trace` prints them:

```text
  0.01 s  Wave  FAILED (resource lost: arm)  (0.99 s)
  1.02 s  Wave  FAILED (unavailable: arm)  (0 s)
```

Each `request` returns a ticket (`RunId`): read the state of your run and cancel it with that ticket, so you never cancel the run of another caller. A preempted skill with `wait = true` waits for its resources again and starts again from `reset()`. A skill that commands an actuator held by another skill throws `std::logic_error`. The reasons for these rules, and the stopping phase, are in [Resources and arbitration](../architecture/08-resources.md).

### 📅 Use the scheduler without a tree

The tree is only one client of the scheduler. A test, a GUI button or an RL policy can use it directly:

```cpp
robotik::SkillScheduler& skills = simulation.mission().skills();
robotik::SkillId const home = skills.find("Home");
robotik::RunId const run = skills.request(home);
while (skills.state(run) != robotik::SkillState::Succeeded)
{
    simulation.step(Seconds(0.01));          // the simulation updates the scheduler
}
```

This is what the **Home** menu of HelloWorld does.

## 🌳 Behavior trees

A behavior tree is the **mission logic**. RobotIK uses [BlackThorn](https://github.com/Lecrapouille/BlackThorn). Trees are YAML files ([The behavior tree file](../reference/05-behavior-tree-file.md)), named in the scenario:

```yaml
scenario:
  controller:
    behavior_tree: scenarios/skills.bt.yaml
```

Each tick, the tree is evaluated from the root. Each node returns `RUNNING`, `SUCCESS` or `FAILURE`.

### 🔧 An `Action` is a skill

```yaml
- Action:
    name: Wave
```

A tick of this node **requests** the skill `Wave` and returns:

| State of its run | Node returns |
|------------------|--------------|
| `Waiting`, `Running` or `Stopping` (a preempted run that waits included) | `RUNNING` |
| `Succeeded` | `SUCCESS` |
| `Failed` or `Cancelled` | `FAILURE` |

Each node has its own ticket: two nodes of the same skill make two runs, one after the other. When the tree leaves the node while it is running (for example a parent gives up), only the run of this node is cancelled.

When the run ends, the node writes `Wave.state`, `Wave.reason` and `Wave.failure` on the blackboard of the tree (`FAILED`, `resource lost` and an empty failure, for example). A condition of the tree can read them to react to a fault and not to a failure, and to tell one failure of the skill from another (the code the skill gave to `fail`). The list of reasons is in [What the tree sees](../architecture/09-skill-runs.md#-what-the-tree-sees).

### 🌿 The main nodes

A tree has three kinds of nodes. A composite has several children and decides in which order they run: a `Sequence` runs them one after the other and stops at the first failure; a `Selector` tries them one after the other and stops at the first success (a "fallback"). A decorator has one child and changes its result or its repetition: `UntilSuccess` tries again, `Timeout` gives up after a time, `Inverter` swaps success and failure. A leaf does the work: an `Action` runs a skill, a `Condition` reads the beliefs. Every node and its keys are in [The behavior tree file](../reference/05-behavior-tree-file.md#-the-nodes).

Composites take `children:`, decorators take `child:` (a list with one node):

```yaml
BehaviorTree:
  Sequence:
    name: PickAndPlace
    children:
      - Action:
          name: Home
      - UntilSuccess:
          attempts: 1000
          child:
            - Action:
                name: Detect(red_cube)
      - Selector:
          children:
            - Action:
                name: Grasp(red_cube)
            - Action:
                name: Home          # grasp failed: go back home (and the Sequence fails)
```

> **Time in trees.** BlackThorn's `Timeout`, `Delay`, `Wait` and `Cooldown` count **simulated time**: the simulation gives its clock to the tree. They stop when the run is paused, follow the speed slider, and give the same result in headless and in the simulator. Example: fail a grasp that takes more than 3 simulated seconds:
>
> ```yaml
> - Timeout:
>     milliseconds: 3000
>     child:
>       - Action:
>           name: Grasp(red_cube)
> ```

### ⚡ Reactive behaviors

A robot among people must change what it does when the world changes. A visitor comes in while the robot answers another one; a person goes away before the end of the greeting. A state machine for this grows with every pair of situations. The AI of the game Half-Life (1998) solved it with *schedules*: short lists of tasks, each with a priority and the conditions that stop it. A behavior tree gives the same thing with four nodes, and the [scheduler](#-the-scheduler) does the rest:

| Half-Life | RobotIK |
|-----------|---------|
| A schedule and the conditions that stop it | A `ReactiveSequence` whose first child is a `Condition` |
| The priority of the schedules | The order of the children of a `ReactiveSelector`: the first is the most urgent |
| A task | A skill |
| Two characters that want the same thing | Two skills that want the same [resource](#-resources): the scheduler chooses by priority |
| The schedule played when one fails | A `Selector`, and `<skill>.failure` on the blackboard |
| The memory of the character | The beliefs (`Beliefs`) and the facts the robot wrote (`Beliefs::remember`) |

A `Condition` named by a text in parentheses reads the beliefs of the robot, never the truth of the simulation. The text uses the [notation of the conditions](../reference/04-scenario-file.md#-conditions), with queries on the beliefs: `(seen p)`, `(approaching p)`, `(heard p id)`, `(memory k)` and a few others ([A condition on the beliefs](../reference/05-behavior-tree-file.md#-a-condition-on-the-beliefs)).

`${key}` in the text is replaced by the value of the key on the blackboard at each tick; the condition fails while the key is missing. The mission compiles each text when it loads the tree: a typo, or a query on the truth such as `distance`, is a load error.

Choose the composite by what must stop the behavior. A `ReactiveSequence` reads its condition at each tick and cancels the skill as soon as the condition is false. A `Sequence` reads it once, at the start, and plays to the end. The reception robot of `demos/Reception` uses both: the greeting starts when a person comes, and it does not stop when the person stops walking.

```yaml
- ReactiveSelector:
    children:
      - Sequence:
          name: Greet a person who comes
          children:
            - Condition: { name: "(and (approaching ${person}) (not (memory greeted_${person})))" }
            - Action: { name: Say(hello) }
            - Action: { name: Remember(greeted) }
      - Sequence:
          name: Show the way
          children:
            - Condition: { name: "(and (heard ${person} question) (not (memory answered_${person})))" }
            - Action: { name: Say(toilets) }
            - Action: { name: Remember(answered) }
```

There is no global state such as "greeting" or "walking". Two behaviors that use different resources run at the same time under a `Parallel`: the head of the reception robot follows the person while its voice speaks. The full tree is `demos/Reception/scenarios/reception.bt.yaml`. From C++, `registerConditions` (`Autonomy/Skills/SkillNodes.hpp`) adds the same nodes to any factory.

## ⚙ How RobotIK runs one tick

The sections above say what each part does. This section says in which order the code calls them in one step, and why. It is useful when you debug a tree that seems one step late, or when you write a new kind of controller.

`Mission::update` decides first and moves after. The tree does not call the skills: it only asks the scheduler, and the scheduler calls the skills. So one class alone gives and takes the resources.

```mermaid
sequenceDiagram
    participant M as Mission::update
    participant T as Tree (BlackThorn)
    participant A as Action node (SkillNodes)
    participant S as SkillScheduler
    participant K as Skill
    participant R as RoboticCell
    M->>M: update the beliefs (detections), set the time of the contexts
    M->>T: tick()
    T->>A: tick()
    A->>S: request(skill), first tick only: keeps the RunId
    A->>S: state(run)
    A-->>T: RUNNING, SUCCESS or FAILURE
    M->>S: update(cell context, robot contexts)
    S->>S: cancel, end safe stops, fail runs that lost a resource
    S->>S: admit the waiting runs by priority, preempt if needed
    S->>K: tick(context) for each running skill
    K-->>S: Status (the skill wrote joint targets)
    M->>R: step(dt): write, physics, read, sense
```

| Class | Header | Its job in the tick |
|-------|--------|---------------------|
| `Mission` | `Mission/Mission.hpp` | chooses the controller (planner, tree or GRAFCET), then updates the scheduler, then moves the team |
| `bt::Tree` | BlackThorn, hidden behind `Autonomy/Skills/SkillNodes.hpp` | evaluates the nodes from the root |
| the `Action` and `Condition` nodes | `Autonomy/Skills/SkillNodes.hpp` | turn a node into a request, and a PDDL condition into a read of the beliefs |
| `SkillScheduler` | `Autonomy/Skills/SkillScheduler.hpp` | holds the runs, the resources and the priorities; ticks the skills |
| `Skill` | `Autonomy/Skills/Skill.hpp` | computes the commands from its `RobotContext` |

### ⏱ Why a result is seen one step later

The tree ticks before the scheduler. A run requested in this step is admitted and ticked in the same step, but the node reads its state before that. So the node sees `SUCCESS` one step after the skill finished. At 100 steps per second this is 10 ms. The order is on purpose: all the requests of one step are known before the scheduler admits any of them, so the priorities decide, not the order of the nodes in the file.

### 🗃 How the scheduler stores the runs

The scheduler numbers the skills when you add them (`SkillId`) and keeps one array per field: the state, the reason, the priority, the order of the request, the cancel flag. The `RunId` that a node keeps is a ticket: it tells this run from an older run of the same skill, so a node can only cancel its own run. The arrays are sized when the skills are added. After the first steps, an update reuses the same memory.

### 🚧 Limits of the tick

- `Mission::update` with a clock that did not move skips the decision part: the tree is not ticked, the team still steps.
- The real-time witness (`make rt-witness`) counts the allocations of the robot step only. The tree, the scheduler and the skills are not counted yet. A skill should still not allocate on its success path ([Real-time design](../architecture/14-the-real-time-core.md)).
- The planner is a controller like the tree, but it can search for a long time inside one step ([The PDDL planner](08-pddl-planner.md#-how-robotik-implements-the-planner)).

## 💬 Where the planner and dialog fit

You can write a tree yourself or give the [PDDL planner](08-pddl-planner.md) a goal. The planner uses the robot’s beliefs to choose actions. The executor builds a tree to run them.

![A request becomes a goal. The planner chooses actions, the tree handles a failed grasp and the skills control the gripper.](../images/decision-layers.svg)

A [dialog tool](09-talking-to-the-robot.md) can also start a skill directly. For example, the `home` tool requests `Home` without a plan. The scheduler still checks the resources the skill needs.

### 🗣 What a language model sees

A language model does not read your C++. It reads a short text: the list of the things that a person may ask for, and what the robot believes. RobotIK writes this text from the data that you give to the skills, so the skills and the text cannot disagree.

A skill is offered to a person only when its `SkillSpec` has a `description`. The skill `Home` becomes the dialog tool `home`, with this description as the text that the model reads:

```cpp
skills.add<robotik::HomeSkill>(robotik::SkillSpec{
    .name = "Home",
    .description = "Go back to the rest pose.",   // the model reads this
    .keywords = { "home" } });                     // this word starts it without the model
```

A skill without a description, such as `Transit(red_cube)`, is a step inside a plan: a person cannot ask for it, and the model does not see it. The `keywords` start the skill at once when a sentence holds one of them, without a call to the model: a "stop" never waits for a network.

The model also gets the activity of the robot: the skills that run, the last ones that ended, the goal and the steps of the plan. It is the same scheduler state that the Timeline shows. `robotik-run x.scenario.yaml --tools` prints the whole text. [Talking to the robot](09-talking-to-the-robot.md) explains the conversation, and the goals of the planner that a person may ask for ([The PDDL planner](08-pddl-planner.md#-what-a-language-model-sees)).

Why keep the tree when a planner exists? A plan is ideal; the world is not. `MoveTo(box)` can fail because something blocks the path, the grasp slipped, or a sensor failed. The tree reacts: retry, fall back, re-plan, abort.

A skill is also a **slot**, not one implementation: `Reach(target)` can be done with IK, with a motion planner, or with a learned policy. The scenario and the tree do not change. A vision-language-action model (VLA), which reads the images and a sentence and gives joint commands, fits in this slot too: the walks of HumanoidWalk and MicroDuck are ONNX policies inside a skill.

A small network answers within a step, so `tick` calls it. A VLA needs a tenth of a second or more, often on another computer. A `tick` that waits for it stops the whole robot. Four rules keep the robot in charge:

- **Another thread computes.** `tick` publishes what the robot measures and reads the last answer, with a [`LatestValue`](../../include/RobotIK/Common/LatestValue.hpp) each way. It never waits. An answer holds several commands, which the skill plays while the next answer is computed.
- **The skill alone commands.** The thread of the model never writes a joint: only the skill holds the lease of the arm.
- **An answer has the number of its run and the time of its question.** The skill drops the answer of a run that is over, and fails when the last answer is too old. A server that answers two seconds after a stop moves nothing.
- **Something else judges.** The model says that it has finished; the beliefs say whether the goal is reached. A role with `planner.verify: observed` accepts only what was seen.

The test [TestSlowModelSkill.cpp](../../tests/Runtime/TestSlowModelSkill.cpp) is such a skill, with a model of ten lines in place of the network.
