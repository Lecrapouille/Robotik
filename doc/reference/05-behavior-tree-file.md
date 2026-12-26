# 🌳 The behavior tree file

[⏫ Reference](README.md)

![The files of a plugin: the behavior tree is framed, among the optional files that a scenario names.](images/files-behavior-tree.svg)

A behavior tree file (`x.bt.yaml`) gives the order of the skills of a mission, and what to do when one fails. A scenario names it in `controller.behavior_tree`, by its path from the root of the plugin. The file is read by [BlackThorn](https://github.com/Lecrapouille/BlackThorn), the behavior tree library of RobotIK; RobotIK adds two kinds of leaves: an `Action` runs a skill, and a `Condition` written in parentheses reads the beliefs of the robot. This page lists the sections, the nodes and what RobotIK adds. Why a tree and how a tick runs: [Skills, the scheduler and behavior trees](../concepts/07-skills-and-behavior-trees.md).

```yaml
# doc/tutorials/HelloWorld/scenarios/skills_retry.bt.yaml
BehaviorTree:
  Sequence:
    name: HelloSkillsRetry
    children:
      - Action:
          name: Home
      - UntilSuccess:
          attempts: 1000
          child:
            - Action:
                name: Wave
      - Action:
          name: Home
```

```yaml
# the scenario that runs it
scenario:
  controller:
    behavior_tree: scenarios/skills_retry.bt.yaml
```

## 📚 The sections

| Section | Required | Holds |
|---------|----------|-------|
| `BehaviorTree` | yes | One node: the root of the tree |
| `Blackboard` | no | Keys and values written on the blackboard (the table of named values that the nodes share) before the first tick |
| `SubTrees` | no | Named trees, run by a `SubTree` node. A `SubTree` node can give parameters to its subtree ([Give arguments to a skill from the tree](../guides/write-tree-nodes.md)) |

A node is a map with one key, its type. A composite takes `children:` (a list), a decorator takes `child:` (a list with one node), a leaf takes neither. Every node can have a `name`, shown in the simulator and in the logs.

## 🌿 The nodes

Each node returns `RUNNING`, `SUCCESS` or `FAILURE` at each tick.

| Node | Kind | Behaviour | Keys |
|------|------|-----------|------|
| `Sequence` | composite | Runs the children in order. Fails as soon as one fails. Succeeds when all succeed | `children` |
| `Selector` | composite | Tries the children in order. Succeeds as soon as one succeeds. Fails when all fail (a "fallback") | `children` |
| `ReactiveSequence` | composite | A `Sequence` that ticks again the children before the running one at each tick: a condition in front of a long skill is checked all the time | `children` |
| `ReactiveSelector` | composite | A `Selector` that tries again the children before the running one at each tick: the first that holds runs, the others stop | `children` |
| `SequenceWithMemory`, `SelectorWithMemory` | composite | A `Sequence` or a `Selector` that does not start again from the first child after a failure or a success | `children` |
| `Parallel` | composite | Ticks all children at each tick, then counts the results | `success_threshold` and `failure_threshold`, or `success_on_all` and `fail_on_all` |
| `Inverter` | decorator | `SUCCESS` ↔ `FAILURE` | `child` |
| `ForceSuccess`, `ForceFailure` | decorator | Always succeeds (or fails) when the child ends | `child` |
| `UntilSuccess` | decorator | Runs the child again until it succeeds | `attempts` (0: forever) |
| `UntilFailure` | decorator | Runs the child again until it fails, then succeeds | `attempts` (0: forever) |
| `Repeat` (or `Repeater`) | decorator | Runs the child `times` times (0: forever) | `times` |
| `Timeout` | decorator | Stops the child and fails when the time is over | `milliseconds` (default 1000) |
| `Delay` | decorator | Waits, then runs the child | `milliseconds` |
| `Cooldown` | decorator | After the child ends, fails at once during the time given | `milliseconds` |
| `RunOnce` | decorator | Runs the child once, then keeps its result | `child` |
| `Action` | leaf | A skill, by its name ([An Action is a skill](#-an-action-is-a-skill)) | `name` |
| `Condition` | leaf | A condition on the beliefs, written as text ([A condition on the beliefs](#-a-condition-on-the-beliefs)), or a C++ condition of a plugin | `name` |
| `Wait` | leaf | Returns `RUNNING` for the time given, then `SUCCESS` | `milliseconds` |
| `SetBlackboard` | leaf | Writes `value` under `key` on the blackboard, then succeeds | `key`, `value` |
| `Success`, `Failure` | leaf | Always succeeds (or fails): a placeholder | — |
| `SubTree` | leaf | Runs a tree of `SubTrees` | the name of the subtree, `parameters` |

Every node and every key, with examples: [the nodes of BlackThorn](https://github.com/Lecrapouille/BlackThorn/blob/master/doc/04-Nodes.md) and [its YAML format](https://github.com/Lecrapouille/BlackThorn/blob/master/doc/03-YAML-Format.md).

`Timeout`, `Delay`, `Cooldown` and `Wait` count the time of the mission: in a simulation, the simulated time. They stop when the run is paused, follow the speed slider, and give the same result headless and in the simulator.

## 🔧 An `Action` is a skill

`name` is the name of a skill registered on the scheduler, parentheses included: `Detect(red_cube)` is the name that the PickAndPlace logic gives to the detection of the red cube. A tick of the node requests the skill:

| State of the run of the skill | The node returns |
|-------------------------------|------------------|
| `Waiting`, `Running` or `Stopping` | `RUNNING` |
| `Succeeded` | `SUCCESS` |
| `Failed` or `Cancelled` | `FAILURE` |

When the run ends, the node writes three keys on the blackboard:

| Key | Value |
|-----|-------|
| `<skill>.state` | `SUCCEEDED`, `FAILED` or `CANCELLED` |
| `<skill>.reason` | Why it ended: `resource lost`, `preempted`… ([What the tree sees](../architecture/09-skill-runs.md#-what-the-tree-sees)) |
| `<skill>.failure` | The code that the skill gave to `fail`, or empty |

### 🔑 Keys in the names

A tree that names `red_cube` serves one cube. A name can hold keys of the blackboard instead, and the same tree serves every object:

```yaml
# demos/PickAndPlace/scenarios/pick_and_place.bt.yaml (excerpt)
Blackboard:
  object: red_cube
  container: box

BehaviorTree:
  Sequence:
    children:
      - Action:
          name: Detect(${object})
      - Action:
          name: Approach(${object})
```

When the node starts, `${object}` takes the value of the key, and the node requests the skill of that name. The run then keeps its skill, even if the key changes. The value comes from, the last one wins:

| Source | Use it for |
|--------|------------|
| the `Blackboard` section of the file | the default value |
| `controller.arguments: { object: green_cube }` in the scenario | the same tree on another object |
| the goal of a [recipe](../concepts/13-roles.md#-recipes-when-somebody-knows-the-way): `achieves: (in ?object box)` | the object that somebody asked for |
| `SetBlackboard`, or a node of the plugin, during the run | an object that the tree chooses |

A `SubTree` gives keys to its subtree with `parameters: { what: "${object}" }`. This value is copied when the tree is built. To give a value that a node writes during the run, use the same key in the subtree: it sees the keys of its parent.

The load checks the names. An action must fit one skill at least, whatever its keys. When the value of the keys is known at the load, the skill must exist. An argument that the tree never uses is an error. If a key has no value during the run, the node fails and writes why under `<name>.failure`, for example `Detect(${object}).failure`.

A plugin can add its own nodes, for example an action that reads a value of the blackboard and gives it to a skill: [Give arguments to a skill from the tree](../guides/write-tree-nodes.md).

## ❓ A condition on the beliefs

A `Condition` whose name is a text in parentheses is compiled by RobotIK. It uses the [notation of the conditions](04-scenario-file.md#-conditions), and reads the beliefs of the robot, never the truth of the simulation:

```yaml
- Condition: { name: "(and (approaching ${person}) (not (memory greeted_${person})))" }
```

| Query | Answer |
|-------|--------|
| `(seen p)` | 1 when the robot saw the person `p` less than `perception.max_age` ago |
| `(person_distance p)` | The distance on the floor from the robot to `p`, in metres |
| `(approach_speed p)` | The speed of `p` toward the robot, in m/s (negative when `p` goes away) |
| `(approaching p)` | 1 when `p` is seen, nearer than 5 m, and comes at 0.25 m/s at least |
| `(heard p id)` | 1 when a microphone of the robot heard the sentence `id` of `p` |
| `(memory k)` | The fact `k` that the robot wrote, 0 when it never wrote it |
| `(confirmed o)` | 1 when the robot is sure the object `o` is there (`perception.tracking: true`); no answer without tracking |
| `(visible o)` | 1 when the robot saw the object `o` less than 0.5 s ago |
| `(located o)` | 1 when the robot knows where `o` is well enough to go to it: confirmed with a doubt below 15 cm (tracking), or seen less than `perception.max_age` ago |
| `time` | The clock of the robot |

`${key}` is replaced by the value of the key on the blackboard at each tick; the condition fails while the key is missing. The mission compiles each text when it loads the tree: a typo, or a query on the truth such as `distance`, is a load error.

## 🐞 Load errors

A tree is read when the run starts. These mistakes stop the load with exit code 1, and the message names the file:

| Mistake | Message |
|---------|---------|
| An `Action` whose name is no skill of the scheduler and no node of the plugin | `Behavior tree '.../skills.bt.yaml': Failed to create Wavee node: Wavee` |
| An `Action` with keys that fits no skill | `Action 'Fly(${where})': no skill has such a name, whatever its keys` |
| A value that gives no skill | `Action 'Go(${where})': there is no skill 'Go(moon)'` |
| An argument that the tree does not use | `the argument 'were' is not used by the tree` |
| A `Parallel` without its thresholds | `Behavior tree '.../skills.bt.yaml': Missing policies or thresholds` |
| A `Condition` text that does not compile, or that asks the truth | the error of the condition |

A key that a node does not use is not an error: BlackThorn ignores it. Check the spelling of `attempts`, `times` and `milliseconds`.

## 🔗 See also

- [A skill and a behavior tree](../tutorials/06-skills-and-a-behavior-tree.md): write a skill and order it in a tree.
- [Skills, the scheduler and behavior trees](../concepts/07-skills-and-behavior-trees.md): why a tree, reactive behaviors, how a tick runs.
- [Recover from a fault](../guides/recover-from-a-fault.md): a tree that waits for a camera to come back.
- [Give arguments to a skill from the tree](../guides/write-tree-nodes.md): a node of your plugin.
