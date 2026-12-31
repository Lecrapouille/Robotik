# 🎫 The life of a skill run

[⏫ Architecture](README.md)

At a doctor, you take a ticket, you wait for your turn, and an emergency can pass before you. A request for a skill follows the same path. This page follows it from the ticket to its end, and shows what the behavior tree sees.

## 🎟 A ticket for each request

`request(skill)` returns a ticket, a `RunId`: the skill and the number of the request. Each caller follows and cancels its own run only. Before tickets, two callers of the same skill watched the same run, and one could cancel the run of the other.

A skill has one run at a time. A second request waits in a queue, in the order of the requests, with the reason `Queued`. When the current run ends, the next ticket becomes the run of the skill. `cancel(run)` removes a queued ticket at once, and cancels the current run at the next step. `cancelAll(skill)` cancels every run of one skill: the emergency button of the simulator releases its stop this way.

![A requested skill is Waiting, then Running, then Succeeded, Failed, or Stopping then Cancelled; a preempted skill that may wait goes back to Waiting.](../concepts/images/skill-states.svg)

## 🛑 A stop takes time

A cancelled skill does not give its resources back at once: its arm may still move. The scheduler calls `Skill::cancel`, then `Skill::stopping` at each step. The run stays `Stopping`, with its resources, until `stopping` answers something other than `RUNNING`, or until `SkillSpec::stop_timeout`. A forced stop is marked in the trace. The default `stopping` ends at once, so a skill that does not need this phase does not change. A `tick` that returns `FAILURE` takes the same way before the run ends `Failed`: the skill knows that it cannot go on, but a base that drives must still slow down.

Three cases end a run at once, without this phase:

| Case | Why |
|------|-----|
| A lost resource (`ResourceLost`) | The resource is gone; a stopping phase could not use it. |
| `reset()` and `cancelAll()` | A new episode, a new plan or an emergency must not wait. |
| A preemption by an urgent skill (`SkillSpec::urgent`) | The built-in `Stop` must never wait for a slow stop. It also starts when a device failed: a broken gripper is no reason to let the arm move. |

## ✋ Who may end a skill

Four callers want to end a run, and they do not have the same right. The scheduler decides, not the caller:

| Who | Call | A skill with `cancellable = false` |
|-----|------|------------------------------------|
| Its author: the tree leaves the node, the GRAFCET leaves the step, the program cancels its ticket | `cancel(run)` | ends |
| A skill of higher priority that needs its resources | preemption | goes on, the other one waits |
| A person who says stop | `Mission::stop`, which calls `stopAll()` | goes on, even when the tree that asked for it is dropped by the same stop |
| The emergency button of the simulator | preemption by the skill `EmergencyStop` (`SkillSpec::emergency`) | ends at once, whatever its priority |
| A new episode | `reset()`, `cancelAll()` | ends at once |

So a robot that walks keeps its balance when somebody says "stop", whether a tree, a plan, a GRAFCET or a program started it. The emergency button ends the balance too, and the robot may fall: a person chooses it. Neither is a safety function. A real robot needs a button that cuts the power without this code.

After a stop, the robot stays where it is. Its rest state is its home posture, but it does not go there by itself, because a robot that moves just after "stop" is a danger. A person asks for `Home`. Later, the start and stop modes of a [GEMMA](../reference/glossary.md) could name these states: stop asked, emergency, preparation, back to the initial state, rest. `isStopping()` tells whether a cancelled run still moves to a safe state: `robotik::run(host, goal, limit)` waits before it returns, for the runs that stop at that moment (`stopping()`) and not for those that somebody cancels later. Each run has its own limit, `SkillSpec::stop_timeout`. While an operator holds the robot (`Mission::suspend`), no skill advances: `run` returns without this wait, and the skills end when the operator is done.

## 🥇 Preemption: all or nothing

A request of higher priority may take the resources of a lower one, if that one is `cancellable`. This is preemption. The scheduler first finds every holder of every resource in conflict: exclusive owners and shared users. Only when all of them may be preempted does it stop them. If one may not, nobody is stopped, and the request waits. A lease taken outside the scheduler is never preempted.

The order matters. Suppose `Wave` holds the arm and can be preempted, `Hold` keeps the gripper and cannot, and `Grasp` asks for both. A scheduler that stops the holder of the first conflict, then looks at the next one, cancels `Wave` and still cannot start `Grasp`. With two phases, `Wave` goes on and `Grasp` waits for the gripper.

The preempting request waits with the reason `Preempting` while the runs it removes stop. A preempted run that may wait (`SkillSpec::wait`) is not over: it goes back to `Waiting`, at its place in the order, and starts again from `Skill::reset` when its resources come back. So `reset` must clear what a run keeps, and `tick` must read where the robot and the objects are now. A run that may not wait ends `Cancelled` with the reason `Preempted`.

## 🐞 Faults

A fault (`FaultInjector`) makes a resource unavailable, as a broken motor would. Running skills that hold it fail with `ResourceLost`. New requests fail with `Unavailable`. The readings of a sensor carry a `valid` flag that is false during the fault. No skill has special code for faults: the fault is a fact, and the reaction is a decision of the behavior tree.

## 🌳 What the tree sees

A node of a behavior tree answers only `SUCCESS` or `FAILURE`, and many different endings give `FAILURE`. So when a run ends, its node writes `<skill>.state`, `<skill>.reason` and `<skill>.failure` on the blackboard of the tree (its shared notes). A condition of the tree can then tell the cases apart:

| `<skill>.reason` | Meaning |
|------------------|---------|
| `failed` | The skill returned `FAILURE`; `<skill>.failure` gives its code (`not_seen`, `grasp_not_confirmed`), chosen by the plugin. |
| `cancelled` | A caller cancelled the run. |
| `preempted` | A higher priority took a resource, and the run may not wait. |
| `resource lost` | A resource failed during the run. |
| `unavailable` | A resource was failed before the start. |
| `precondition` | A precondition was false, and the run may not wait. |
| `busy` | A resource was held, and the run may not wait. |

A preempted run that may wait gives nothing to the tree: the node stays `RUNNING` while the run waits.

## 🚧 Limits

- One run per skill at a time; the other requests wait.
