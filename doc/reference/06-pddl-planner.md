# 🧠 The PDDL planner: reference

[⏫ Reference](README.md)

![The files of a plugin: the PDDL domain is framed, among the optional files that a scenario names.](images/files-pddl.svg)

A scenario can give a goal instead of a behavior tree. It names a PDDL domain (`x.domain.pddl`, the actions and their effects) and what to reach. The planner finds a plan, runs it as a tree, and plans again when a step fails. This page lists the keys, the metrics, the C++ calls and how to debug a plan. The ideas (observers, bindings, steps that run together) are in [The PDDL planner](../concepts/08-pddl-planner.md).

## 🎛 Where to write it

What the robot knows and how it searches are two groups of keys. A [`mission`](04-scenario-file.md#-mission) has the first one beside its goals, and the second one under `planning:`:

```yaml
mission:
  domain: scenarios/sorter.domain.pddl     # what the robot knows
  rules: scenarios/sorter.pl
  facts: [ (belongs red_brick brick_box) ]
  serve: (sorted ?thing)                   # what you want
  planning:                                # how it searches: optional
    latency: 0.2
    replan: { max: 10 }
```

`controller.planner` is the short form of a mission with one goal. Every key is at the same level:

```yaml
controller:
  planner:
    domain: scenarios/pick_and_place.domain.pddl
    goal: [ (in red_cube box) ]
    replan: { max: 3 }
```

A behavior tree or a GRAFCET takes the first group under `controller.knowledge`: its conditions, the assertions and the language model then read the facts, and nothing plans.

### 📚 What the robot knows

| Key | Default | Meaning |
|-----|---------|---------|
| `domain` | required | The PDDL domain, relative to the package root |
| `facts` | none | True atoms that no observer reads |
| `rules` | none | A file of rules in Prolog (`x.pl`), or a list, that computes predicates of the domain from the others ([Rules in Prolog](#-rules-in-prolog)) |

The older place `mission.planning.domain` (and `facts`, `rules`) still works. Give each key once.

### 🔎 How it searches

| Key | Default | Meaning |
|-----|---------|---------|
| `method` | `search` | `search`: a planner finds the plan; `pabt`: a reactive tree grows from the goal ([Without search: a tree grown from the goal (PA-BT)](../concepts/08-pddl-planner.md#-without-search-a-tree-grown-from-the-goal-pa-bt)) |
| `replan.max` | 3 | New plans allowed after the first one (`pabt`: new tries after a failed action) |
| `replan.delay` | 0.5 | Simulated seconds waited before a new plan |
| `verify` | true | Check the effects of each action on the beliefs. `observed`: an effect counts only when a belief was seen again after the start of the step (a failed grasp is not taken for a held object); `false`: no check |
| `parallel` | true | Run together the steps that do not depend on each other ([Steps that run together](../concepts/08-pddl-planner.md#-steps-that-run-together)); `false` runs the plan step by step |
| `search` | `lama` | Kairos search: `ff`, `lama`, `eager-lama`, `novelty`, `lama-novelty`, `ehc`, `goals` |
| `timeout` | 10 | Wall-clock limit of one search, in seconds |
| `latency` | 0 | Seconds of the mission clock between the request and the plan. The search runs in its own thread and the robot goes on; the plan is used after exactly this time, so a run stays reproducible. 0: the step waits for the plan. Not with `pabt` |
| `background` | false | `true`: a step never waits for the search, and the plan is used when it is found. For a real robot: two runs may differ |

### 🎯 The goal of `controller.planner`

| Key | Default | Meaning |
|-----|---------|---------|
| `goal` | required (or a `dialog` that asks for goals) | A literal, or a list of them to reach together: `(in a b)`, `(not (holding a))`, `hand_empty`. A variable is any object that fits: `(in ?cube b)`, or `(exists (?c - cube) (and (clean ?c) (in ?c b)))` alone. For another formula, name a `:derived` rule ([A goal that names no object](../concepts/08-pddl-planner.md#-a-goal-that-names-no-object)). With `(now ...)`, what is true before says which object: `(and (now (on ?c a)) (in ?c b))` ([Which object](../concepts/08-pddl-planner.md#-the-cup-that-is-on-table-2-which-object)). A variable that `now` does not name does not work with `pabt` |

A scenario has one thing in charge: a `mission`, a `behavior_tree`, a `planner` or a `grafcet`.

Beliefs older than `perception.max_age` (seconds, infinite by default) are unknown to the planner: an observer does not plan on what the robot saw long ago.

## 🎨 What the world file says

Some predicates need no observer and no fact. When the domain declares one of them and nothing else gives it, its value comes from the [world file](02-world-file.md):

| Predicate | True when |
|-----------|-----------|
| `(red ?x)`, `orange`, `yellow`, `green`, `blue`, `purple`, `pink`, `brown`, `black`, `white`, `gray` | the `color` of the entity has this name |
| `(bigger ?x ?y)` | the box around `?x` (`shape.size`) has a larger volume than the one of `?y` |

An entity without `color`, or without `shape`, gives **unknown**, not false: a mug drawn from a mesh may be red. Write its `color` in the world file, beside `model`, to say it.

Each color has one name, from its hue: red below 15° and above 345°, then orange to 45° (brown when it is dark), yellow to 70°, green to 165°, blue to 260°, purple to 300°, pink. A color with little hue is black, gray or white.

Another source always wins: an observer, a `:derived` rule, a rule in Prolog, a fact of the scenario, a person (`ask`), or an action that changes the predicate. A robot that must see the colors has an observer for them. In another language, write a rule: `(:derived (rouge ?x) (red ?x))`.

## 🧮 Rules in Prolog

`rules: scenarios/sorting.pl` computes predicates of the domain. It needs a program linked with `librobotik-prolog`, built when SWI-Prolog is installed (`apt install swi-prolog-nox`, then `make`). `robotik-run`, `robotik-sim` and the C interface link it when it exists. Without it, a scenario with `rules` is refused, and the message says why. When to use a rule, and which kind: [Rules](../concepts/08-pddl-planner.md#-rules-what-follows-from-what-the-robot-knows).

| A rule may read | Value |
|-----------------|-------|
| a predicate with an observer | what the robot sees |
| a predicate of `facts`, or told by a person | true when it is known |
| a color, `bigger` | what the world file says ([above](#-what-the-world-file-says)) |
| `kind(Object, Kind)` | the `kind` of the entity in the world file |
| `is_a(Object, Type)` | the kind, and each type above it in the domain |
| a predicate that the files define | the result of its rules; true also when a fact or a person says it |
| `=`, `\=`, `==`, `\==`, `dif`, `<`, `>`, `=<`, `>=`, `=:=`, `=\=`, `is`, `member/2`, `memberchk/2`, `between/3` | as in Prolog |

The body of a rule takes `,`, `;`, `\+` and `forall/2`. Names are in lower case, as in the PDDL problem.

Three values: a rule that depends on an unknown fact gives unknown, also through `\+` and `forall`. A rule that calls itself ends.

| Load error | Cause |
|------------|-------|
| `x.pl, line 2: unknown predicate insid/2 (known: ...)` | A typo, or a predicate that another rule computes in C++ or in PDDL |
| `the variable B is used once: a typo?` | Write `_B` when it is wanted |
| `no "->": it would decide on what is not known` | Write two rules, one with `\+` |
| `no directive here (:- ...)` | The file holds rules and facts only |
| `'inside' has an observer in the scenario logic` | The robot sees it: a rule cannot say otherwise |
| `the domain has 1 argument(s)` | The number of arguments is not the one of the domain |
| `no rule defines a predicate of the domain` | Every rule is internal to the file |

One predicate may take two million steps of Prolog. Then it is unknown, and `Knowledge::getRuleError()` gives the reason. The limit counts steps and not time, so two computers give the same run.

## 📊 Metrics

| Name | Value |
|------|-------|
| `planner.plans` | Plans made in the run |
| `planner.replans` | Plans made after a problem |
| `planner.steps` | Actions of the current plan |
| `planner.done` | Actions done and checked |

Use them in assertions: `(== planner.replans 0)` says "the first plan was the right one".

## 💻 C++

| Class (header) | Role |
|----------------|------|
| `PlanningDomain` (`RobotIK/Autonomy/Planning/PlanningDomain.hpp`) | What the logic declares: `observe(predicate, observer)`, `derive(predicate, rule)`, `bind(action, nodes, parameters)`, `action({ name, parameters, precondition, effect, run })` (an action and its skills, instead of the file), `ask(predicate, question)`, `offer(predicate)`, `estimate(predicate, work)`. An observer or a rule returns a `Truth` or a `bool` |
| `robotik::observers` (`RobotIK/Autonomy/Planning/Observers.hpp`) | Observers ready to use: `isHolding`, `isHandEmpty`, `isInside`, `isSeen` |
| `KnowledgeSpec`, `PlannerSpec` (`RobotIK/Autonomy/Planning/PlannerSpec.hpp`) | The two groups of keys above, as data |
| `Goal`, `Literal`, `Atom`, `DomainSchema` (`RobotIK/Autonomy/Planning/Pddl.hpp`) | A goal: literals, the type of its variables, and what is true `now` of its objects; `parseGoal(text)` reads one. The symbols, and what RobotIK reads of a domain |
| `PlanningDomain::look("on", "(at {1})")` | The goal that lets the robot see whether `(on ?i ?p)` is true. Used when `(now ...)` describes an object by a fact that is `Truth::Unknown` ([Which object](../concepts/08-pddl-planner.md#-the-cup-that-is-on-table-2-which-object)) |
| `Entity<"cup", Item>`, `Predicate<Item, Place>`, `any<Cup>("c")`, `now(...)`, `&&`, `!` (`RobotIK/Autonomy/Planning/Words.hpp`) | The words of the domain for the compiler: a goal in C++, without a text ([Goals that the compiler checks](../concepts/08-pddl-planner.md#-goals-that-the-compiler-checks)). `PlanningDomain::expect(on, clean)` compares them with the file at the start |
| `Knowledge` (`RobotIK/Autonomy/Planning/Knowledge.hpp`) | What the robot believes, as facts of the domain: `evaluate(literal, context)`, `evaluate(goal, context)`, `query(pattern, context)` (every atom that fits), `query(goal, context)` (every choice of objects that fits all the literals, a `Match` each), `check(literal)`. The planner, the recipes, `keep`, the assertions and the dialog all ask it |
| `InferenceEngine` (`RobotIK/Autonomy/Planning/InferenceEngine.hpp`) | A rule language: `addInferenceEngine(".pl", maker)`. Prolog is in `src/prolog/` |
| `PlanExecutor` (`RobotIK/Autonomy/Planning/PlanExecutor.hpp`) | Reaches one goal at a time: `start(goal, seed)`, `tick(context)`, `stop()`. To read it: `getGoal()`, `plan()`, `done()` (steps finished), `running(step)`, `order()` (what each step waits for), `history()`, `problem(context)` |
| `StepOrder`, `PlanEvent`, `PlanningResult`, `PlanningOptions`, `BackchainTree` (`RobotIK/Autonomy/Planning/PlanTypes.hpp`) | What the planner gives back: the answer of a search, the partial order of a plan, the tree of PA-BT |
| `PlanningEngine`, `orderSteps`, `StepFootprint`, `achievers`, `groundPreconditions` (`src/RobotIK/Autonomy/Planning/`) | Private to the core and its tests: the planner interface (`makeKairosPlanner()`) and the algorithms. No Kairos type leaves `src/RobotIK/Autonomy/Planning/Kairos/` |

A program does not make these classes: the `Mission` has one `Knowledge` and one `PlanExecutor`. It fills `Mission::planning()`, gives goals with `Mission::submit`, reads a fact with `Mission::evaluate("(tidy red_brick)")`, and shows the plan with `Mission::getDiagnostics().planner` ([Goals and facts](api/robotic-cell.md#-goals-and-facts)). A scenario logic reaches them through its `SimulatedMission`.

## 🐞 Debugging

- **Simulator**: the **Planner** panel shares the middle of Mission with Execution graph. It opens by default for a planned scenario. The goal, state, progress and **Replan** stay on top. **Beliefs** and **History** are separate tabs; click the Value column header to show true atoms only. An execution preview stays below both tabs, with a link to the full Execution graph. **Open PDDL files** in History opens the selected plan's texts. **Replan** drops the plan. The same symbolic beliefs are in the **World model** panel of the Autonomy workspace.
- **Texts**: **Plugin → Files → Planner** shows the **Domain**, the generated **Problem**, the planner **Output** and the **Generated tree** of one plan (the last one, or the one picked in History). **Save PDDL** writes all the texts in `planner/<scenario id>/` of the current folder.
- **Headless**: `--trace` prints one line per plan, as in [the tutorial](../tutorials/08-a-planned-pick-and-place.md). The summary line of each run gives the final state of the planner, the number of plans and of replans. `--report r.json` adds a `planner` object to each run:

  ```json
  "planner": {
    "state": "succeeded", "replans": 2,
    "failure": "1. (detect red_cube): skill Detect(red_cube) FAILED (unavailable: wrist_camera)",
    "plans": [
      { "time": 0, "cause": "start", "result": "solved", "expanded": 3,
        "milliseconds": 0.77, "steps": ["(detect red_cube)", "(pick red_cube)", "(place red_cube box)"] }
    ]
  }
  ```

  The object holds the searches of the last goal. A mission with several goals lists all of them, with how each one ended, in `goals`. `milliseconds` is wall-clock time of the search: it changes from one machine to another. Everything else is the same for the same seed.

## 🔗 See also

- [A planned pick and place](../tutorials/08-a-planned-pick-and-place.md): give a goal, read the domain, see the planner plan again after a fault.
- [The PDDL planner](../concepts/08-pddl-planner.md): why and how.
- [Dual arm](../case-studies/dual-arm.md): one plan for two robots, steps in parallel, a temporal domain.
