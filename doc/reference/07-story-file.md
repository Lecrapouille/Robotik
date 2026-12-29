# 🎭 The story of a scenario

[⏫ Reference](README.md)

![The files of a plugin: the story is framed, among the optional files that a scenario names.](images/files-story.svg)

A robot that works among people is tested with people around it. The **story** says what these people do during a run: a visitor walks to the desk, turns to the robot, says why she is here, waits, then goes to the meeting room. A story is data in the scenario file, like the assertions: no C++ moves the people. The idea comes from the storyboard of [ASAM OpenSCENARIO](https://www.asam.net/standards/detail/openscenario/), which tests cars in traffic.

The people are **actors**: entities of type `actor` in the [world file](02-world-file.md#-actors). The story moves them in simulated time. It runs headless too: without a view, an actor is a point that moves, and every condition and assertion works the same. The demo [Reception](../../demos/Reception/scenarios/welcome.scenario.yaml) uses most of the keywords of this page.

```yaml
scenario:
  id: welcome
  world: worlds/hall.world.yaml
  story:
    places:
      counter: [1.6, 0.0]
      meeting_room: [2.0, 6.0]
    variables:
      registered: 0
    events:
      - id: arrive
        actor: woman
        start: (> time 1)
        actions:
          - walk_to: counter
          - turn_to: robot
          - say: { id: hello, text: "Hello, I have a meeting at ten.", to: robot }
      - id: to_meeting
        actor: woman
        after: arrive
        actions:
          - add: { registered: 1 }
          - walk_to: meeting_room
          - hide: true
  assertions:
    - { condition: (said woman hello), eventually: true }
```

## 🗂 The story section

| Key | Value | Default |
|-----|-------|---------|
| `places` | Named points of the floor, `name: [x, y]` or `[x, y, z]` (m, world frame), or `name: { of: entity, at: [x, y] }`: a point that follows an entity, in its frame (x forward, y left), turned by its heading only, such as a spot in front of a robot that moves. Without `at`, the place is where the entity stands, such as a desk whose pose [another simulator](10-external-simulator.md) gives. A target may name them | none |
| `variables` | Story variables and their value at the start, `name: number`. Actions `set` and `add` change them; conditions read them with `(story_var name)` | none |
| `behaviors` | Lists of actions written once, with parameters; an event plays one with `call` ([Behaviors](#-behaviors-written-once)) | none |
| `actors` | What each actor knows, `id: { knows: { name: value } }`, read as `${knows.name}` in its events ([Actors that know](#-actors-that-know)) | none |
| `imports` | `x.story.yaml` files of the package, read first: their places, variables and behaviors | none |
| `events` | The list of events. Their order in the file changes nothing, except which event takes an actor when two start in the same step ([One step, one instant](#-one-step-one-instant)) | none |

## 🎬 Events

An event is a list of actions that one actor plays when a condition becomes true.

| Key | Value | Default |
|-----|-------|---------|
| `id` | Unique name, without space, `(` or `.`. Conditions name it: `(event_done arrive)` | required |
| `for_each` | One event per value: `{ slot: [name, host] }` makes two events, `${slot}` replaced in each, the `id` too ([One event per value](#-one-event-per-value)) | none |
| `actor` | The actor that plays it. Without an actor, the event may only use `wait`, `wait_until`, `set`, `add`, `start`, `stop`, `choose` | none |
| `start` | The condition that starts it ([conditions](04-scenario-file.md#-conditions)) | none: it starts at once |
| `after` | An event or a list of events that must be done (once at least) before it starts | none |
| `delay` | Seconds between the start and the first action | `0` |
| `repeat` | How many times it may run: a whole number (1, 2...), or `forever` | `1` |
| `interrupt` | `true` cancels the event its actor plays at the end of its `delay`, instead of waiting for it | `false` |
| `stop_when` | A condition that cancels it while it runs | none |
| `actions` | The actions, played one after the other ([actions](#-actions)) | required |

### ⏱ When an event starts

An event starts on the **rising edge** of `start`: the condition was false at the step before, and it is true now. A condition that is true at the first step counts as a rising edge. An event without `start` starts at the first step.

A rising edge arms the event. The event then starts as soon as every event of `after` is done and its actor is free. It does not need a new edge for that: `start: (> time 1)` with `after: check_in` starts when `check_in` ends, even at 20 s.

When the event ends and `repeat` allows another run, it waits for the next rising edge of `start`. An event without `start` runs again at once. For example, `repeat: 3` without `start` plays the actions three times in a row.

### 👤 One event per actor

An actor plays one event at a time. When a second event of the same actor starts, it waits until the first one ends (the phase is `pending`). With `interrupt: true`, the second event cancels the first one and starts at once. The first one counts as cancelled: `(event_cancelled e)` becomes true. When the second event has a `delay`, the first one goes on during the delay and is cancelled when the delay ends: "keep on following for 5 s, then stop" is `delay: 5` and `interrupt: true`.

To make an actor do two things at once (walk and talk), put them in one event with [`parallel`](#-several-actions-at-once).

### 🔚 How an event ends

| End | What happens | Counts in |
|-----|--------------|-----------|
| Done | The last action ended | `(event_done e)`, `(event_count e)` |
| Failed | An action passed its `timeout` | `(event_failed e)` |
| Cancelled | `stop_when` became true, another event used `stop`, or an event with `interrupt` took the actor | `(event_cancelled e)` |

A failed event does not stop the run. If a failure must fail the test, write an assertion: `{ condition: (not (event_failed man_queues)), phase: always }`.

### 🕐 One step, one instant

At each step, the story does three things in this order:

1. It decides which events start. Every condition (`start`, `after`) reads the story as it was at the end of the previous step.
2. It settles who takes an actor. When several events of one actor start in the same step, an event with `interrupt` comes first, then the order of the file. One event takes an actor per step; the others wait (`pending`).
3. It plays the actions of the running events.

What an action changes is seen at the next step by the conditions and the queries: an event done, a variable, a sentence, the pose of an actor, a `start` or a `stop` of another event. During a step, `wait_until`, `stop_when` and the `until` of `follow` read the story of the end of the previous step too. So two files that list the same events in another order give the same run. The test `Story.TheOrderOfTheEventsDoesNotChangeTheRun` checks it.

An event reads what it did itself at once: a `walk_to` after a `teleport` starts from the new point, in the same step.

## 🏃 Actions

An action is a map with one keyword. Most keywords have a short form (a value) and a long form (a map).

```yaml
- walk_to: counter                                   # short form
- walk_to: { target: counter, speed: 0.8, timeout: 20 }   # long form
```

A **target** is a place of the story, an entity (`robot`, `desk`, `woman`), a frame of an entity (`robot.tool0`, `woman.head`), or a point `[x, y]`. The story reads the true pose of an entity at each step, so a moving target is followed.

### 🚶 Moves

| Keyword | Short form | Long form keys | Ends when |
|---------|------------|----------------|-----------|
| `walk_to` | a target | `target`, `speed`, `gait`, `distance`, `timeout` | The actor is `distance` from the target. Without `distance`: 0.1 m from a place or a point, 0.8 m from an entity |
| `run_to` | a target | the same; the gait is `run` | the same |
| `follow_path` | a list of targets | `points`, `loop`, `speed`, `gait`, `timeout` | The last point is reached (0.15 m). With `loop: true`, it starts again at the first point and does not end |
| `follow` | a target | `target`, `distance` (default 1.0 m), `beside` (`left` or `right`), `until`, `speed`, `gait`, `timeout` | The condition `until` is true, or `timeout` passed. It walks when the target is 0.25 m farther than `distance`, and stops at `distance`. With `beside`, it keeps to that side of an entity, `distance` away, and looks where the entity looks: a child who holds a hand, seen by a camera in front |
| `turn_to` | a target | `target`, or `heading` (rad, about Z, 0 faces +X) | The actor faces the target within 0.03 rad |
| `teleport` | none | `position: [x, y, z]`, `rpy: [r, p, y]` (or `quaternion`) | At once. Only the yaw of the rotation is used |

`gait` is `walk` (the default) or `run`. The speed is `walk_speed` or `run_speed` of the actor, unless `speed` gives it in m/s.

An actor walks on arcs. It turns at most at `turn_rate`, and on a circle of `turn_radius` at least. While it turns, it slows down to 45 % of its speed, never less. A person does not spin on the spot, and the feet of the model do not slide. Near its goal (closer than two turn radii), it turns at `turn_rate` so that it does not circle round the goal.

For `walk_to`, `run_to` and `follow_path`, a `timeout` passed fails the event. For `follow`, a `timeout` ends the action normally.

### ⏳ Time

| Keyword | Short form | Long form keys | Ends when |
|---------|------------|----------------|-----------|
| `wait` | seconds, or `[min, max]` | none | The time passed. `[min, max]` draws a time from the seed at each run |
| `wait_until` | a condition | `condition`, `timeout` | The condition is true. A `timeout` passed fails the event |

### 💬 Speech, clips and face

| Keyword | Short form | Long form keys | Ends when |
|---------|------------|----------------|-----------|
| `say` | the text | `id`, `text` (a text, or `{ one_of: [texts] }`), `to`, `duration`, `tells`, `asks` | `duration` passed. Without it: one second for 2.5 words, one second at least |
| `play` | a clip role | `clip`, `duration` (default 2 s), `loop` | `duration` passed |
| `expression` | a name | `name`, `weight` in [0, 1] (default 1), `duration` | At once. The face keeps the expression for `duration`, or until the next one when there is no `duration` |

With `text: { one_of: [...] }`, the event draws one sentence each time the action plays, from its own random stream: the same seed gives the same sentence ([Seeds](#-seeds)).

`say` records an **utterance**: who said it, its `id`, the text, whom it was said to, and when. Without an `id`, the id is `<event>_<number of the action>`. While it speaks, the actor plays its `talk` clip and turns to `to`. A view writes the text above the head. `(said woman hello)` is true from the start of the sentence. A robot with a `microphone` hears it when the sentence ends; a robot with a `speaker` adds its own sentences to the same list, so `(said robot hello)` can start an event ([Perceiving people](../concepts/10-perceiving-people.md#-hear-a-perfect-transcript-first)).

### 🗣 What a sentence means

The words of a sentence change from one run to the next ("I am Alice", "My name is Alice Dupont"); what they mean does not. A `say` can write its meaning beside its words. `tells` gives a value per **slot**, and `asks` gives the slots it asks for:

```yaml
- say: { id: hello, to: robot,
         text: "Hello, I am Alice Dupont. I come to see Ms Martin.",
         tells: { name: Alice Dupont, host: Ms Martin } }
- id: tell_time              # an event that answers the question of the robot
  actor: woman
  start: (asked robot time)
  actions:
    - say: { text: "At ten.", to: robot, tells: { time: "10:00" } }
```

A slot is a word of the scenario (`name`, `host`, `time`): the core does not know any. `(told woman time)` and `(asked robot time)` read the meaning, whatever the words. The robot gives the meaning of its own sentences in C++ (`Speaker::Sentence::tells` and `asks`).

The scenario chooses what the microphone of the robot gives ([hearing](04-scenario-file.md#-hearing)): the words only, or the words and their meaning.

A **clip role** names a clip of the model: `play: wave` plays the clip that the `clips:` map of the actor gives for `wave`, or the clip named `wave` when the map has no entry. The story itself chooses the roles `idle`, `walk`, `run` and `talk`. A clip that the model does not have is written once in the terminal, and the actor plays nothing.

An `expression` needs a model with morph targets. The renderer does not read them yet, so a view shows nothing; the query `(expression a name)` works headless.

### 🎚 The story itself

| Keyword | Value | What it does |
|---------|-------|--------------|
| `show` | `true` or `false` | The actor enters or leaves the world. A view hides it; `(shown a)` reads it |
| `hide` | `true` or `false` | The opposite of `show` |
| `set` | `{ variable: number }` | Gives a value to a declared variable |
| `add` | `{ variable: number }` | Adds a number (negative to subtract) to a declared variable |
| `move_object` | `{ object: id, to: target }` | Somebody moves an object of the world, at once. `to` is `[x, y]` (the height stays), `[x, y, z]`, or an entity: the same place on the floor. Only the truth changes: the robot learns it with its sensors. No actor needed |
| `start` | an event or a list | Starts waiting events at the next step, without their `start` condition and without `after`. Their actor must still be free |
| `stop` | an event or a list | Cancels running or pending events, and disarms waiting ones, at the end of the step: they play this step. An event that stops itself stops at once |
| `choose` | a list of `{ weight, actions }` | Draws one branch from the seed, with a chance in proportion to its `weight` (default 1), and plays its actions |

Every action of this table ends at once, and the next action of the event starts in the same step.

### 🔀 Several actions at once

`parallel` plays its branches at the same time. A branch is one action, or a list of actions played one after the other. The `parallel` action ends when every branch has ended. When one branch fails (a `timeout`), the `parallel` action fails at once, and the event fails.

```yaml
- parallel:
    - walk_to: meeting_room
    - say: { text: "Please follow me.", to: visitor }
    - [ { wait: 0.5 }, { expression: smile } ]      # a list: in order
```

The actor has three channels: the **body** (moves, `turn_to`, `play`, `teleport`, `show`, `hide`, and the plugin actions with `needs_actor`), the **voice** (`say`) and the **face** (`expression`). Two branches cannot use the same channel: two moves in two branches are a load error. A `say` next to a branch that uses the body does not turn to whom it speaks, and the walk keeps its clip. The other actions (`wait`, `wait_until`, `set`, `add`, `start`, `stop`) use no channel.

`parallel` does not change the rule "[one event per actor](#-one-event-per-actor)": the branches are part of one event, and the actor plays this event alone.

`race` plays its branches at the same time too, with the same channels, but it ends with the **first branch that ends**: the other branches stop where they are. When this first branch failed, the `race` fails. When two branches end in the same step, the first one in the list wins. The log tells it: `impatient: race won by branch 2`. A visitor who waits to be welcomed, but not for ever:

```yaml
- race:
    - wait_until: (> (story_var welcomed) 0)
    - [ { wait: 15 }, { say: "Is anybody here?" }, { walk_to: door } ]
```

A sentence that a `race` stops stays on the screen until its time is over, as when an event is cancelled.

### 🧩 Actions of a plugin

A plugin may add its own keywords: a belt that jams, a door that opens, a part dropped on a table. Its scenario logic adds them in `setup` with `Mission::addStoryAction`; the story plays them like the actions above. The DualArm plugin adds `jam`, which stops its belt for a time:

```yaml
story:
  events:
    - id: belt_jam
      start: (> time 1)
      actions:
        - jam: 3          # the belt stops for 3 s, then runs again
```

```cpp
// demos/DualArm/src/ConveyorScenario.cpp, in setup
p_mission.addStoryAction(
    { .keyword = "jam",
      .check = [](robotik::ConfigNode const& p_options) -> robotik::Result<void>
      { /* a positive number, or a message */ },
      .play = [this](robotik::CustomStoryAction::Step const& p_step)
      {
          bool const jammed = p_step.elapsed < robotik::Seconds(*p_step.options.asNumber());
          m_conveyor.jam(jammed);
          return jammed ? robotik::StoryOutcome::Busy : robotik::StoryOutcome::Done;
      } });
```

| Field | What it is |
|-------|------------|
| `keyword` | The YAML keyword. It cannot be a built-in keyword, nor be added twice |
| `needs_actor` | `true` when the event must have an `actor:` |
| `check` | Reads the value under the keyword at load, and returns a message when it is wrong. Optional |
| `play` | Called at each step of the action. It gets the world of the story (`StoryWorld`: the time, the poses, the actors), the value under the keyword, the actor (empty for an event of the world), the time since the action began and `first`. It answers `Busy`, `Done` or `Failed` (the event fails) |

An action that needs more of the mission (its cell, its physics) keeps a reference to it in `setup`. The HumanoidWalk café adds `move_cup: { cup: espresso, to: table2 }` (or `to: away`): `play` queues the move, and the logic moves the cup in `simulate`, so the story changes the truth and never the beliefs ([humanoid coffee](../case-studies/humanoid-coffee.md)).

A keyword is checked when the mission is built, after `setup`: a keyword that no logic added is a load error, as a condition with a typo. The action reads no `timeout` key: compare `elapsed` in `play`.

## 📚 Behaviors written once

Ten visitors who come to the desk do the same thing with other words. Write it once in `behaviors:`, and `call` it from each event:

```yaml
story:
  behaviors:
    ask_at_counter:
      parameters: [ id, text ]          # each call gives them
      actions:
        - walk_to: counter
        - turn_to: robot
        - say: { id: "${id}", text: "${text}", to: robot }
  events:
    - id: arrive
      actor: woman
      actions:
        - call:
            behavior: ask_at_counter
            args: { id: hello, text: "Hello, I have a meeting at ten." }
```

- `parameters` is a list of names (each call must give them), or a map of names to their default (`~` for none: the call must give it): `parameters: { at: counter, text: ~ }`. `call: name` alone calls a behavior without arguments.
- `${name}` is replaced by the argument. When the value is only `${name}`, it takes the whole argument: a point `[3, 1]`, a list. Inside a text (`"Hello ${who}"`), the argument must be a text or a number. In a flow map `{ ... }`, put quotes around it (`"${id}"`): the braces are YAML signs there.
- A behavior may call another behavior, but not itself.
- The call is replaced by the actions when the file is read: the run, the log and the queries see the actions only. A message names both: `action 1 (call ask_at_counter), action 3 (say)`. A behavior is read only when an event calls it.

### 🧑 Actors that know

A visitor written once can play several people. `actors:` gives each actor what it knows; its events and the behaviors they call read it as `${knows.name}`:

```yaml
story:
  imports: [ scenarios/hall.story.yaml, scenarios/visitor.story.yaml ]
  actors:
    woman:
      knows:
        name: Alice Dupont
        host: "Ms ${input.host}"            # an input of the scenario
        say_host: [ "I come to see Ms ${input.host}.", "Ms ${input.host}, please." ]
```

```yaml
# scenarios/visitor.story.yaml
story:
  behaviors:
    answer:
      parameters: [ slot ]
      actions:
        - say: { id: "tell_${slot}", to: robot, text: { one_of: "${knows.say_${slot}}" },
                 tells: { "${slot}": "${knows.${slot}}" } }
```

- A value of `knows` is a text, or any value that a whole `${knows.x}` takes (a list of sentences).
- `${knows.x}` reads what the actor of the event knows. In an event without actor, or for a name the actor does not know, it is a load error that lists what the actor knows.
- A name inside a name is replaced first: `${knows.say_${slot}}` becomes `${knows.say_host}`, then its value. A key of a map is replaced too (`"${slot}": ...`).
- The values are replaced when the file is read; story variables stay numbers.

### 🔁 One event per value

An event with `for_each` stands for one event per value, written once:

```yaml
- id: "answer_${slot}"               # answer_name, answer_host, answer_time
  for_each: { slot: [name, host, time] }
  actor: woman
  start: (asked robot ${slot})
  actions:
    - call: { behavior: answer, args: { slot: "${slot}" } }
```

The events are made when the file is read: the run, the log and the queries see `answer_name`, `answer_host` and `answer_time`. With several names, there is one event per combination of their values. Two events with the same id are a load error: put `${name}` in the id. An [assertion](04-scenario-file.md#-one-assertion-for-several-values) takes `for_each` too.

### 📥 Imports

`imports:` reads `x.story.yaml` files of the package before the story. Such a file has a `story:` section with `places`, `variables` and `behaviors`, and no events: what several scenarios of a place share. Reception does it with `scenarios/hall.story.yaml`:

```yaml
story:
  imports: [ scenarios/hall.story.yaml ]   # the places of the hall, ask_at_counter
```

A place, variable or behavior given in two files is a load error. An experiment override changes the scenario file only, not an imported file.

## ❓ Queries of the story

Conditions of the story, `stop_when` and the assertions may ask these queries. The arguments are checked at load: a wrong event, actor or variable stops the load with its name.

| Query | Answer |
|-------|--------|
| `(event_started e)` | 1 when `e` started once at least |
| `(event_running e)` | 1 while `e` waits its `delay` or plays its actions |
| `(event_done e)` | 1 when `e` played all its actions once at least |
| `(event_failed e)` | 1 when an action of `e` passed its `timeout` once at least |
| `(event_cancelled e)` | 1 when `e` was cancelled once at least (`stop_when`, `stop`, `interrupt`) |
| `(event_count e)` | How many times `e` played all its actions |
| `(story_var name)` | The value of a story variable |
| `(said who id)` | 1 when the entity `who` said the sentence `id` |
| `(told who slot)` | 1 when the entity `who` said a sentence that tells `slot` ([What a sentence means](#-what-a-sentence-means)) |
| `(asked who slot)` | 1 when the entity `who` said a sentence that asks for `slot` |
| `(speaking a)` | 1 while the actor `a` speaks |
| `(shown a)` | 1 while the actor `a` is in the world |
| `(actor_speed a)` | The speed of the actor `a` now (m/s) |
| `(expression a name)` | The weight of the expression `name` on the actor `a`, 0 when it has another one |
| `(at a target [tolerance])` | 1 when the entity `a` is within `tolerance` (default 0.5 m) of the target, measured on the floor. The target may be a place |
| `(heading_error a target)` | The angle (rad, in [0, π]) between where the entity `a` faces (its +X axis) and the direction of the target |

`(distance a b)` and the other queries of the world work with actors too ([conditions](04-scenario-file.md#-conditions)).

## 🎲 Seeds

The same seed gives the same story, step for step. The seed draws the times of `wait: [min, max]`, the branches of `choose`, and the `randomize` offsets of the actors in the world file. Each event draws from its own stream, made from the seed and its id: when you add, remove or change an event, the draws of the other events stay the same. An experiment with several seeds therefore plays several variants of one story ([The experiment file](08-experiment-file.md)).

## 📋 What the run reports

`robotik-run --trace` prints the log of the story before the verdicts. The JSON report (`--report`) has it as a `story` list.

```text
  story  1.00 s arrive: started
  story  1.00 s child_follows: started
  story  3.01 s man_queues: started
  story  6.29 s woman says 'Hello, I have a meeting with Ms Martin at ten.' to robot
  story  10.30 s arrive: done
  story  10.30 s check_in: started
  ...
  story  19.23 s man_leaves: chose branch 1
```

From C++, `Mission::story()` gives the `Story`: `log()`, `utterances()`, and the answers of the queries above.

## 🐞 Load errors

Every error names the event and the action, as in `story, event 'a', action 1 (jump): unknown action 'jump' (known: walk_to, run_to, ...)`.

| Message | Cause |
|---------|-------|
| `unknown action 'x' (known: ...)` | A keyword that is not in the tables above, and that the scenario logic did not add. The list has the keywords it added |
| `branches 1 and 2 both use the body of the actor` | Two branches of a `parallel` or a `race` move the actor (or both speak, both use the face) |
| `parallel takes a list of two branches at least` | A `parallel` or a `race` with one branch, or no list |
| `no behavior 'x' (known: ...)` | A `call` of a behavior that no file gives |
| `behavior 'x' needs the argument 'a'` / `has no parameter 'b'` | The `args` of a `call` do not match the `parameters` |
| `'${a}' is no parameter of the behavior` | The actions of the behavior name a parameter it does not have |
| `a behavior that calls itself (a -> b -> a)` | Behaviors that call each other in a loop |
| `place 'x' is given twice (here and in an import)` | The same place, variable or behavior in the scenario and in an imported file |
| `'x' is not a x.story.yaml file` | An import of another kind of file |
| `unknown key 'strat' (did you mean 'start'?)` | A key of an event or of a long form that does not exist |
| `actor 'desk' is no entity of type actor` | `actor:` names an entity that is not an actor |
| `'nowhere' is no place nor entity` | A target that is neither a place nor an entity of the world |
| `repeat is a whole count of 1 at least, or forever` | `repeat: 0`, `repeat: 2.5` or `repeat: -1` |
| `after: a loop that never starts (a -> b -> a)` | Events that wait for each other with `after`, and no `start` action starts one of them |
| `this action needs the 'actor:' of the event` | A move, a `say` or a `play` in an event without actor |
| `variable 'x' is not declared in story.variables` | `set` or `add` on an unknown variable |
| `story, event 'a', start: ...` | The condition does not compile (unknown metric, query or entity) |

## 🔌 Play a story in another program

The `Mission` plays the story of its scenario on its own world. Another program, for example a bridge to another simulator, plays the same story without a mission: it implements `StoryWorld` ([StoryWorld.hpp](../../include/RobotIK/Simulation/Story/StoryWorld.hpp)) and calls `Story::reset` once, then `Story::step` at each step.

| Method of `StoryWorld` | What the story asks |
|------------------------|---------------------|
| `getTime` | The time of the world now |
| `getMetrics` | The values the conditions read at this step |
| `requirePose` | Where an actor, a robot or an object is |
| `placeActor` | Move an actor to a point, with a heading |
| `animateActor`, `showSpeech`, `setExpression`, `setShown` | Show the clip, the sentence, the face, the presence of an actor. Optional: they do nothing by default |

The program compiles the conditions of the story with its own vocabulary (the `p_compile` argument of the `Story` constructor); `storyQueries` ([StoryQueries.hpp](../../include/RobotIK/Simulation/Story/StoryQueries.hpp)) gives it the queries of this page. To tell the robot's sentences to the story, it calls `Story::addUtterance`.

A program in another language, or built with another compiler, plays the whole scenario with RobotIK over a TCP port: [Another simulator](10-external-simulator.md).

## 🚧 Limits

- An actor walks in a straight line to its goal: there is no path planning, so it walks through walls, desks and robots.
- An actor has no physics: a robot passes through it, and a lidar or a contact sensor does not see it.
- A robot hears a perfect transcript: no noise, no missed word.
- The `expression` action has no effect on the picture until the renderer reads morph targets.

See the [Reception scenarios](../../demos/Reception/README.md) for examples.

## 🔗 See also

- [The world file: actors](02-world-file.md#-actors): where the people are declared.
- [The scenario file](04-scenario-file.md): the scenario that holds the story.
- [A robot that talks](../tutorials/11-a-robot-that-talks.md): a visitor of the story talks to the robot.
- [How the robot perceives people](../concepts/10-perceiving-people.md): what the robot sees of the actors.
