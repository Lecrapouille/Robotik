# 🎬 The story player

[⏫ Reference](README.md)

`robotik-story` plays the [story of a scenario](story-file.md) for another program, for example a bridge to another simulator. The other program owns the world: the time, the robot, the objects. `robotik-story` owns the actors: it says where they are and what they say. The two programs send one JSON object per line: the other program writes on the standard input of `robotik-story`, and reads one answer per message on its standard output.

```bash
make robotik-story
./build/linux-gcc-debug/bin/robotik-story my_package/scenarios/greeter.scenario.yaml
```

The scenario is in a package (a folder with a `plugin.yaml`), as for the other hosts. Only its world, its story and its end (`assertions`, `timeout`, `stop_when`) are read: no physics, no robot runs, no controller. No plugin library is loaded, so a story cannot use the [actions of a plugin](story-file.md#-actions-of-a-plugin). The asset packs of the packages are read, so the world may name a model of another plugin.

## 📨 Messages to robotik-story

| `op` | Keys | What it does |
|------|------|--------------|
| `reset` | `seed`, `time`, `poses`, `values` | Builds the story again and puts the actors where its `poses` place them, else where the world file does. Send it first, and to start again |
| `step` | `time`, `poses`, `values`, `said` | Plays the story from the time of the last message to `time` |
| `conclude` | | Ends the run now: every pending assertion gets its final verdict. The other program sends it when it stops before the scenario ends |
| `quit` | | Ends the program, without an answer. The end of the input does the same |

| Key | Value | Default |
|-----|-------|---------|
| `seed` | Seed of the drawn times and branches of the story | `1` |
| `time` | Time of the world now (s). It never goes back | the last time |
| `poses` | Where the entities of the other program are: `{ "robot": { "position": [x, y, z], "rpy": [r, p, y] } }`, or `quaternion: [w, x, y, z]` instead of `rpy`. The pose of an actor is where it starts, in a `reset` only: after it, the story moves the actor and refuses its pose. An entity without a pose stays where the world file puts it | none |
| `values` | Numbers the conditions of the story read by their name: `{ "visitor_registered": 1 }`. The names sent with `reset` are the only ones the conditions may use. A name in parentheses is the answer of a query that only the other program knows: `{ "(skill_succeeded CheckIn)": 1 }` (see [Conditions](#-conditions)) | none |
| `said` | What the robot said since the last step: `[ { "speaker": "robot", "id": "registered", "text": "...", "to": "woman" } ]`. The story hears it as `(said robot registered)` | none |

```json
{"op": "reset", "seed": 1, "time": 0.0, "poses": {"robot": {"position": [0, 0, 0], "rpy": [0, 0, 0]}}}
{"op": "step", "time": 0.05}
{"op": "step", "time": 12.0, "said": [{"speaker": "robot", "id": "registered", "text": "You are registered.", "to": "woman"}]}
```

## 📬 Answers

Each `reset` and `step` gets one line:

| Key | Value |
|-----|-------|
| `time` | The time of the message |
| `actors` | Each actor: `id`, `position` `[x, y, z]` (m, world frame), `heading` about Z (rad), `shown` (false: it left the world), `clip` and `speed` (the clip to play and the speed of the body, m/s), `speech` (what it says now, empty when it is silent), `expression` and `weight` (its face) |
| `said` | The sentences the actors started since the last answer: `speaker`, `id`, `text`, `to` |
| `log` | The lines of the story since the last answer ("6.40 s woman says ...") |
| `checks` | Each assertion of the scenario: `name`, `phase`, `verdict` (`pending`, `passed`, `failed`), `ok` (passed, or pending and true now), `detail`, `time` |
| `skipped` | The assertions, and the `stop_when`, that read what only a RobotIK mission measures (a metric of a plugin, a query on a simulated robot): `name` and `reason`. They are not judged |
| `outcome` | `running`, or why the run ended: `timeout`, `stop_when`, `assertion_failed` (an assertion with `stop: true`), `concluded` |
| `passed` | `null` while it runs, then `true` when every assertion passed |

The run ends as in the other hosts: the verdicts are then final, and the story goes on playing if the other program sends more steps.

A wrong message gets `{"error": "..."}` and changes nothing; the program goes on. A scenario that cannot be read stops the program with the exit code 1 and a message on the error stream.

## 🐍 Clients in other languages

A client in Python or in another language lives in its own repository: this repository has the C++ only. The Python client is `pyrobotik.story`, in [PyRobotIK](https://github.com/Lecrapouille/PyRobotIK). The messages of this page are the contract between the two programs. `make check-story` plays a short session of the Reception story and checks the answers.

## 🔍 Conditions

The conditions of the story and of the assertions read `time`, the `values` and the [queries of the story](story-file.md#-queries-of-the-story). A query on an entity (`at`, `heading_error`, `said`) reads the poses of the messages; a frame (`visitor.head`) is read as its entity.

A query that is not a query of the story (`(skill_succeeded CheckIn)`, `(skill_started Guide)`) is a query of the other program: the other program runs the robot and its skills, so it knows the answer. `robotik-story` reads it in the `values`, with the term as it is written in the scenario as the name: one space between the words. Until the other program sends it, the answer is 0. A typo in the name of such a query is not found at load: the query stays at 0.

## 🚧 Limits

- The other program chooses the steps: the story is as fine as the messages are frequent (20 per second is enough for people who walk).
- After the `reset`, the poses of the actors are those of the story: an actor that the other simulator pushes does not move in the story.
