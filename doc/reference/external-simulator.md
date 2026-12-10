# 🌐 Another simulator

A scenario whose physics is `backend: external` is played with another simulator (Gazebo, a game engine): that simulator owns the physics and the time, RobotIK runs the scenario on what it sends. The robot, the props and the story are those of the world file and of the scenario; the story moves the actors, the assertions are judged, the beliefs are fed, as with MuJoCo ([Another simulator](scenario-file.md#-another-simulator)).

The two programs talk over a TCP port, one JSON object per line: the other simulator sends a message, RobotIK answers it.

## 🔌 Hosts

```bash
robotik-run my_package/scenarios/greeter.scenario.yaml --external 7600   # without a window
robotik-sim my_package/scenarios/greeter.scenario.yaml --external 7600   # to watch it
```

The host listens on the port (`0`: one the system chooses, printed on the error stream: `listening on port 41234`) and plays the messages of one client at a time. `robotik-run` ends when the client sends `quit` or leaves; it then prints the report and exits with 0 when every assertion passed, 2 otherwise. The scenario is in a package (a folder with a `plugin.yaml`); a package of scenarios only needs no library ([plugin.yaml](plugin.md)).

`robotik-sim` shows the run as the other simulator plays it: the robot where it is, the actors, their sentences, the assertions, the timeline. The messages set the pace; the toolbar shows "External simulator". When the run ends, a window gives the verdict (passed or failed, why the run ended, the assertions passed) and whether the other simulator ended its session; robotik-sim stays open to look at the run until you close it, and a new client starts with a `reset`. With `--exit-with-client`, robotik-sim instead exits when the other simulator ends its session (`quit`, or it leaves), as `robotik-run`: with 0 when every assertion passed, 2 otherwise.

`robotik-run` also plays the runs of an experiment this way, one after the other on one connection ([Runs of an experiment](#-runs-of-an-experiment)).

`make check-external` plays a scenario of the tests this way and checks the answers, then an experiment of two runs, and its first run again.

## 📨 Messages to RobotIK

| `op` | Keys | What it does |
|------|------|--------------|
| `reset` | `seed`, `poses`, `joints`, `values` | Starts the episode again, on what the message sends; the clock starts at 0. Send it first, and to start again |
| `step` | `time`, `poses`, `joints`, `values`, `said` | Plays the scenario from the time of the last message to `time` |
| `conclude` | | Ends the run now: every pending assertion gets its final verdict. Send it when the other simulator stops before the scenario ends |
| `runs` | | Lists the runs, without opening any ([Runs of an experiment](#-runs-of-an-experiment)) |
| `next` | `index` | Records the run in progress and opens the next one, or the run of `index` ([Runs of an experiment](#-runs-of-an-experiment)) |
| `quit` | | Ends the session, without an answer |

| Key | Value | Default |
|-----|-------|---------|
| `seed` | Seed of the episode: the drawn times and branches of the story | the seed of the run: of the scenario, of `--seed` or of the experiment |
| `time` | Time since the `reset` (s). It always moves forward | |
| `poses` | Where the entities are: `{ "robot": { "position": [x, y, z], "rpy": [r, p, y] } }`, or `quaternion: [w, x, y, z]` instead of `rpy`. A robot: its base. A body: where it is now. A prop or an actor: where it starts, in a `reset` only; after it, the story moves the actors. A name the world does not have is ignored: the other simulator may send all its models | where the world file puts them |
| `joints` | The joints of a robot: `{ "robot": { "joint1": 0.3 } }`, angles (rad) or lengths (m). A joint never sent keeps its position | |
| `values` | The metrics of `physics.metrics` and the answers to the queries of `physics.queries`, by the term of the query: `{ "visitor_registered": 1, "(skill_succeeded CheckIn)": 1 }`. One space between the words of a term, as written in the scenario | 0 |
| `said` | What a robot said since the last step: `[ { "speaker": "robot", "id": "registered", "text": "...", "to": "visitor" } ]`. The robot says it with the `speaker` of the world file, so the story hears it as `(said robot registered)` | |

```json
{"op": "reset", "seed": 1, "poses": {"robot": {"position": [0, 0, 0]}, "visitor": {"position": [0.5, 5, 0], "rpy": [0, 0, 3.14]}}}
{"op": "step", "time": 0.05, "poses": {"robot": {"position": [0.01, 0, 0]}}}
{"op": "step", "time": 12.0, "said": [{"speaker": "robot", "id": "registered", "text": "You are registered.", "to": "visitor"}]}
```

## 📬 Answers

Each `reset`, `step` and `conclude` gets one line:

| Key | Value |
|-----|-------|
| `time` | Time of the scenario (s) |
| `actors` | Each actor: `id`, `position` `[x, y, z]` (m, world frame), `heading` about Z (rad), `shown` (false: it left the world), `speed` (m/s), `speech` (what it says now, empty when it is silent) |
| `said` | The sentences the actors started since the last answer: `speaker`, `id`, `text`, `to` |
| `log` | The lines of the story since the last answer |
| `checks` | Each assertion of the scenario: `name`, `phase`, `verdict` (`PENDING`, `PASS`, `FAIL`), `ok` (passed, or pending and true now), `detail`, `time` |
| `outcome` | `running`, or why the run ended: `timeout`, `stop condition`, `assertion failed`, `interrupted` (after a `conclude`) |
| `passed` | `null` while it runs, then `true` when every assertion passed |

The run ends as with MuJoCo: the verdicts are then final, and the story goes on playing if the other simulator sends more steps.

A wrong message gets `{"error": "..."}` and changes nothing: a step refused does not move the time.

## 🔁 Runs of an experiment

```bash
robotik-run my_package/experiments/greeter.experiment.yaml --external 7600
```

The other simulator plays every run of the experiment on one connection: it sends `next`, prepares its world for the run it is told, plays it with `reset`, `step` and `conclude`, then sends `next` again. `next` answers the run, or `{"run": null}` when every run was played:

```json
{"run": {"index": 0, "count": 6, "case": "greeter", "scenario": "greeter", "seed": 1, "inputs": {"approach": "front", "host_ready": "true"}}}
```

| Key | Value |
|-----|-------|
| `index`, `count` | Rank of the run (from 0) and number of runs |
| `case` | Id of the case in the experiment; `default` for a scenario |
| `scenario` | Id of the scenario (its `id:`) |
| `seed` | Seed of the run; a `reset` without `seed` keeps it |
| `inputs` | The value of each input of the scenario, as text, defaults included: what the other simulator sets up (who is ready, where the visitor comes from) |

`runs` lists the runs before any is played, so that the other simulator shows them or chooses some: `{"runs": [{"index": 0, "count": 6, "case": "greeter", "scenario": "greeter", "seed": 1, "inputs": {"approach": "front"}}, ...]}`. No run is opened yet: `seed` is `null` when the run takes the seed of its scenario, and `inputs` holds only the values the run gives, the others take their default.

`next` with an `index` opens that run, again when it was played already: the other simulator plays the runs it chooses, in its order, and plays a failed run again. The next `next` without `index` opens the run that follows it. An `index` that is not the one of a run, or a run that does not open, gets `{"error": "..."}`.

A run is recorded at the next `next`, at `quit` or when the other simulator leaves, each time it is played; a run it never asked for is recorded as not played, an error, unless the other simulator asked for a run by its `index`: it chose its runs, and the report holds only those it played. A run that cannot be opened is recorded with its error, and `next` answers the following one. A client that sends a `reset` without `next` plays the first run, as with a scenario; with a scenario, `next` answers its single run. `--only-failed`, `--keep-failures` and `--report` work as without `--external`. `robotik-sim` plays one scenario: `runs` lists its run, `next` answers it, then `{"run": null}`; `next` with `index` 0 answers it again.

## 🚧 Limits

A C++ transport can report a lost connection with `ExternalWorld::setHealth(robot, {false, reason})`.
The runtime then fails that robot's actuator resources through `RobotBackend::getHealth()`.
An external world starts healthy; `clear()` also clears the reported failures.
The TCP message format above does not expose this C++ health API.

The MicroDuck plugin has a [Pollen transport](../../demos/MicroDuck/README.md#-control-the-official-pollen-simulator) that uses this backend.
It connects directly to Pollen rather than through `--external`.

- The other simulator chooses the steps: the scenario is as fine as the messages are frequent (20 per second is enough for people who walk).
- Nothing is simulated in RobotIK: a range sensor sees nothing, a force sensor measures nothing, a gripper welds nothing.
- A prop moves only at a `reset`: during the run, the other simulator moves the bodies.
