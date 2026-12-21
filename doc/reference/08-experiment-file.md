# 🧪 The experiment file

[⏫ Reference](README.md)

![The files of a plugin: the experiment is framed, at the top; it names the scenarios it runs.](images/files-experiment.svg)

One run proves little: the cube was at one place, the seed gave one noise. An experiment file (`x.experiment.yaml`) runs one scenario many times: cases that change keys of the scenario or of its world (overrides), several seeds, and cases built from the inputs of the scenario. It is at the top of the files of a plugin, beside `plugin.yaml`, and gives one verdict for all its runs. Why families of runs: [Many runs from one scenario](../concepts/02-worlds-scenarios-experiments.md#-many-runs-from-one-scenario).

HelloWorld ships `experiments/hello.experiment.yaml`:

```yaml
experiment:
  id: hello_experiment
  seeds: [1, 2]

  cases:
    - id: wave
      scenario: scenarios/wave.scenario.yaml

    - id: skills
      scenario: scenarios/skills.scenario.yaml

    # Same scenario, the arm in fault for one second, and another strategy:
    # a behavior tree that retries Wave. The assertions do not change.
    - id: skills_arm_fault
      scenario: scenarios/skills.scenario.yaml
      controller: { behavior_tree: scenarios/skills_retry.bt.yaml }
      setup:
        - inject_fault: { resource: arm, at: 1.0, action: disable }
        - inject_fault: { resource: arm, at: 2.0, action: restore }

  evaluation:
    assertions:
      - { condition: (joint_limits_respected robot), phase: always }
    metrics: [ time ]
```

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/HelloWorld/experiments/hello.experiment.yaml \
    --report hello.json
```

```text
[PASS] wave                     seed=1      controller succeeded at 6.01 s  time=6.01
[PASS] wave                     seed=2      controller succeeded at 6.01 s  time=6.01
[PASS] skills                   seed=1      controller succeeded at 4.67 s  time=4.67
[PASS] skills                   seed=2      controller succeeded at 4.67 s  time=4.67
[PASS] skills_arm_fault         seed=1      controller succeeded at 6.43 s  time=6.43
[PASS] skills_arm_fault         seed=2      controller succeeded at 6.43 s  time=6.43
hello_experiment: 6/6 runs passed
```

| Key | Role |
|-----|------|
| `seeds` | Each case runs with each seed. Without a list, each scenario keeps its own seed |
| `world` | Replaces the world of every scenario |
| `cases[].overrides` | Changes applied to the files **before** they are read (see below) |
| `cases[].controller` | Replaces the strategy of the scenario |
| `cases[].setup` | Faults added to those of the scenario |
| `cases[].inputs` | Values of [inputs](04-scenario-file.md#-inputs) of the scenario, `{ name: value }`; the others keep their default |
| `cases[].generate` | Makes one case per combination of the values of the inputs ([Generated cases](#-generated-cases)) |
| `regressions` | A `x.regressions.yaml` file: runs that failed once, played first ([Play the failures again](#-play-the-failures-again)) |
| `evaluation.assertions` | Added to the assertions of each scenario |
| `evaluation.metrics` | Values read at the end of each run (same syntax as conditions) |

**Overrides** use dotted paths, starting with `world.` or `scenario.`. In a list, a segment names the element with this `id` (or this index):

```yaml
    - id: wide_layout
      scenario: scenarios/pick_and_place.scenario.yaml
      overrides:
        world.entities.red_cube.randomize: { x: [-0.05, 0.05], y: [-0.05, 0.05] }
        scenario.timeout: 90
```

A case is a **variant**, not a change of the previous case: each run reads its files again and rebuilds its world. Several seeds of one case start from the same world, reset.

The JSON report has, for each run: case, scenario, seed, outcome, time, perception mode, metrics, and every assertion with its verdict, value, bound and time. `estimated_limits` lists the joints (`robot.joint`) whose acceleration and jerk were estimated from their speed, because the world file gives no [`joints:` values](02-world-file.md#-entities) for them; the console prints the same list after the result of the run.

## 🧮 Generated cases

A scenario with [inputs](04-scenario-file.md#-inputs) has many variants. `generate:` makes the cases from the inputs, instead of one case written per variant:

```yaml
cases:
  - id: wave_family
    scenario: scenarios/wave.scenario.yaml
    inputs: { mode: fast }                     # fixed: not generated
    generate: { strategy: pairwise, samples: 2 }
```

| Key of `generate` | Values | Default |
|-------------------|--------|---------|
| `strategy` | `all`: every combination. `pairwise`: every pair of values of two inputs in one run at least. `random`: `count` drawn runs | `all` |
| `samples` | How many values `all` and `pairwise` take of an input that takes any number (`uniform`, `normal`, `range` without `step`). A `range` without `step` gives evenly spaced values, the bounds included; `uniform` and `normal` draw them | required for these inputs |
| `edges` | `true` adds the bounds of a `uniform` input, and the mean ± 2 sigma of a `normal` input | `false` |
| `count` | How many runs `random` draws | required for `random` |
| `seed` | Seed of the draws (not of the runs) | `0` |

The inputs that the case gives in `inputs:` keep their value. The other inputs vary: a `one_of` takes its values, a `range` with a `step` takes every step. The [constraints](04-scenario-file.md#-inputs) of the scenario remove the combinations they refuse. `all` and `pairwise` look at 20000 combinations at most.

Each generated case is named by its values, names sorted: `wave_family[limit=6,mode=slow,noise=0.585184]`. The same file gives the same cases. `robotik-run` says what it made, and the text report ends with the coverage, which shows where the failures gather:

```text
wave_family: 16 combinations, 2 refused by the constraints, 8 cases (pairwise)
...
coverage: value (runs, failed)
  limit:  5 (3, 3)  6 (2, 2)  7 (2, 0)  8 (2, 0)
  mode:  fast (6, 4)  slow (3, 1)
not applicable in 6/11 runs: (> time 1)
```

The pairwise choice is greedy: it takes, one after the other, the valid combination that covers the most pairs not covered yet. It does not always find the smallest set, but it gives the same set each time. A fault that needs three values together can stay unseen: use `all` on these inputs.

A failed generated run is kept in the regressions under the id of its family (`wave_family`) with all its values, so it is played again even when the generation changes.

## 🔁 Play the failures again

An experiment of many runs is slow. When three runs fail, you fix the code, then you want to play these three runs, not the whole experiment. A run is known by its case, the values of its inputs and its seed: the JSON report writes all three, and `--only-failed` reads them back.

```bash
robotik-run experiments/reception.experiment.yaml --report r.json      # 3 runs fail
robotik-run experiments/reception.experiment.yaml --only-failed r.json  # the 3 runs only
```

The report must be one of this experiment, and its cases must still exist: the message says when not.

A failure found once must not come back unseen. Give the experiment a regressions file, and add `--keep-failures`:

```yaml
experiment:
  id: hello_experiment
  regressions: experiments/hello.regressions.yaml
```

```bash
robotik-run experiments/hello.experiment.yaml --keep-failures
```

```text
regressions: 2 run(s) added to .../experiments/hello.regressions.yaml
```

```yaml
# Runs that failed once. robotik-run plays them before the other runs of
# the experiment; --keep-failures adds the new failures.
regressions:
  - { case: "skills_arm_fault", seed: 1, inputs: {} }
  - { case: "skills_arm_fault", seed: 2, inputs: {} }
```

Each run of this file is played before the other runs of the experiment, with its own seed (`--seed` does not change it). `--keep-failures` does not add a run that the file already has. The file may be missing until the first failure.

`robotik-run` writes the file next to the experiment it plays, often the copy in `build/`. Copy the file into the sources of the package and add it to git: `make` copies it to `build/` again, and the failures stay tested.

## 🌱 Seeds and reproducibility

![One seed gives a stream to the world, the faults, each sensor and the scenario logic.](images/seed-streams.svg)

Same scenario, same seed: same run, up to rounding. A noise-free channel draws no random number, so turning off the noise of one sensor does not change the others.

## 🔗 See also

- [Getting started](../tutorials/01-getting-started.md#-run-an-experiment): run an experiment.
- [Recover from a fault](../guides/recover-from-a-fault.md): compare a robot with and without a fault.
- [Design a scenario](../guides/design-a-scenario.md): the inputs of a scenario and the experiment that plays them.
