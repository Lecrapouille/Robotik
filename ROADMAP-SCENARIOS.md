# 🎲 Roadmap: scenario families

What is missing to test many variants of one scenario without one file per
variant. One line per step: tick it, or remove it, in the commit that does
it. Done work is in the git history and the documentation, not here.

The rule for every item: the core stays agnostic. "Visitor", "slot" or
"appointment" are never keywords of the core; they are behaviors and
parameters of `demos/Reception/`, written with the generic keys below. The
same keys serve PickAndPlace (cube position x fault time x noise), DualArm
(jam time x jam length) and FactoryLine (belt speed x arrival rate).

## 🧩 The problem and the idea

A scenario file is one path, with the verdict written for this path. A
reception dialogue multiplies the paths: what the visitor says first
(nothing, the name, the name and the host and the time), when the visitor
arrives (early, on time, late), whether the host is here. One file per path
does not scale: the number of files is the product of the choices.

Esterel solves the same problem for programs: you write small processes in
parallel, and the compiler builds their product. The test tools of Lustre
(Lurette and its language Lutin, Verimag) and the coverage-driven
verification of chips (Specman, then OpenSCENARIO 2.0) apply it to tests.
Write four things apart, each once, and let RobotIK build the product:

| Part | Says | Written as |
|------|------|------------|
| Inputs | What changes from one run to the next, and its limits | `inputs:` and `constraints:` of the scenario |
| Environment | How the people react to the robot, whatever the inputs | story events that react (`start` + `repeat: forever`), expanded by `for_each` |
| Oracle | What must hold, as a function of the inputs | assertions with `when:` and `response:` |
| Choice of runs | Which combinations of inputs to play | `generate:` of an experiment case |

## 🎯 The target

What the Reception package writes when the phases below are done. The
values of the inputs replace `${input.x}` before the file is read, as an
override does today: a generated run is one concrete scenario, and the run
report keeps its values.

```yaml
# scenarios/check_in.scenario.yaml
scenario:
  id: check_in
  inputs:                                    # one value each per run
    says_first: { one_of: [nothing, name, name_host, all] }
    arrival:    { range: [-1200, 2400], step: 600 }   # s from the meeting
    host_here:  { one_of: [true, false] }
  constraints:
    - (implies (input says_first nothing) (>= (input arrival) 0))
  clock: { time_of_day: "09:40" }
  hearing: { fidelity: meaning }             # the robot gets the slots
  story:
    imports: [ scenarios/visitor.story.yaml ]
    actors:
      woman: { knows: { name: Alice Dupont, host: Ms Martin, time: "10:00" } }
    events:
      - id: arrive
        actor: woman
        start: (> time (+ 1200 (input arrival)))
        actions:
          - call: { behavior: introduce, args: { level: "${input.says_first}" } }
      - id: "answer_${slot}"                 # 3 events after the load
        for_each: { slot: [name, host, time] }
        actor: woman
        start: (asked robot ${slot})
        repeat: forever
        actions:
          - say: { tells: { "${slot}": "${knows.${slot}}" },
                   text: { one_of: "${phrasings.${slot}}" } }
  assertions:
    - for_each: { slot: [name, host, time] }
      response: { trigger: (asked robot ${slot}), then: (told woman ${slot}), within: 5 }
    - { condition: (said robot registered), eventually: true,
        when: (and (input host_here true) (<= (input arrival) 900)) }
    - { condition: (said robot host_absent), eventually: true,
        when: (input host_here false) }
```

```yaml
# experiments/reception.experiment.yaml
experiment:
  id: reception
  regressions: experiments/reception.regressions.yaml   # played first
  cases:
    - id: check_in
      scenario: scenarios/check_in.scenario.yaml
      generate: { strategy: pairwise, edges: true, seeds: [1, 2] }
```

```bash
robotik-run .../experiments/reception.experiment.yaml --report r.json
robotik-run .../experiments/reception.experiment.yaml --only-failed r.json
robotik-run .../scenarios/check_in.scenario.yaml --input arrival=600 --input host_here=false
```

## 🕐 1. One instant per step (fix first)

Generated runs compose events written apart: their result must not depend
on the order of the events in the file. Two faults today, seen in
`src/RobotIK/Mission/Story/Story.cpp`:

- `Story::step` reads `completions` and the owner of an actor while it
  changes them, in the order of `m_events`. An event that ends in a step
  lets a later event of the list start in the same step; an earlier event
  sees it one step later.
- `Story::fire` with `interrupt: true` cancels the event of the actor at
  once, before the `delay` of the new event (`escort_pause` stops `follow`
  5 s too early).

- [x] Split `Story::step` in phases: read the metrics and the state of the
      events at the start of the step (a copy of `completions`, `starts`,
      owners), decide every start on this copy, settle the conflicts on one
      actor (rule: `interrupt` first, then the order in the file, written
      in the log), then play the actions. A change made in a step is seen
      by the starts of the next step.
- [x] `interrupt` takes the actor at the end of the `delay`, not at the
      start. Update `escort_pause` if its timing changes.
- [x] Test in `tests/Scenario/TestStory.cpp`: two stories with the same
      events in another order give the same log; an `interrupt` with a
      `delay` lets the old event play during the delay.
- [x] doc/reference/story-file.md: a section "One step, one instant".

## 🎛 2. Inputs of a scenario

- [ ] `inputs:` in `Scenario.cpp`: `one_of` (texts, numbers or booleans),
      `range` + `step`, `uniform: [min, max]` and `normal: { mean, sigma }`
      (drawn from a stream of the seed named after the input). Without a
      choice from outside, an input takes its first value (`one_of`), its
      `min` (`range`) or a draw: the file runs alone.
- [ ] Substitution of `${input.x}` in every text of the scenario and of its
      story, before they are read; the code of `${name}` in
      `StoryReader.cpp` (behavior arguments) is shared, not copied. An
      unknown input is a load error that names it.
- [ ] Queries: `(input x)` is the number of a numeric input;
      `(input x value)` is 1 or 0 for a `one_of` input (no text compare in
      `Common/Condition`). Also published as metrics for the report.
- [ ] `constraints:`: conditions on inputs only, checked at load; a set of
      values that breaks one is refused with the constraint.
- [ ] `implies` in `Common/Condition` (`(implies a b)` = `(or (not a) b)`),
      usable everywhere.
- [ ] `robotik-run --input x=v` (repeat it), and in the simulator: a field
      per input in the scenario panel.
- [ ] Run report (`RunReport.cpp`): the values of the inputs, text and JSON.
- [ ] Tests: `TestScenario`/`TestExperiment` fixtures with inputs; refused
      constraint; unknown `${input.y}`.
- [ ] doc/reference/scenario-file.md: section "Inputs".

## ✅ 3. Assertions that depend on the inputs

- [ ] `when:` on an assertion: a condition judged at the end of the run.
      When it is false, the verdict is `not applicable` (new
      `Check::Verdict`), shown apart from `pass` in the text and JSON
      report: "the vanish never happened" is not "the robot handled it".
- [ ] `response: { trigger, then, within }`: each rising edge of `trigger`
      opens a deadline; `then` must become true before it. The first late
      response is kept (time of the trigger, delay). A deadline still open
      at the end fails, unless `open_at_end: skip`. This is the observer of
      Esterel and Lustre: it does not know the path of the run.
- [ ] `for_each` on an assertion, expanded at load (same code as 5.3).
- [ ] Tests in `TestAssertions.cpp`: `when` false → not applicable; two
      triggers, one late response; open deadline at the end.
- [ ] doc/reference/scenario-file.md, "Moments" and "Assertions".

## 🔁 4. Play the failures again

- [ ] The JSON report of an experiment writes, for each run, the case id,
      the values of the inputs and the seed: enough to play it alone.
- [ ] `robotik-run x.experiment.yaml --only-failed r.json`: plays only the
      runs that failed in `r.json`, with the same values and seeds.
- [ ] `regressions: x.regressions.yaml` in an experiment: a list of
      `{ case, inputs, seed }` played before the other runs, kept in git.
      `--keep-failures` adds the new failures to it (no duplicate).
- [ ] Tests in `TestExperiment.cpp`; doc/reference/experiment-file.md.

## 🧮 5. Generate the runs

- [ ] `generate:` on an experiment case: `strategy: all | pairwise |
      random`, `count` (random), `edges: true` (add the bounds of each
      `range`), `seeds`. `uniform` and `normal` inputs need `samples: n`
      for `all` and `pairwise`. The constraints remove the cases they
      refuse, and the report counts them.
- [ ] Pairwise: a greedy algorithm (every pair of values of two inputs is
      in one run at least), with a fixed result for the same inputs and
      seed. Test: every pair is covered; same output twice.
- [ ] Case id made from the values (`check_in[arrival=600,host_here=false,says_first=name]`,
      names sorted): adding an input does not rename the old runs.
- [ ] The text report ends with the coverage: per input, which values were
      played, and how many runs were not applicable per assertion.
- [ ] doc/reference/experiment-file.md, section "Generated cases"; a short
      concept in doc/concepts/02-worlds-scenarios-experiments.md (why the
      product is implicit, the four parts).

## 💬 6. Utterances with a meaning (Reception first)

- [ ] `Utterance` (`include/RobotIK/Mission/Story/Story.hpp`) gets
      `tells` (a map slot → value) and `asks` (a list of slots). `say:` reads
      `tells:` and `asks:`; the robot's `Say` skill gives them too.
- [ ] Queries `(told who slot)` and `(asked who slot)`, beside
      `(said who id)` (`StoryQueries.cpp`).
- [ ] `hearing: { fidelity: meaning | text }` in the scenario: with
      `meaning`, the microphone gives the robot the slots with the words (a
      mock of understanding, like `perception.fidelity: truth`); with
      `text`, the words only. Written in the run report.
- [ ] Reception: the check-in reads the slots; the `reception.requests`
      table (text to slots) goes; the robot asks for what is missing
      (`asks:`). Function calling with an LLM comes later on `text`
      (ROADMAP-HRI.md).

## 🧑 7. Actors that react

- [ ] `story.actors.<id>.knows`: text values, read by `${knows.x}` in the
      events of this actor (substituted at load). Story variables stay
      numbers.
- [ ] `for_each: { name: [values] }` on an event: expanded at load into one
      event per value, `${name}` replaced in its id and actions. The
      engine does not change: the log and the queries see the expanded
      events.
- [ ] `text: { one_of: [...] }` in `say`: a sentence drawn by the stream of
      the event (same seed, same sentence).
- [ ] Reception: `scenarios/visitor.story.yaml` with `introduce` and the
      answers; `check_in.scenario.yaml` replaces `welcome` and
      `check_in_refused`; the escort scenarios become one `escort` with the
      inputs `pause_at` and `lost_at` (none, or a time) instead of
      `escort_pause` and `escort_lost`. Same assertions, more runs.
- [ ] doc/reference/story-file.md; doc/case-studies (Reception) with the
      experiment and its coverage.

## 🕰 8. Time of day

- [ ] `clock: { time_of_day: "09:40" }` in the scenario: the hour at the
      start of the run. `(time_of_day)` gives the seconds since midnight. A
      `SteadyClock` on hardware gives the hour of the computer.
- [ ] Contexts (`RobotContext`, `CellContext`) give the hour of the clock:
      the agenda of Reception compares it with the meeting (early, late).
      Never `std::chrono` in a skill.

## 🔬 9. Later

- [ ] Shrink a failure: from a failed run, try simpler values (an input
      nearer its first value, fewer slots) while it still fails; write the
      smallest run in the regressions.
- [ ] A controller on an actor (as `ActivateController` of OpenSCENARIO):
      a plugin, or an LLM that plays the visitor's words, moves the actor
      instead of the events. The `tells` stay the truth of the oracle.
- [ ] From OpenSCENARIO 1.x: a falling edge (`edge: falling | both`),
      `priority: skip` (drop the event when its actor is busy), a
      `synchronize` action (arrive at a place when another entity does),
      `(traveled a)` and `(standstill a)`.
- [ ] Experiment over a factory file and over `--external` (one session
      per run).

## 📐 Order

1 and 2 first, then 3 and 4: with them, any demo has families of runs
written by hand (`--input`). 5 adds the generation. 6, 7 and 8 bring the
Reception scenarios to one file per behavior. 9 when a real need comes.
