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

What the Reception package writes when the phases below are done (now
`demos/Reception/scenarios/check_in.scenario.yaml`, which differs in its
details). The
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
  clock: { time_of_day: "10:00", offset: "${input.arrival}" }
  hearing: { fidelity: meaning }             # the robot gets the slots
  story:
    imports: [ scenarios/visitor.story.yaml ]
    actors:
      woman: { knows: { name: Alice Dupont, host: Ms Martin, time: "10:00" } }
    events:
      - id: arrive
        actor: woman
        start: (> time 1)                    # the clock starts at her hour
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

- [x] `inputs:` in `Scenario.cpp`: `one_of`, `range` + `step`, `uniform`,
      `normal`, `default`. No draw at load: the default is the first value,
      the min, the middle or the mean, so the file runs alone and the same
      way each time; the draws are for the generation (5).
- [x] `${input.x}` in the scenario and world files, before they are read,
      with `substitute` (`Common/Config.hpp`), shared with the arguments of
      the story behaviors. The imported `x.story.yaml` files do not read
      inputs (an argument of a behavior carries them).
- [x] `(input x)` and `(input x value)` (`inputQuery`, `MissionSpec.hpp`),
      checked at load. Not published as metrics: the report writes the
      inputs apart.
- [x] `constraints:`, checked at load with the values.
- [x] `implies` in `Common/Condition`.
- [x] `robotik-run --input x=v`; refused with an experiment or a factory
      (the experiment chooses its values in 4 and 5).
- [ ] The simulator: a field per input in the scenario panel, and open
      again with the new values.
- [x] Run report: the values of the inputs, text and JSON.
- [x] Tests: `tests/Scenario/TestInputs.cpp`, `Condition.ImpliesHolds...`.
- [x] doc/reference/scenario-file.md, section "Inputs"; glossary; the
      options of `robotik-run` in tutorial 1.

## ✅ 3. Assertions that depend on the inputs

- [x] `when:`: judged at the end; false gives `N/A`
      (`Check::Verdict::NotApplicable`), apart from `PASS` in the reports
      and the simulator; no answer fails; refused with `stop: true`.
- [x] `response: { trigger, then, within, open_at_end }`
      (`AssertionPhase::Response`).
- [x] `for_each` on an assertion (`readAssertions`), also in the
      experiments and the factories.
- [x] Tests: `TestAssertions.cpp` (`WhenFalse...`, `EachTrigger...`,
      `ForEach...`), `Inputs.AnAssertionAppliesToTheRunsItSpeaksOf`.
- [x] doc/reference/scenario-file.md: "Assertions that depend on the run",
      "Answers in time", "One assertion for several values".

## 🔁 4. Play the failures again

- [x] The JSON report writes, for each run, the case id, the values of the
      inputs and the seed (phase 2).
- [x] `robotik-run x.experiment.yaml --only-failed r.json`
      (`readFailedRuns`: the JSON report is read as YAML).
- [x] `regressions: x.regressions.yaml` (new file role), played first
      (`planRuns`); `--keep-failures` adds the new failures
      (`keepFailures`, no duplicate).
- [x] `cases[].inputs` in an experiment.
- [x] Tests in `TestExperiment.cpp`; doc/reference/experiment-file.md.
- [ ] `--keep-failures` writes next to the experiment it plays (the copy
      in `build/`): find the source of the package, or say it in the
      output.
- [ ] The output tells a regression run from the others.

## 🧮 5. Generate the runs

- [x] `generate:` on a case: `strategy: all | pairwise | random`,
      `samples`, `edges`, `count`, `seed`; the inputs of the case stay
      fixed; the constraints remove what they refuse (counted). The seeds
      of the runs stay those of the experiment.
- [x] Pairwise: greedy choice among the valid combinations (20000 at
      most), the same each time; a single value counts too.
- [x] Case id from the values (`family[a=1,b=x]`); a failed generated run
      is kept by its family and all its values.
- [x] Text report: coverage per input value (runs, failed) and the
      assertions not applicable.
- [x] Tests in `TestExperiment.cpp`; doc/reference/experiment-file.md
      "Generated cases"; doc/concepts/02 "Many runs from one scenario".
- [ ] Pairwise without listing the product first, for more than 20000
      combinations (IPOG).

## 💬 6. Utterances with a meaning (Reception first)

- [x] `Utterance` (`include/RobotIK/Mission/Story/Story.hpp`) gets
      `tells` (a map slot → value) and `asks` (a list of slots). `say:` reads
      `tells:` and `asks:`; the robot gives them with
      `Speaker::say(Sentence)`.
- [x] Queries `(told who slot)` and `(asked who slot)`, beside
      `(said who id)` (`StoryQueries.cpp`).
- [x] `hearing: { fidelity: meaning | text }` in the scenario (default
      `text`): with `meaning`, the microphone gives the robot the slots with
      the words (`HearingFidelity`, a mock of understanding, like
      `perception.fidelity: truth`); with `text`, the words only. Written
      in the run report.
- [x] Reception: the check-in reads the slots; the `reception.requests`
      table (text to slots) is gone; the robot asks for what is missing
      (`asks:`, `check_in_refused`). Function calling with an LLM comes
      later on `text` (ROADMAP-HRI.md).
- [x] Tests: `Story.ASentenceTellsAndAsksSlots`,
      `Story.AWrongHearingOrTellsIsALoadError`, `TestVisitorRegister.cpp`;
      doc/reference/story-file.md "What a sentence means",
      scenario-file.md "Hearing".

## 🧑 7. Actors that react

- [x] `story.actors.<id>.knows`: values read by `${knows.x}` in the
      events of this actor and the behaviors they call (substituted at
      load). Story variables stay numbers. A name inside a name
      (`${knows.say_${slot}}`) and the keys of a map are replaced too
      (`substitute`, `Common/Config.hpp`).
- [x] `for_each: { name: [values] }` on an event (`expandForEach`, shared
      with the assertions): one event per value, `${name}` replaced in its
      id and actions; two events with the same id are a load error. The
      engine does not change: the log and the queries see the expanded
      events.
- [x] `text: { one_of: [...] }` in `say`: a sentence drawn by the stream of
      the event (same seed, same sentence).
- [x] Reception: `scenarios/visitor.story.yaml` with `introduce_<level>`
      and `answer`; `check_in.scenario.yaml` (inputs `says_first`, `host`,
      `answers`, `hearing`) replaces `check_in_refused`; `welcome` stays,
      as the hall with three people, and uses `introduce_all`; the escort
      scenarios become one `escort` with the input `trouble: none | pause |
      lost`. `experiments/reception.experiment.yaml`: 13 runs.
- [x] Text report: an assertion is counted in the runs that have it
      (two assertions with the same text stay apart).
- [x] Tests: `ConfigSubstitute.*`, `Story.AnActorAnswersWithWhatItKnows...`,
      `Story.WhatAnActorDoesNotKnowIsALoadError`,
      `RunReport.CoverageCounts...`; doc/reference/story-file.md "Actors
      that know", "One event per value"; demos/Reception/README.md "One
      check-in, many runs" (Reception has no case-study page).
- [ ] Pairwise covers pairs, not triples: the experiment adds a case for
      the triple of `no_appointment`. A strategy that covers the triples
      an assertion needs (from its `when:`) would find it alone.

## 🕰 8. Time of day

- [x] `clock: { time_of_day: "09:40", offset: s }` in the scenario: the
      hour at the start of the run (`offset` takes an input). The metric
      `time_of_day` gives the seconds since midnight, as `time` (a metric,
      not a query: conditions write `(> time_of_day 36900)`).
      `Clock::getTimeOfDay`: a `SteadyClock` on hardware gives the hour of
      the computer; `parseTimeOfDay`, `formatTimeOfDay` (`Hal/Clock.hpp`).
- [x] Contexts (`RobotContext`, `CellContext`) give the hour of the clock
      (`time_of_day`): the agenda of Reception compares it with the meeting
      (early, `too_late` after `late_after`). Never `std::chrono` in a skill.
- [x] Reception: the input `arrival` of `check_in`, the case `on_time` of
      the experiment (30 runs); `welcome` and `escort` start at 09:55.
- [x] Tests: `Clock.GivesTheHourOfTheDay`,
      `ReceptionRegister.ComparesTheHourWithTheMeeting`;
      doc/reference/scenario-file.md "Time of day".
- [ ] Conditions without arithmetic: `(> time_of_day (+ 36000 900))` is
      not possible; write the sum.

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
- [x] Experiment over `--external`: the other simulator asks for each run
      (`next`) and plays them one after the other on one connection.
- [ ] Experiment over a factory file.

## 📐 Order

1 and 2 first, then 3 and 4: with them, any demo has families of runs
written by hand (`--input`). 5 adds the generation. 6, 7 and 8 bring the
Reception scenarios to one file per behavior. 9 when a real need comes.
