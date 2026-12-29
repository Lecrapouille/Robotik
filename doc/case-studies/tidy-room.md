# 🧸 A room to keep tidy

[⏫ Case studies](README.md)

Toys lie on the floor of a room. A robot must put each toy in its box, and the room must stay tidy. This job has no fixed list of steps: a child plays in the same room, and nobody told the robot where the giraffe goes. How can a scenario describe this job without a script?

![The robot carries the grey elephant across the carpet, at 36 s; the red brick is already in the blue box.](images/tidy-room.png)

## ▶ Watch it

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/TidyRoom/scenarios/tidy_room.scenario.yaml --trace
```

```text
  story  0.01 s user says 'Bonjour, tu peux ranger la chambre ?' to base
  story  0.01 s base says 'Je m'en occupe.' to user
  story  45.01 s takes_out: done
  story  87.54 s base says 'Where does the giraffe go?' to user
  story  87.55 s user says 'Dans la boîte à animaux.' to base
  story  87.55 s base says 'OK.' to user
  story  100.00 s wrong_box: done
  goal (tidy red_brick) at 0 s: plan reached (13.25 s)
  goal (tidy blue_brick) at 13.26 s: plan reached (12.72 s)
  goal (tidy elephant) at 25.99 s: plan reached (16.61 s)
  goal (tidy yellow_brick) at 42.61 s: plan reached (15.25 s)
  goal (tidy red_brick) at 57.87 s: plan reached (11.62 s)
  goal (tidy lion) at 69.5 s: plan reached (16.52 s)
  goal (tidy giraffe) at 86.03 s: plan failed, planner: unsolvable (1.5 s)
  goal (tidy giraffe) at 87.55 s: plan reached (14.07 s)
  goal (tidy blue_brick) at 101.63 s: plan reached (14.09 s)
[PASS] (== mission.keep.satisfied 6)  (mission.keep.satisfied = 6)
[PASS] (>= mission.done 8)  (mission.done = 8)
[PASS] (== mission.questions 1)  (mission.questions = 1)
[PASS] (== (collision_count base) 0)  ((collision_count base) = 0)
```

(The skills and some lines are left out, and one line is shortened.)

Read the goals in order:

- The robot takes the red brick first: it is the nearest toy.
- At 45 s, while the robot carries the yellow brick, a child takes the red brick out of its box. The robot finishes with the yellow one, then does the red one again.
- No plan exists for the giraffe: no fact says where it goes. The robot asks, learns the answer, and plans again.
- At 100 s, the child hides the blue brick in the box of the animals. It is in a box, but not in its box: the robot moves it.

## 🔍 How it works

The whole mission is one line that says what must stay true:

```yaml
# demos/TidyRoom/scenarios/tidy_room.scenario.yaml (excerpt)
mission:
  keep: (tidy ?toy)
  domain: scenarios/tidy_room.domain.pddl
  facts:
    - (belongs red_brick brick_box)
    # ... one line for each toy that the family told
```

The domain says what tidy means, in one rule. The robot and the planner both read it:

```lisp
; demos/TidyRoom/scenarios/tidy_room.domain.pddl (excerpt)
(:derived (tidy ?t - toy)
  (exists (?b - box) (and (inside ?t ?b) (belongs ?t ?b))))
```

The domain has two actions, `pick` and `store`. To roll near an object is a part of both, so the plan of one toy has two steps. Each action runs skills of two robots: the base (`GoTo`) and the arm that it carries (`Hover`, `Reach`, `Grasp`, `Over`, `Release`).

The plugin gives three answers in C++, and no order between the toys (`src/TidyScenario.cpp`, shortened):

```cpp
p_domain.observe("inside", robotik::observers::isInside); // what the robot sees
p_domain.estimate("tidy", distanceToTheToy);              // which one is the least work
p_domain.ask("belongs", "Where does the {0} go?");
```

[What must stay true](../concepts/13-roles.md#-what-must-stay-true) explains how the mission chooses.

## 🧮 One example of each kind

`tidy_room` writes the box of five toys. With twenty toys, nobody writes this list. The scenario `tidy_by_kind` gives one fact and one [rule in Prolog](../concepts/08-pddl-planner.md#-rules-what-follows-from-what-the-robot-knows): a toy goes where the toys of its kind go.

```prolog
% demos/TidyRoom/scenarios/sorting.pl
belongs(Toy, Box) :-
    kind(Toy, Kind),
    kind(Example, Kind),
    belongs(Example, Box).
```

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/TidyRoom/scenarios/tidy_by_kind.scenario.yaml --trace
```

```text
  story  27.50 s base says 'Where does the elephant go?' to user
  story  27.51 s user says 'Dans la boîte à animaux.' to base
  goal (tidy red_brick) at 0 s: plan reached (13.25 s)
  goal (tidy blue_brick) at 13.26 s: plan reached (12.72 s)
  goal (tidy elephant) at 25.99 s: plan failed, planner: unsolvable (1.5 s)
  goal (tidy elephant) at 27.51 s: plan reached (16.61 s)
  goal (tidy yellow_brick) at 44.13 s: plan reached (15.23 s)
  goal (tidy lion) at 59.37 s: plan reached (16.49 s)
  goal (tidy giraffe) at 75.87 s: plan reached (14.07 s)
```

The scenario knows the box of the red brick only. The robot asks once, for the elephant. The answer also places the lion and the giraffe. This scenario needs a RobotIK built with SWI-Prolog.

## 🧪 Try this

Change what the child does in the copy of the scenario in `build/`: `start: (> time 5)` and `move_object: { object: lion, to: [-1.0, 0.0] }` in the event `takes_out`. The lion is now on the way between the blue box and the other toys. The robot takes it second, and the order of all the next toys changes with it:

```text
  goal (tidy red_brick) at 0 s: plan reached (13.25 s)
  goal (tidy lion) at 13.26 s: plan reached (15.14 s)
  goal (tidy yellow_brick) at 28.41 s: plan reached (15.01 s)
  goal (tidy blue_brick) at 43.43 s: plan reached (12.72 s)
```

No line of the mission changes. One assertion fails, `(>= mission.done 8)`: the child moved a toy that was not tidy yet, and the run ends before the second trick of the child. So there are six goals and not eight.

## 🚧 Limits

- The simulator gives the position of the toys (`perception: truth`) and of the base (`localization: truth`). The robot does not search for a toy.
- With `sorting.pl`, one exception changes every toy: if a person says that the red brick goes with the animals, the rule places all the bricks in both boxes.
- The base slides around the objects that it knows. It has no path planner: a corner closed by objects stops it, and the skill fails with `no_way`.
- The toys are 14 cm high, because the arm on its base does not reach the floor.

## 📁 Files

`demos/TidyRoom/`:

- `scenarios/tidy_room.scenario.yaml`: the role, the facts, the person, the child (`story`);
- `scenarios/tidy_room.domain.pddl`: what tidy means, and the two actions;
- `scenarios/tidy_by_kind.scenario.yaml`, `scenarios/sorting.pl`: the same room with the rule in Prolog;
- `worlds/tidy_room.world.yaml`: the robot, the toys, the boxes;
- `src/TidyScenario.cpp`: what the robot reads, its estimate, its question;
- `src/TidySkills.cpp`: the skill that rolls the base near an object. The skills of the arm come from the core ([`addGripperSkills`](../reference/api/skills.md#-skills-for-objects)).
