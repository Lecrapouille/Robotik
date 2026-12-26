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
  story  87.54 s base says 'Where does the giraffe go?' to user
  story  87.55 s user says 'Dans la boîte à animaux.' to base
  story  87.55 s base says 'OK.' to user
  goal (tidy red_brick) at 0 s: plan reached (13.25 s)
  goal (tidy blue_brick) at 13.26 s: plan reached (12.72 s)
  goal (tidy elephant) at 25.99 s: plan reached (16.61 s)
  goal (tidy yellow_brick) at 42.61 s: plan reached (15.25 s)
  goal (tidy red_brick) at 57.87 s: plan reached (11.62 s)
  goal (tidy lion) at 69.5 s: plan reached (16.52 s)
  goal (tidy giraffe) at 86.03 s: plan failed, planner: unsolvable (1.5 s)
  goal (tidy giraffe) at 87.55 s: plan reached (14.07 s)
[PASS] (== mission.broken 0)  (mission.broken = 0)
[PASS] (>= mission.done 7)  (mission.done = 7)
[PASS] (== mission.failed 0)  (mission.failed = 0)
[PASS] (== mission.questions 1)  (mission.questions = 1)
[PASS] (said base ask_box)  ((said base ask_box) = 1)
[PASS] (== (collision_count base) 0)  ((collision_count base) = 0)
```

(The skills are left out, and one line is shortened.)

Read the goals in order:

- The robot takes the red brick first: it is the nearest toy.
- At 45 s, while the robot carries the yellow brick, a child takes the red brick out of its box. The robot finishes with the yellow one, then does the red one again.
- No plan exists for the giraffe: no fact says where it goes. The robot asks, learns the answer, and plans again.

## 🔍 How it works

The whole mission is one line that says what must stay true:

```yaml
# demos/TidyRoom/scenarios/tidy_room.scenario.yaml (excerpt)
mission:
  keep: (tidy ?toy)
  planning:
    domain: scenarios/tidy_room.domain.pddl
    facts:
      - (belongs red_brick brick_box)
      # ... one line for each toy that the family told
```

The domain has two actions, `pick` and `store`. To roll near an object is a part of both, so the plan of one toy has two steps. Each action runs skills of two robots: the base (`GoTo`) and the arm that it carries (`Hover`, `Reach`, `Grasp`, `Over`, `Release`).

The plugin gives three answers in C++, and no order between the toys (`src/TidyLogic.cpp`, shortened):

```cpp
p_domain.observe("tidy", liesInABox);          // what the robot sees
p_domain.estimate("tidy", distanceToTheToy);   // which one is the least work
p_domain.ask("belongs", "Where does the {0} go?");
```

[What must stay true](../concepts/13-roles.md#-what-must-stay-true) explains how the mission chooses.

## 🧪 Try this

Change what the child does in the copy of the scenario in `build/`: `mess: { at: 5, toy: lion, x: -1.0, y: 0.0 }`. The lion is now on the way between the blue box and the other toys. The robot takes it second, and the order of all the next toys changes with it:

```text
  goal (tidy red_brick) at 0 s: plan reached (13.25 s)
  goal (tidy lion) at 13.26 s: plan reached (15.14 s)
  goal (tidy yellow_brick) at 28.41 s: plan reached (15.01 s)
  goal (tidy blue_brick) at 43.43 s: plan reached (12.72 s)
```

No line of the mission changes. One assertion fails, `(>= mission.done 7)`: the child moved a toy that was not tidy yet, so there are six goals and not seven.

## 🚧 Limits

- The simulator gives the position of the toys (`perception: truth`) and of the base (`localization: truth`). The robot does not search for a toy.
- `tidy` means "in a box", not "in the right box".
- The base slides around the objects that it knows. It has no path planner: a corner closed by objects stops it, and the skill fails with `no_way`.
- The toys are 14 cm high, because the arm on its base does not reach the floor.

## 📁 Files

`demos/TidyRoom/`:

- `scenarios/tidy_room.scenario.yaml`: the role, the facts, the person, the child (`mess`);
- `scenarios/tidy_room.domain.pddl`: the two actions;
- `worlds/tidy_room.world.yaml`: the robot, the toys, the boxes;
- `src/TidyLogic.cpp`: what the robot reads, its estimate, its question;
- `src/TidySkills.cpp`: the skills of the base and of the arm.
