# 🎬 Write a good demo

[⏫ Guides](README.md)

A good demo answers **one yes/no question**:

```text
Can I detect an object with a camera?
Can I localise a robot with AprilTags?
Can a skill fail cleanly?
Can I re-plan after a fault?
Can I compare two control strategies on identical runs?
```

And it is:

- **small**: one idea per demo;
- **reproducible**: a seed, assertions, a headless run;
- **readable**: YAML first, little C++;
- **observable**: in the simulator, or with `--trace` and reports;
- **testable**: explicit success criteria.

When a demo is stable, it runs both ways — `robotik-sim x.scenario.yaml` and `robotik-run x.scenario.yaml` — and it becomes a regression test.

## 💡 Ideas for new demos

- **A real SO-101 arm**: the same scenario, only the backend changes.
- **RGB-D perception**: camera → depth → Open3D / OpenCV → Beliefs → pick.
- **Planning**: goal → PDDL / GOAP → behavior tree → skills.
- **Reasoning**: Beliefs → Prolog facts and rules → decision.
- **Strategy comparison**: the same scenario solved by a BT, a planner and a policy, compared on time, collisions, failures and robustness to faults.

## 🔗 See also

- [Design a scenario](design-a-scenario.md): turn the question of a demo into a scenario, key by key.
- [Case studies](../case-studies/README.md): the demos of RobotIK, each with its question.
