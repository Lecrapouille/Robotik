# 🔧 Skills and the `SkillScheduler`

[⏫ API reference](README.md)

Headers: `RobotIK/Autonomy/Skills/Skill.hpp`, `RobotIK/Autonomy/Skills/MotionSkills.hpp`, `RobotIK/Autonomy/Skills/ObjectSkills.hpp`, `RobotIK/Autonomy/Context.hpp`.

```cpp
class Skill
{
    virtual void prepare(Robot const&);
    virtual void reset();
    virtual Status tick(RobotContext& p_context, Seconds p_dt) = 0;
    virtual void cancel(RobotContext& p_context);
    SkillFailure const& failure() const;   // why the current run failed: { code, why }; empty until it fails
protected:
    Status fail(std::string code, std::string why);  // records the failure, returns FAILURE
    Status fail(SkillFailure child);                 // passes on the failure of a child skill
};

struct SkillFailure { std::string code; std::string why; };  // code for the tree, why for a person

struct RobotContext { Robot& robot; Beliefs& beliefs; Seconds time; Seconds dt;
                      std::span<Robot const* const> robots; };   // all robots, read only

Vector3 toBase(RobotContext const&, Vector3 const& belief);         // a belief in the base frame of the robot
Robot const* findRobot(CellContext const&, std::string_view id); // a robot of the cell, or null
```

`Status`: `IDLE`, `RUNNING`, `SUCCESS`, `FAILURE`.

`SkillSpec`: `name`, `resources`, `priority`, `wait`, `cancellable`, `urgent`, `emergency`, `stop_timeout`, `preconditions` (`{ text, std::function<bool(RobotContext const&)> }`), `robot` (id of the robot it drives; empty: the first one).

Built-in: `HomeSkill(group)`, `MoveJointSkill(joint, target)`, `MoveJointsSkill(posture)` (a [`JointPosture`](joints.md#-jointposture)), `MoveTCPSkill(frame, target)` + `setGoal(pose)`, `StopSkill`. See [Skills, the scheduler and behavior trees](../../concepts/07-skills-and-behavior-trees.md).

## 🤏 Skills for objects

Header: `RobotIK/Autonomy/Skills/ObjectSkills.hpp`. Positions come from the beliefs.

| Skill or function | Does | Failure codes |
|-------------------|------|---------------|
| `DetectSkill(object, timeout = 2 s)` | Waits for an observation newer than its start | `unknown_object`, `not_seen` |
| `AboveSkill(object, clearance, gripper = {})` | Puts the cup above the top of the object, pointing down; a joint move, no obstacle is avoided | `unknown_object`, `no_gripper`, and those of `MoveTCPSkill` |
| `GraspSkill(object, gripper = {}, timeout = 0.5 s)` | Vacuum on, until something is held; writes the label. When the beliefs show that the cup is on another object, the label is that object and the skill fails | `no_gripper`, `grasp_not_confirmed`, `wrong_object` |
| `ReleaseSkill(gripper = {}, timeout = 0.5 s)` | Vacuum off, until nothing is held | `no_gripper`, `release_not_confirmed` |
| `addGripperSkills(skills, robot, spec = {})` | Registers `Hover(?object)`, `Reach(?object)`, `Grasp(?object)` and `Release` for one arm. `GripperSkillsSpec`: `prefix`, `hover`, `contact`, `priority` | — |
| `findGripper(robot, name = {})` | The vacuum gripper with this name, or the first one; null when there is none | — |
| `heldObject(robot, gripper = {})` | Id of the object held, or an empty text | — |

## 📅 `SkillScheduler`

Header: `RobotIK/Autonomy/Skills/SkillScheduler.hpp`.

| Method | Does |
|--------|------|
| `add<T>(description, args...)` | Registers a skill; returns its `SkillId`. Throws on a duplicate name |
| `add({ .name = "Pour(?cup)", ... }, maker)` | Registers one skill for every object ([why](../../concepts/07-skills-and-behavior-trees.md#-one-skill-for-every-object)). `maker` gets the objects (`Args`) and returns the skill, or null when it cannot serve them. Throws on a duplicate name, or a name without `?` |
| `find(name)` | `SkillId`, or `NO_SKILL`; looks among the skills that exist |
| `obtain(name)` | The same, and makes the skill when one with `?` serves this name |
| `serves(name)`, `templates()` | Whether such a skill exists or may be made; the skills with `?` |
| `request(id)`, `request(name)` | Ask for a run and return its `RunId`; by name, the skill is made when needed, and `NO_RUN` says that no skill has this name |
| `cancel(run)`, `cancelAll(id)`, `cancelAll()` | Cancel at the next update: one run, every run of a skill, everything at once |
| `stopAll()`, `isStopping()`, `stopping()` | A person said stop: cancels every skill but those with `cancellable = false`. Then, does something still move to a safe state, and which runs? |
| `update(context)` | Admit, preempt, tick (the simulation calls it) |
| `state(id)`, `reason(id)`, `blocker(id)` | `SkillState`, `SkillReason`, the resource behind it |
| `precondition(id)` | The false precondition, if blocked by one |
| `name(id)`, `description(id)`, `skill(id)` | Introspection |
| `trace()` | Every run since the last reset (`SkillRun`: state, reason, start, end) |

`MoveJointSkill` takes a target in `Radians` or `Length`. A target whose unit does not match the joint fails with `wrong_unit`. Group moves use `JointTolerance`, with separate angular and linear errors and settling speeds.
