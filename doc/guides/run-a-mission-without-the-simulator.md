# 🤖 Run a mission without the simulator

[⏫ Guides](README.md)

The same `Mission` runs in a simulation and on hardware. Here the application owns a cell, connects a driver, then lends the cell to a mission. A second job can use the same cell without resetting its clock.

You need a built RobotIK ([Getting started](../tutorials/01-getting-started.md)) and a URDF file of your robot. The example uses `tests/data/robots/simple_revolute_robot.urdf`, an arm with one joint named `revolute_joint`.

## 🔌 1. Write a driver

A **driver** is the part that talks to the motors. In RobotIK it is a `RobotBackend` ([Backends](../architecture/07-backends.md)). It receives a `RobotIo`, a view of the joint arrays of the robot: the targets that the skills wrote, and the places where the driver writes what it measured.

Until you have the real motors, write a driver that behaves as a perfect servo motor: each joint reaches its target at once.

```cpp
class ServoDriver final: public robotik::RobotBackend
{
public:
    void attach(robotik::RobotIo&) override {}                  // open the bus here
    void reset(robotik::RobotIo&) override {}                   // a new run starts
    void write(robotik::RobotIo&, robotik::Seconds) noexcept override {} // send the targets here

    // Write what the motors measured. Here: each joint is at its target.
    void read(robotik::RobotIo& p_io) noexcept override
    {
        for (robotik::JointId id = 0; id < p_io.countJoints(); ++id)
        {
            bool const held = robotik::isPositionMode(p_io.mode(id));
            p_io.measureJoint(id, held ? p_io.target(id) : p_io.position(id), 0.0);
        }
    }

    // A lost link is reported here, never thrown from write or read.
    [[nodiscard]] Health health() const noexcept override { return Health{}; }
};
```

Measure every joint at each `read`: a real robot does not start when one of them has no measure. If your class is a model and not a real machine, override `isSimulated` to return `true`.

A real driver sends the targets in `write` and fills the measures in `read`. Both are called at every control period, so they must not allocate memory nor throw ([The real-time core](../architecture/14-the-real-time-core.md)). If the link is lost, `health()` returns `ok = false`: the runtime puts the actuators in their safe state and the skills see a fault. If one motor is in fault, write `p_io.measureFault(id, "too hot")` in `read`: only its actuator stops.

## 🧱 2. Build the team and its robot

Add the robot to a `RoboticCell`, give it its devices, then its driver. The order matters: the devices and the driver can only be added before the team is activated.

```cpp
robotik::RoboticCell team;                                 // no physics, no 3D world
robotik::RobotRuntime& arm = team.addRobot("arm", "tests/data/robots/simple_revolute_robot.urdf");
arm.addActuator<robotik::JointGroup>("joints");          // the joints that the skills may move
arm.connect(std::make_unique<ServoDriver>());
```

The `JointGroup` is an **actuator**: it gives the skills a named device to move the joints, and the scheduler a **resource** to share between them ([Resources](../architecture/08-resources.md)).

## 🧩 3. Build the mission and its skills

A `Mission` takes the team and a `MissionSpec` (what to do: an identifier, and optionally a behavior tree, a planner or a dialog). Add the skills, then call `start()`.

```cpp
robotik::MissionSpec spec;
spec.id = "bench";
robotik::require(team.activate());
robotik::Mission mission(team, spec);

robotik::SkillId const raise = mission.skills().add<robotik::MoveJointSkill>(
    { .name = "Raise", .resources = { team.resources().require("joints") } },
    "revolute_joint", 0.5_rad);                          // move one joint to 0.5 rad
mission.start();                                         // adds Home and Stop
```

The skill declares the resource `joints`, because it moves a joint of this group. Without this line, the first command throws, even when no other skill runs ([Two guards](../architecture/08-resources.md#-two-guards-who-may-act-who-may-write)).

`activate()` starts the drives of every robot, or of none when one refuses: the result says why. From now on, the memory of the control loop is reserved and a step allocates nothing. `start()` adds the skills `Home` and `Stop`, as in a simulation.

## ▶ 4. Run it

`robotik::run` in `RobotIK/Mission/Run.hpp` requests a skill and steps the mission until the skill ends or the time limit passes:

```cpp
robotik::SkillState const state = robotik::run(mission, raise, 5.0_s);
std::printf("Raise %s at %.2f s\n",
            state == robotik::SkillState::Succeeded ? "succeeded" : "did not succeed",
            team.time().value());
```

On a real robot, the program calls `robotik::stepMission(mission, dt)` once per control period instead, at the pace of the hardware (`Hal/Pacer.hpp`), and reads `mission.status()`:

```cpp
while (mission.status() == robotik::Status::RUNNING || mission.status() == robotik::Status::IDLE)
{
    mission.update(0.01_s);
    if (team.step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
    {
        break;
    }
    mission.afterStep();
}
```

## 🔨 5. Build and check

Declare the program as a MyMakefile target that depends on `robotik-autonomy`, in the same way as [the RL demo program](../../demos/PickAndPlace/app/app.mk) depends on `robotik-simulation`:

```makefile
TARGETS += my-bench
my-bench.DESCRIPTION := A mission on a robot without the simulator
my-bench.SOURCES := *.cpp
my-bench.DEPENDS := robotik-autonomy
```

`make rt-witness` compiles and links this same program with `librobotik-autonomy` and `librobotik-runtime` alone, and runs it. Its last lines show the expected result:

```text
== Mission linked with librobotik-autonomy and librobotik-runtime alone: ok
   run: exit 0
   mission on a robot without physics: Raise succeeded at 1.37 s
```

The complete test, with a second case where a person talks to the robot through a microphone, is [TestMissionWithoutSimulation.cpp](../../tests/Mission/TestMissionWithoutSimulation.cpp).

## 🚧 Limits

- No driver for real motors is written yet. The perfect servo of this guide does not model speed limits, delays or a lost link. [23-SameMission.cpp](../../examples/23-SameMission.cpp) does: it runs one mission in the simulator, then on a virtual drive that is late and that can be unplugged.
- Without a simulated world there is no truth: `mission.requireQuery("inside", ...)` throws, because the truth queries belong to the simulated cell. The beliefs come only from the detectors and from what the skills write.
- The decisions and the motors run in the same thread and the same step. A slow planner or language model delays the motors ([The real-time core](../architecture/14-the-real-time-core.md#-limits)).
- A `Speaker` keeps its sentences until a program calls `takeSaid()`. On a robot, the voice driver must take them at each step.

## 🔗 See also

- [The layers](../architecture/02-the-layers.md), for the three libraries.
- [The robot](../architecture/05-the-robot.md#-the-life-of-a-runtime), for the stages of a runtime.
- [Write a skill](write-a-skill.md), for the skills of your mission.
