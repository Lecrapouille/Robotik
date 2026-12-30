# 🔍 Truth and belief

[⏫ Architecture](README.md)

You think your keys are on the table, because you saw them there this morning. Maybe someone moved them. What you think and what is true are two different things. A robot is the same. The simulator knows where the cube really is. The robot only knows what its camera told it, a little late and a little wrong. RobotIK keeps these two kinds of knowledge apart, so a test can reveal when an inaccurate estimate leads to a wrong decision.

## 🧭 Three kinds of knowledge

| | In everyday words | Access | Used by |
|--|-------------------|--------|---------|
| **Ground truth** | what is really true, known only by the simulator | `SimulatedCell::requirePose`, `SimulatedCell::requireQuery` | the assertions, the reports, the RL reward |
| **Description** | what the files say: the plan of the world and the job | `SimulatedCell::requireDescribedPose`, `SimulatedMission::requireTrajectory` | the scenario logic, to plan |
| **Belief** | what the robot thinks is true | `Beliefs`, through `RobotContext` | the skills |

The simulator knows `red_cube = (0.40, 0.20, 0.02)`. The robot may believe `red_cube = (0.39, 0.21, 0.03), confidence 0.87`. A good scenario tests the whole chain, from the truth to the decision:

![Truth, simulation, camera, perception, belief, skill.](../concepts/images/truth-to-belief.svg)

## 👁 From a sensor to a belief

A sensor gives raw data. Detectors turn it into facts that the robot believes:

![Camera, CameraFrame, PerceptionPipeline with its detectors, Detections, Beliefs.](../concepts/images/perception-pipeline.svg)

The core of RobotIK does not depend on OpenCV. A camera gives a generic `robotik::Image`. A plugin may use OpenCV, AprilTag or a neural network in its own detectors.

Every measure has a common header (`Measurement`): the time of the capture, the frame, a sequence number and a validity flag. `NoiseModel` adds the faults of a real sensor: a constant error (bias), random noise, a step size (resolution) and a maximum (saturation). `LatencyBuffer` delivers the measure late, but keeps the time of the capture.

The same sensor runs in the simulator and on a robot. An IMU, a range scanner or a force-torque sensor computes its values from the physics, unless a driver is connected to it (`SensorSource`, [TypedSensor.hpp](../../include/RobotIK/Robot/Sensors/TypedSensor.hpp)). With a driver, the sensor adds no noise: the values are real. A driver that stops sending leaves the last reading in place, so the reader checks its age: `isFresh(reading, now, max_age)`. The readings are reserved when the robot is prepared, so a sample allocates no memory.

## 🎭 When a test does not need a detector

Writing a good detector takes time, and a test of the plan does not need one. The scenario can then choose a perception fidelity that copies the truth into the beliefs, per object: `perception: { fidelity: truth }`. The level, never the presence of a window, decides whether the simulator draws the camera pictures ([Simulated and real sensors](../concepts/12-simulated-and-real-sensors.md)). It is a stand-in (a mock), like a simpler physics. `SimulatedMission` supplies these beliefs. The run report records the source ([Truth, description and belief](../concepts/02-worlds-scenarios-experiments.md#-truth-description-and-belief)).

## 🛡 Three rules keep it honest

1. **One entry.** The skills, the PDDL observers and the scenario logic read the `Beliefs` only. `make check-layers` compiles `Autonomy/` without `Simulation/Cell/` and `Robot/RobotRuntime.hpp`, so a call to the truth does not build.
2. **Source and age.** Each belief says where it comes from (`BeliefSource`: prior, sensed, noisy truth, truth, carried) and when it was seen. With `perception.max_age`, an older belief is unknown to the planner.
3. **An effect is seen, not assumed.** The plan executor checks the effects of each step on the beliefs. With `planner.verify: observed`, only a belief seen after the start of the step counts, so a failed grasp is not taken for a held object, and a goal that the beliefs cannot tell is not reached.

## 🔗 Next

[Who owns which state](11-who-owns-state.md): which part of the code writes the truth, the beliefs and the rest.
