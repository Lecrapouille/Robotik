# 🎓 Learn RobotIK through the demos

[⏫ RobotIK](../README.md)

Start with a question about a robot. Run the existing scenario, predict what
one change will do, then use an assertion to check your prediction.
The paths below start at the repository root after a [build](../doc/tutorials/01-getting-started.md).

| Question | Run or change | Read the decision in C++ | Check |
|---|---|---|---|
| Can an arm release a part onto a full belt? | [FactoryLine walkthrough](FactoryLine/README.md) | [StationScenario::act](FactoryLine/src/StationScenario.cpp) | [Parts in and out](FactoryLine/factories/line.factory.yaml) |
| Should the robot keep moving when its visitor stops? | [Reception exercise](Reception/README.md#-predict-the-next-command) | [EscortSkill::checkVisitor](Reception/src/Escort.cpp) | [Distance and identity tests](../tests/Plugin/TestEscort.cpp) |
| Which camera measurements can the robot trust? | [Line follower](LineFollower/scenarios/line_follower.scenario.yaml) | [AprilTagDetector::detect](LineFollower/src/Vision.cpp) | [Where the detectors feed the controller](LineFollower/src/LineFollowerScenario.cpp) |
| Can a different planner reuse the same arm? | Compare [tree](PickAndPlace/scenarios/pick_and_place.scenario.yaml) and [planning](PickAndPlace/scenarios/pick_and_place_pddl.scenario.yaml) | [Pick and place skills](PickAndPlace/src/PickPlaceSkills.cpp) | Compare the final assertions in both files. |

## 🔎 Find the code that runs

1. Open a demo's `plugin.yaml`. Its scenario entries point to the files
   the simulator and the command line can run.
2. Follow `world` to see which robot and devices exist. Return to the scenario
   for the inputs, parameters and success conditions.
3. Open `src/Plugin.cpp` to find the C++ class. In FactoryLine, the class
   commands a joint directly. In Reception, a behavior tree selects a skill.
4. Read the assertions before changing the implementation. A skill failure
   can be the expected outcome of a test, as in the lost visitor exercise.

For the coordinate frames, motion profiles and camera math, see
[neural networks](../extensions/onnx/README.md). To start your own package, follow
[Your first plugin](../doc/tutorials/04-your-first-plugin.md).
