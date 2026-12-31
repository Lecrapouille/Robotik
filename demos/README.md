# 🤖 RobotIK demos

[⏫ RobotIK](../README.md)

What happens when a visitor stops following the robot, a child takes a toy back out of its box, or two machines wait for each other? Each demo puts a robot in a situation where its decisions have visible consequences. Several scenarios use the same scene so you can see what changes when the robot gets different information or chooses a different action.

| Area | Demos |
|---|---|
| Manipulation | [PickAndPlace](#-pickandplace) · [Painter](#-painter) · [DualArm](#-dualarm) |
| Production | [MachineTending](#-machinetending) · [FactoryLine](#-factoryline) |
| Mobile robots | [LineFollower](#-linefollower) · [MicroDuck](#-microduck) |
| Service robots | [HumanoidWalk](#-humanoidwalk) · [Reception](#-reception) · [TidyRoom](#-tidyroom) |
| Neural control | [FlyBrain](#-flybrain) |

## 📦 PickAndPlace

![The suction cup grips the red cube in front of the blue box.](../doc/case-studies/images/pick-and-place.png)

An arm locates a red cube, lowers a suction cup onto it and lifts it above the table. The arm carries the cube to a blue box, releases it and returns home. The scenario checks that the cube actually landed inside and that the gripper is empty.

Who decides which movement comes next? In one version, a behavior tree gives the arm the sequence to follow. In another, a planner gets a goal and a description of the available actions in PDDL. It works out the sequence. Both controllers use the same skills to move the arm.

The camera variants separate two problems. In one, the robot must find the cube in images from its wrist camera. In another, the camera becomes unavailable. The tree retries detection when the camera fails. Once the arm has located the cube, a later outage need not interrupt the transfer.

[PickAndPlace scenarios](PickAndPlace/scenarios) · [How the arm picks up the cube](../doc/case-studies/pick-and-place.md) · [Reinforcement learning](../doc/case-studies/pick-and-place-rl.md)

## 🎨 Painter

An arm dips a brush into a pot, paints a stroke on a canvas and rinses the brush before changing colour. Four colours make up the picture. In the planned version, the order of the layers determines which colour the robot can apply next.

The easel stands freely on the floor. A brush that pushes too hard can move it and spoil the next stroke. The demo measures both the path of the brush and the movement of the easel. A straight stroke alone tells you very little if the canvas moved with the brush.

[Painter scenarios](Painter/scenarios) · [How the robot paints and measures a stroke](../doc/case-studies/painter.md)

## 🦾 DualArm

On a conveyor, the left arm sorts red parts and the right arm sorts blue ones. Whenever both arms have a part within reach, they can work at the same time. A second version jams the belt.

The tray scenario makes simultaneous action compulsory. One arm supports a moving tray from below. The other guides a drill between four glasses and uses a force sensor to maintain 5 N of pressure. The glasses can slide or fall.

The conveyor illustrates where parallel work saves time. The tray illustrates a timing constraint. The supporting arm must keep holding the tray throughout the drilling operation. A plan that finishes carrying the tray before drilling begins would miss the requirement.

[DualArm scenarios](DualArm/scenarios) · [How one plan coordinates both arms](../doc/case-studies/dual-arm.md)

## 🏭 MachineTending

One arm feeds two machines. Each part goes through the first machine, then the second. The machines and their processing times stay the same across two production schedules.

| What the arm does | Time between finished parts |
|---|---:|
| Finishes one part before starting the next | 23 s |
| Reloads the first machine while the second processes the previous part | 15 s |

The difference comes from the time the machines spend waiting. A GRAFCET describes the steps and the conditions that allow each step to start. Changing one condition can also stop production entirely. In `wrong_order`, the arm waits for the second machine to finish before giving it its first part. The machine waits for the arm.

[MachineTending scenarios](MachineTending/scenarios) · [How to find the bottleneck and detect a deadlock](../doc/tutorials/10-find-the-bottleneck.md)

## 🔗 FactoryLine

A loading station sends parts to a welding station over a belt. The loader needs two seconds per part. The welder needs three. The belt holds two parts, so the faster loader eventually has nowhere to release its next part.

Watch what happens to the arm at that point. It finishes its movement, holds the current part and waits for space. It cannot start another part. This is how a delay at one station slows down the station before it.

The same station can run alone or as part of the line. The arms move, but the stations exchange part counts. The demo tests the timing and accounting of transfers. It leaves the physics of grasping and welding out of the model.

[FactoryLine walkthrough](FactoryLine/README.md) · [How the belt connects the stations](FactoryLine/factories/line.factory.yaml)

## 🛞 LineFollower

![A two-wheel robot follows a painted track past square markers on the floor.](../doc/case-studies/images/line-follower.png)

A two-wheel robot must find a painted line and follow it for one lap. It estimates its position from the turns of its wheels. Small errors accumulate. Each time the downward camera sees a square marker called an AprilTag, the robot can correct its position estimate.

The line tells the robot which way to steer locally. The markers tell it where it is on the track. The scenario requires a lap in under 150 seconds with a maximum sideways error below 8 cm.

The grid scenarios introduce bases with Mecanum or Kiwi wheels that can also move sideways. In `grid_reach`, the tool must move 1.5 m forward and 0.5 m to the left. The arm is less than a metre long. One controller moves the base and the arm together to reach the target.

[LineFollower scenarios](LineFollower/scenarios) · [Following the line](../doc/case-studies/line-follower.md) · [Moving the base and arm together](../doc/case-studies/holonomic-grid.md)

## 🦆 MicroDuck

A small two-legged robot walks across a furnished room. It bumps into a toy box, pushes it aside, turns along the sofa and walks back. You can also steer it from a panel.

A trained neural network converts walking commands into joint commands. The simulator calculates the contact between the duck and the box. The box slides because the duck pushes it. This lets you see how the learned walk responds when something resists the motion.

Two additional scenarios send commands to Pollen Robotics' own simulator. They show how RobotIK can direct a walk and evaluate the distance travelled while another simulator handles the robot.

[MicroDuck scenarios](MicroDuck/scenarios) · [Walking and contact with the box](../doc/case-studies/micro-duck.md) · [Pollen simulator](MicroDuck/README.md)

## ☕ HumanoidWalk

![The humanoid leaves the kitchen island with the espresso. The second cup remains on the counter.](../doc/case-studies/images/humanoid-coffee.png)

A LimX humanoid first walks in a circle. In the coffee scenarios, it crosses a room, collects two cups, delivers one to each table and returns to the rug. A trained walking controller handles the steps and balance. A planner decides where to go and which cup to deliver.

In `find_moved`, a person moves the espresso from the counter to table 2 after three seconds. The robot still expects it at the counter. When its head camera fails to find the cup there, the robot remembers where it looked and searches other surfaces. Once it finds the espresso on table 2, it can deliver it to table 1.

This scenario shows how a missing observation changes the plan. MuJoCo simulates the humanoid's balance. A virtual tray carries the cups, so a successful delivery says nothing about the robot's ability to grasp a cup.

[HumanoidWalk scenarios](HumanoidWalk/scenarios) · [How the humanoid walks](../doc/case-studies/humanoid-walk.md) · [How it finds and serves the coffee](../doc/case-studies/humanoid-coffee.md)

## 🛎 Reception

Visitors enter a hall, queue at a desk and speak to a receptionist robot. The robot looks at the person it is helping, checks an appointment, records an arrival and gives directions. The visitors follow a script so the same encounter can happen again.

During an escort, the guide must decide whether to keep moving. If the visitor falls more than 2.2 m behind, the robot waits. It resumes when the visitor comes within 1.7 m. The two distances prevent repeated starts and stops when the gap varies slightly.

A visitor can stand still for seven seconds and remain visible. Losing sight of the visitor for four seconds is a different event. The guide must report the loss, avoid announcing arrival and return to the desk. In that case, the scenario succeeds precisely because the robot recognises that the escort failed.

[Reception scenarios](Reception/scenarios) · [How the robot follows a visitor's progress](Reception/README.md)

## 🧸 TidyRoom

![The mobile arm carries a grey elephant across the carpet. A red brick is already in the blue box.](../doc/case-studies/images/tidy-room.png)

A mobile robot collects toys from the floor and puts them in their boxes. It starts with a nearby toy. When it cannot tell where the giraffe belongs, it asks. Then a child takes a toy back out of its box.

The mission describes a condition to maintain. Every toy belongs in its box. When the child undoes some of the work, the robot has a reason to act again. The author of the mission never has to predict which toy the child will choose.

In `tidy_by_kind`, a Prolog rule says that toys of the same kind share a box. One answer about an animal tells the robot where the other animals belong. This variant needs SWI-Prolog.

[TidyRoom scenarios](TidyRoom/scenarios) · [How the mission keeps the room tidy](../doc/case-studies/tidy-room.md)

## 🪰 FlyBrain

A simulated fly steers between two obstacles towards a yellow cube of food. Nine sensory values enter a network of neurons. Three outputs tell the fly how to move forward, turn and climb. The scenario gives it 40 seconds to reach the food.

The small model uses 13 neurons. The larger version can use the connections mapped in a real fly's brain by the FlyWire project. A reflex controller provides a comparison. All receive the same kind of sensory information, so you can study how the choice of controller changes the flight path.

[FlyBrain scenario](FlyBrain/scenarios/fly_obstacle_avoidance.scenario.yaml) · [How the neural circuit steers the fly](../doc/case-studies/fly-brain.md)

## ▶ Watch a demo

After [building RobotIK](../doc/tutorials/01-getting-started.md), open `robotik-sim` and choose a scenario from the **Demos** menu. Press Space to start. The [case studies](../doc/case-studies/README.md) include commands and results for individual scenarios.
