# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Small programs that use the RobotIK libraries as an application would. They
# are built with the project. Run the headless lessons with
# make check-examples from the project root. Paths here are relative to doc/examples/.

ifeq ($(TARGET_OS),Linux)
# One row per lesson, with the smallest library it needs. The number of a file is its
# place in the reading order of README.md; the name of a program has no number.
define ROBOTIK_LESSON
TARGETS += robotik-example-$(1)
robotik-example-$(1).SOURCES := $(2).cpp
robotik-example-$(1).DEPENDS := robotik-$(3)
robotik-example-$(1).DESCRIPTION := $(4)
endef

$(eval $(call ROBOTIK_LESSON,inspect,01-InspectRobot,simulation,Read the joints and the links of a robot and see where their names come from))
$(eval $(call ROBOTIK_LESSON,joint,02-MoveJoint,simulation,Command one joint and read its angle))
$(eval $(call ROBOTIK_LESSON,ways,03-CommandJoints,simulation,Find a joint by its name and give it the four commands))
$(eval $(call ROBOTIK_LESSON,open,04-OpenRobot,simulation,Open a robot in four ways and choose))
$(eval $(call ROBOTIK_LESSON,fk,05-ForwardKinematics,simulation,Predict where an arm and a Cartesian robot go))
$(eval $(call ROBOTIK_LESSON,ik,06-InverseKinematics,simulation,Solve for a point and check the position error))
$(eval $(call ROBOTIK_LESSON,trajectory,07-FollowTrajectory,simulation,Tune a trajectory and record it in a CSV file))
$(eval $(call ROBOTIK_LESSON,straight,08-MoveStraight,simulation,Move the tool along a straight line))
$(eval $(call ROBOTIK_LESSON,cell,09-DropCube,simulation,Describe a world in C++ then in YAML))
$(eval $(call ROBOTIK_LESSON,sensor,10-ReadSensor,simulation,Compare an IMU with the encoder of a joint))
$(eval $(call ROBOTIK_LESSON,base,11-DriveBase,simulation,Drive a mobile base to a wall with a lidar))
$(eval $(call ROBOTIK_LESSON,camera,12-FindWithCamera,viewer robotik-simulation,Find a cube in the picture of a camera))
$(eval $(call ROBOTIK_LESSON,skill,13-RunSkill,simulation,Run a single skill with a deadline))
$(eval $(call ROBOTIK_LESSON,write-skill,14-WriteSkill,simulation,Register and reuse a custom skill))
$(eval $(call ROBOTIK_LESSON,two-robots,15-TwoRobots,simulation,Move two arms together in one cell))
$(eval $(call ROBOTIK_LESSON,fault,16-RecoverFromFault,simulation,Break the arm during a skill then repair it))
$(eval $(call ROBOTIK_LESSON,tree,17-BehaviorTree,simulation,Call a custom skill from a sequence))
$(eval $(call ROBOTIK_LESSON,scenario,18-RunScenario,simulation,Check the verdict of a packaged scenario))
$(eval $(call ROBOTIK_LESSON,replan,20-PlanAndReplan,autonomy,Replace a plan with a stale departure point))
$(eval $(call ROBOTIK_LESSON,learn,21-LearnFact,simulation,Teach the sorter a fact and retry a goal))
$(eval $(call ROBOTIK_LESSON,ask,22-AskHuman,autonomy,Resolve an ambiguous request))
$(eval $(call ROBOTIK_LESSON,learning,23-LearningEnvironment,simulation,Make an environment for reinforcement learning))
$(eval $(call ROBOTIK_LESSON,backend,24-CustomBackend,runtime,Test a driver without a simulator))
$(eval $(call ROBOTIK_LESSON,teleop,25-Teleoperate,runtime,Copy an arm moved by hand with other gears))
$(eval $(call ROBOTIK_LESSON,same-mission,26-SameMission,simulation,Run one mission in the simulator then on a driver))
$(eval $(call ROBOTIK_LESSON,calibrate,28-CalibrateRobot,runtime,Measure the errors of the encoders and start safely))
$(eval $(call ROBOTIK_LESSON,recover,29-RecoverHardware,runtime,Exchange two arms and unplug one then work again))
$(eval $(call ROBOTIK_LESSON,degraded,30-DegradedMode,autonomy,Welcome a person without a voice or an eye or an arm))

# The robots of the lessons: robotik-gen writes one header per robot, from the
# worlds of doc/examples/robots. It gives names to the joints: arm.shoulder().
#   $(1): header   $(2): world   $(3): id of the robot   $(4): programs that read it
define ROBOTIK_LESSON_ROBOT
$(foreach one,$(4),$(eval robotik-example-$(one).GENERATED_HEADERS += generated/robots/$(1).hpp))
$(eval $(call ROBOTIK_GENERATE,generated/robots/$(1).hpp,doc/examples/robots/worlds/$(2).world.yaml,$(3),--strict))
endef
$(call ROBOTIK_LESSON_ROBOT,Arm6,arm6,arm6,inspect joint open fk ik trajectory sensor straight cell skill fault backend same-mission calibrate)
# One header for the two arms of a world.
robotik-example-two-robots.GENERATED_HEADERS := generated/cells/TwoArms.hpp
$(eval $(call ROBOTIK_GENERATE_CELL,generated/cells/TwoArms.hpp,doc/examples/robots/worlds/two_arms.world.yaml,--strict))
$(call ROBOTIK_LESSON_ROBOT,Gantry,gantry,gantry,fk)
$(call ROBOTIK_LESSON_ROBOT,Rover,rover,rover,base)
$(call ROBOTIK_LESSON_ROBOT,SeeingArm,table,seeing_arm,camera)
$(call ROBOTIK_LESSON_ROBOT,Leader,so101,leader,teleop recover)
$(call ROBOTIK_LESSON_ROBOT,Follower,so101,follower,teleop recover)
$(call ROBOTIK_LESSON_ROBOT,Greeter,greeter,greeter,degraded)

TARGETS += robotik-example-view
robotik-example-view.DESCRIPTION := Shows a scenario of a plugin in a window, with robotik::Viewer
robotik-example-view.SOURCES := 19-ViewScenario.cpp
robotik-example-view.DEPENDS := robotik-viewer robotik-simulation

# The program of a robot in service: librobotik-runtime alone, no YAML. The tests
# read the same header.
TARGETS += robotik-example-compiled-robot
robotik-example-compiled-robot.DESCRIPTION := A mobile base set up by generated C++, without YAML
robotik-example-compiled-robot.SOURCES := 27-CompiledRobot.cpp
robotik-example-compiled-robot.DEPENDS := robotik-runtime
robotik-example-compiled-robot.GENERATED_HEADERS := generated/robots/MecanumBase.hpp
$(eval $(call ROBOTIK_GENERATE,generated/robots/MecanumBase.hpp,demos/LineFollower/worlds/grid_mecanum.world.yaml,base))
endif
