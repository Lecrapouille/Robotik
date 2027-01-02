# 📏 Calibrate a robot

[⏫ Guides](README.md)

Two robots of the same model do not read the same angles in the same posture, because nobody mounts an encoder at the exact same place twice. The **calibration** of a machine is the list of these errors. This guide measures them, keeps them in a file, and makes the program refuse the file of another machine.

The program [25-CalibrateRobot.cpp](../../examples/25-CalibrateRobot.cpp) does all the steps without hardware.

## 🗂 What goes where

| Data | The same for | Where |
|------|--------------|-------|
| Links, axes, limits | all the robots of the model | the URDF, or the header of [`robotik-gen`](compile-a-robot.md) |
| Gear ratio, direction of a motor, address on the bus | all the robots of the model | the driver |
| Error of each encoder, serial number | one machine | its calibration file |

So one program runs on all the robots of a model, and each robot has its own file.

## 🔢 1. Give the number of the machine

The driver says which machine is at the end of the cable:

```cpp
[[nodiscard]] Identity identity() const override
{
    return { "robot_6axes", m_bus.readSerialNumber() };
}
```

The first field is the model, as `<robot name="...">` in the URDF. Leave a field empty when the machine cannot give it.

## 📐 2. Measure the errors

Start the robot without calibration. Put each joint at a position that you know, for example a mark or a mechanical stop. Then read it. If the error is so large that `activate` refuses the robot (a joint outside its limits), `joints.position()` still gives what was read.

```math
offset = q_{known} - q_{read}
```

$q_{known}$ is the real position of the joint and $q_{read}$ the one that the program reads, in radians or in metres. Example: the joint is on the mark of 0 rad and the program reads -0.25 rad. The offset is 0.25 rad.

```cpp
robotik::Calibration calibration;
calibration.model = arm.robot().model().name;
calibration.serial = "A0042";
robotik::JointSet const& joints = arm.robot().joints();
for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
{
    calibration.offsets.set(joints.name(id), 0.0_rad); // no error
}
calibration.offsets.set("joint2", 0.25_rad);
std::ofstream("A0042.calibration") << robotik::toText(calibration);
```

The file is a text:

```text
# Measured on 2027-01-01.
model robot_6axes
serial A0042
offset joint1 0 rad
offset joint2 0.25 rad
offset joint3 0 rad
offset joint4 0 rad
offset joint5 0 rad
offset joint6 0 rad
```

A joint that turns is in `rad`, a joint that slides in `m`. Every joint has its line, with 0 when its encoder is right: a file cut in the middle is then refused, and not read as a robot without errors. A line that starts with `#` is a comment.

If the [hardware profile](compile-a-robot.md#-describe-the-motors) of the robot has `require: [calibration]`, the robot does not start without a calibration. To measure the errors, give it first a calibration with 0 for every joint.

## ▶ 3. Use the file at each start

```cpp
robotik::Result<robotik::Calibration> const calibration =
    robotik::loadCalibration("/etc/robotik/A0042.calibration");
if (!calibration) { /* print calibration.error(), stop */ }
if (auto const fits = arm.setCalibration(calibration.value()); !fits) { /* the same */ }
if (auto const started = cell.activate(); !started) { /* the same */ }
```

Call `setCalibration` before `activate`. Then the whole program uses the positions of the model. The driver continues to read and write the values of its encoders: it does not know the calibration.

## 🛑 What the start refuses

| Refused | By | Have the motors power? |
|---------|----|------------------------|
| A file for another model, an unknown joint, a joint without its line, a wrong unit | `setCalibration` | no |
| A machine of another model | `activate` | no |
| A machine with another serial number, or that does not give it | `activate` | no |
| A machine without what the hardware profile asks: a calibration with the serial number, a serial number, its motors, a revision | `activate` | no |
| A joint that the driver does not measure, or without a valid position | `activate` | no |
| A joint outside its limits by more than 0.05 rad or 5 mm | `activate` | no |

If a joint is outside its limits and the file is the right one, move the arm by hand inside its limits, then start again.

## 🚧 Limits

- An error of some degrees stays invisible when the serial number is right and the joint is inside its limits. Check a known posture after each repair.
- RobotIK does not know that somebody replaced a motor or a gearbox. Measure the offsets again.
- The file is not signed. Protect it with the rights of the system: the program reads it, and only the person who calibrates writes it.
- A simulator has no encoder: `activate` refuses a calibration there.

## 🔗 See also

[Backends](../architecture/07-backends.md#-the-contract-of-a-backend): how a real robot starts, and what its driver must do.

[RecoverHardware](../../examples/26-RecoverHardware.cpp): two arms whose calibrations were exchanged, then one that was replaced while its cable was out.
