# 📁 Robot/Sensors

[⏫ Robot](../README.md)

A sensor must work the same in the simulator and on the robot. The part that does not change (the reading it publishes, its frequency, its delay) is in these classes. The part that changes is a source: in the simulator the sensor computes its values from the physics, and on a robot a driver gives them through a `SensorSource` or, for a camera, a `FrameSource`.

`Sensor` decides when to measure. `TypedSensor<Reading>` adds one typed reading, its delay and its source. Errors are added by a `NoiseModel` and delays by a `LatencyBuffer`, in a fixed order, so a run with the same seed gives the same readings.

![UML class diagram of Robot/Sensors: TypedSensor, Camera and Microphone derive from Sensor; Imu, RangeScanner and ForceTorqueSensor derive from TypedSensor; TypedSensor holds a SensorSource and a LatencyBuffer; Camera holds a FrameSource and owns a CameraFrame that owns an Image.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [Sensor.hpp](Sensor.hpp) | the base class: name, frequency, count of samples, `sample` and `deliver` |
| [TypedSensor.hpp](TypedSensor.hpp) | a sensor with one typed reading, its delay, and `SensorSource`, the plug of a driver |
| [Imu.hpp](Imu.hpp) | inertial measurement unit (IMU): movement and tilt |
| [RangeScanner.hpp](RangeScanner.hpp) | lidar: distances to obstacles along beams |
| [ForceTorqueSensor.hpp](ForceTorqueSensor.hpp) | force and torque on a link, such as a wrist |
| [Camera.hpp](Camera.hpp) | camera, its intrinsics, `CameraFrame` and `FrameSource` (simulator, USB, test) |
| [Image.hpp](Image.hpp) | the only image type: pixels from the top-left corner, no OpenGL nor OpenCV |
| [Microphone.hpp](Microphone.hpp) | the words spoken near the robot, as text |
| [Noise.hpp](Noise.hpp) | `NoiseModel` (bias, random error, resolution, limits) and `LatencyBuffer` |

## ⏱ Real time

`sample`, `deliver` and `invalidate` are `noexcept` and allocate nothing after `prepare`. A sensor that does not fit its robot (an unknown link) returns an error from `prepare`, before the run. A camera given a source in `setup` is never drawn by a view.

## 🔗 See also

- [Simulated and real sensors](../../../../doc/concepts/12-simulated-and-real-sensors.md)
- [World file: sensors](../../../../doc/reference/02-world-file.md)
- [Glossary: sensor, latency, noise model](../../../../doc/reference/glossary.md)
