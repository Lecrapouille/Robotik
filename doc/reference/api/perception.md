# 👁 Perception and beliefs

[⏫ API reference](README.md)

Headers: `RobotIK/Autonomy/Perception/CameraDetector.hpp`, `Detection.hpp`, `Beliefs.hpp`, `RobotIK/Robot/Sensors/Camera.hpp`.

**Write a detector:**

```cpp
class RedBlobDetector final: public robotik::CameraDetector
{
public:
    void detect(robotik::CameraFrame const& p_frame, robotik::Detections& p_out) override
    {
        // read p_frame.rgb, p_frame.depth, p_frame.intrinsics, p_frame.pose; push what you find:
        robotik::Detection d;
        d.label = "red_cube";
        d.confidence = 0.9f;
        d.center = { 120.0f, 80.0f };          // pixels
        // d.position = ... (optical frame, metres) if you know the depth
        p_out.items.push_back(d);
    }
};

// in ScenarioLogic::setup:
p_mission.perception().add<RedBlobDetector>();
```

**Several cameras.** `perception()` runs on the pictures of every camera. A stage that follows things from one picture to the next, such as `PersonTracker`, would mix the pictures of two cameras: give each camera its own detectors, by name.

```cpp
p_mission.perception("left.wrist").add<RedBlobDetector>();
p_mission.perception("cell.hall").add<robotik::PersonTracker>();
```

`Mission::findDetections(camera)` gives what one camera saw on its last picture. The pictures of a step are read from the oldest to the newest. A picture that comes late is placed where the robot was when the camera took it (`CameraFrame::base`), and a sighting older than what is known changes nothing.

`Detection`: `label`, `id` (fiducial id or -1), `confidence`, `box` (pixels), `center` (pixels), `position` (optional, optical frame), `pose` (optional).

**Read beliefs** (in a skill, through `p_context.beliefs`):

| `Beliefs` | Does |
|--------------|------|
| `find(name)` | `WorldObject*` or null |
| `objects()` | All beliefs |
| `observe(name, point, confidence, stamp)` | Update a belief |
| `add(name, position, size)`, `place(...)` | Declare / move a belief |

`WorldObject`: `name`, `position`, `size`, `confidence`, `seen` (time), `observations`, `observed()`, `top()`.

Other sensors (`RobotIK/Robot/Sensors/`): `Imu`, `RangeScanner`, `ForceTorqueSensor`. All derive from `Sensor` (`name()`, `frequency()`, `countSamples()`, `stamp()`), and their readings derive from `Measurement` (time stamp, frame, sequence, validity). A skill reads them through `Robot::sensors()`, read only; the runtime adds them (`RobotRuntime::addSensor`) and sets their image source and noise seed.

Sensor rates use `Frequency`. Each `NoiseModel<Quantity>` carries the unit of its channel: acceleration, angular velocity, force, torque or length. Lidar distances use `Lengthf`, which keeps the float precision of the buffer.
