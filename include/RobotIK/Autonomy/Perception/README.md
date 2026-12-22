# 📁 Autonomy/Perception

[⏫ Autonomy](../README.md)

A camera gives pixels; the robot needs objects and people with a position. Perception is the chain between the two. RobotIK knows what a `CameraDetector` is, not which algorithms exist: color blobs, AprilTag or YOLO live in the plugins and plug in here. The stages of a `PerceptionPipeline` run in order on the same `Detections`, so a later stage can refine what an earlier one found. The mission then writes the detections into the beliefs.

![UML class diagram of Autonomy/Perception: PerceptionPipeline owns CameraDetector stages that fill Detections made of Detection items; DepthEstimator, PersonTracker and your detector derive from CameraDetector; the Beliefs observe the Detections; localize uses Landmark positions.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [CameraDetector.hpp](CameraDetector.hpp) | the interface of a stage, `PerceptionPipeline`, and `DepthEstimator` |
| [Detection.hpp](Detection.hpp) | what a detector found, in the image and in the camera frame, with the camera pose |
| [PersonTracker.hpp](PersonTracker.hpp) | follows people from image to image (ByteTrack method, floor coordinates) |
| [Localization.hpp](Localization.hpp) | estimates the robot pose from markers whose map positions are known |

## 🧭 Rules

A detection is in the image and, at best, in the camera frame. Turning it into robot or world coordinates is the job of the beliefs or of `localize`, which use the camera pose stored with the detections.

## 🔗 See also

- [Perceiving people](../../../../doc/concepts/10-perceiving-people.md)
- [Simulated and real sensors](../../../../doc/concepts/12-simulated-and-real-sensors.md)
- [Truth and belief](../../../../doc/architecture/10-truth-and-belief.md)
