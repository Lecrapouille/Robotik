# 📷 A real camera

[⏫ Tutorials](README.md)

Until now the cameras of the robots showed the simulated world. In this tutorial a real USB webcam gives the images, and a face detector finds your face in them. First the webcam is alone, without a robot. Then a simulated arm carries it and turns to look at you: the robot is still simulated, only its eyes are real. This is the first step from the simulator to the hardware.

You use the `Webcam` tutorial plugin, in `doc/tutorials/Webcam/`. It needs OpenCV (`opencv4` for pkg-config, with its modules `videoio`, `dnn` and `objdetect`) and a webcam. Without a webcam the scenarios still run: the robot sees nothing, or a video file.

## 🔌 1. Find your webcam

Plug the webcam in. Linux gives it a device file:

```bash
ls /dev/video*
```

A webcam often gives two files: `/dev/video0` gives the images, `/dev/video1` gives only data about them. The scenarios use `/dev/video0`. If you have two cameras, `v4l2-ctl --list-devices` (package `v4l-utils`) tells which file is which.

## 👁 2. The webcam alone

Build the plugin. The first build downloads the face detector, YuNet (2 MB). Then open the scenario `watch` in the simulator:

```bash
make robotik_webcam
cd build/linux-gcc-debug/lib/robotik/plugins/Webcam
../../../../bin/robotik-sim scenarios/watch.scenario.yaml
```

The simulator opens paused, and a paused run asks the camera for no image: the `webcam` window says `No frame yet`. Press **Play**. The `webcam` window then shows the images of your webcam, not the simulated world, with a green box around your face. The 3D scene is empty: there is no robot.

Open `worlds/watch.world.yaml`. The webcam is a device of the cell, fixed in the world, and the world has no entity:

```yaml
world:
  id: watch
  cell:
    sensors:
      webcam:
        type: camera
        position: [0.0, 0.0, 0.5]
        rpy: [-1.5708, 0.0, -1.5708]
        fov: 45
        resolution: [640, 480]
        frequency: 15
```

The world file does not say that the camera is real. It says where the camera is, what it sees (field of view, resolution) and how often it is read. If your webcam sees more or less than 45 degrees vertically, change `fov`: the angles computed from the image come from it. A world without a robot needs at least one device of the cell ([A cell without robot](../reference/02-world-file.md#a-cell-without-robot)).

The scenario gives the device in its parameters:

```yaml
parameters:
  device: /dev/video0     # a V4L2 device, a camera number (0), or a video file
  duration: 60.0          # s, then the run ends
```

Change `device` to the path of a video file (`.mp4`, `.avi`) to run without a webcam: the detector finds the faces in the video, which plays in a loop. This is a good way to test the same images again and again.

## ▶ 3. Without a window

The same scenario runs without the simulator:

```bash
../../../../bin/robotik-run scenarios/watch.scenario.yaml --real-time
```

Stay in front of the webcam. After one minute the run ends. Your numbers will be different:

```text
Webcam: images from /dev/video0
[PASS] (>= webcam.frames 0)  (webcam.frames = 1494)
[PASS] (>= webcam.faces 0)  (webcam.faces = 379)
[PASS] default                  seed=1      controller succeeded at 60.01 s  time=60.01
```

`webcam.frames` is the number of images received, `webcam.faces` the number of times the face was seen. The assertions always pass. They only print the values, so that a computer without a camera passes the test too.

Why `--real-time`? The simulated clock goes as fast as the computer can. One minute of simulation takes a few seconds, and the webcam gives 30 images a second of real time: the detector would see a few images only. With real hardware, the clock of the run must follow the real time. The simulator runs in real time by default.

## 🦾 4. Give the webcam to an arm

The scenario `look` puts the same webcam on the base of a 6-axis arm. The arm turns to look at your face:

```bash
../../../../bin/robotik-sim scenarios/look.scenario.yaml
```

Press **Play**, then move to your left: the arm turns to its left, toward you. The arm points its tool at your face, as if its eyes were where the webcam is. Leave the image: after one second the arm goes back home.

In `worlds/look.world.yaml` the camera is a sensor of the robot, with the same lines as in `watch`. Its pose is now in the base frame of the robot: put the webcam 50 cm above the base of the robot, looking forward. Here the base of the robot is in front of you, on the desk.

`robotik-run scenarios/look.scenario.yaml --real-time` prints one more value, `webcam.yaw`: where the arm looks at the end, in radians from its home pose, positive to its left.

## 🔧 5. Where the images come from

A RobotIK camera does not make its images. It asks a *frame source* ([Camera.hpp](../../include/RobotIK/Robot/Sensors/Camera.hpp), `FrameSource`). In the simulator the source is the renderer. Here it is `UsbCamera`, in `src/UsbCamera.cpp`. The scenario logic of `watch`, `WatchLogic` (`src/WatchLogic.cpp`), finds the camera on the cell (`watch`) or on the robot (`look`), then connects the webcam in `setup`. The logic of `look`, `LookLogic`, derives from it and adds the arm:

```cpp
robotik::SimulatedCell& cell = p_simulation.cell();
auto* found = cell.devices().sensors().find<robotik::Camera>("webcam");
// ... else on each robot of cell.runtimes()
auto webcam = std::make_unique<UsbCamera>();
if (robotik::Result<void> opened = webcam->open(device, k.width, k.height); opened)
{
    camera.setSource(webcam.get());
    m_webcam = std::move(webcam);
}
```

`UsbCamera` reads the webcam with OpenCV (`cv::VideoCapture`) in a thread of its own. The camera gives an image when it has one, and reading it waits until then. The step loop of the mission must not wait for the camera, so the thread keeps the last image, and `capture` copies it without waiting. It resizes the image to the resolution of the world file and turns it from BGR, the order of OpenCV, to RGB.

If the device does not open, `setup` prints a message and the run goes on without images (the text says "robot" also in `watch`):

```text
Webcam: cannot open the camera '/dev/video0' (plugged in? another program using it?); the robot sees nothing
```

The rest of the code does not know that the camera is real. A skill, a detector or a behavior tree works the same with the renderer, with a test that makes pixels, and with a webcam.

## 🙂 6. From the face to the arm

The mission gives every image of every camera to its perception pipeline. The scenario logic adds one stage to it, `FaceDetector` (`src/FaceDetector.cpp`). It runs YuNet ten times a second and keeps the largest face. A webcam gives no depth, so the detector guesses the distance from the width of the face: a face is about 15 cm wide. With the focal length `fx` of the camera, in pixels, a face seen `w` pixels wide is at `fx × 0.15 / w` metres. The detection carries this point, and the mission writes it in the belief `face`.

`LookLogic::act` reads the belief, never the truth. There is no truth here: the person is real, the simulator does not know where you are.

```cpp
robotik::WorldObject const* face = p_context.beliefs.find("face");
if (face != nullptr && robotik::observed(*face) &&
    p_context.time - face->seen < m_lost_after)
{
    robotik::Vector3 const at = robotik::toBase(p_context, face->position);
    yaw = robotik::Radians(std::atan2(at.y, at.x));
    // ...
}
```

In `watch` there is no arm: `WatchLogic` has no `act`, and the belief `face` is in the world frame. In `look`, `LookLogic::act` moves the arm: the base joint turns toward the face, and the wrist tilts so that the tool points at it. The targets are smoothed over 0.3 s, because the detector moves by a few pixels from one image to the next.

`reset` declares the belief and its gate. The mission rejects an observation more than 10 cm away from the belief, so that one wrong detection does not move an object on a table. A head moves faster than a box: the logic sets the gate to 3 m, the parameter `face_gate` of the scenario. The parameters `lost_after` (1 s) and `smoothing` (0.3 s) of `look` tune the arm.

## 🚧 Limits

- The intrinsics are those of the world file, not of your webcam. Calibrate the webcam for exact angles.
- The distance comes from the width of a face: a child or a face seen from the side seems farther.
- The clock of the run is the simulated clock, paced by `--real-time`. On a real robot it would be a `SteadyClock` (`SimulatedCell::useClock`).
- Not in the web page: it has no access to a USB camera.

## 🔗 Next

The next step is a real microphone: the words that you say go to the [chatbot](11-a-robot-that-talks.md) instead of a script. The [Perceiving people](../concepts/10-perceiving-people.md) concept explains how the Reception demo tracks several people and tells them apart by their faces.

The keys of the `cell:` section of a world, where the camera of `watch` is: [Devices of the cell](../reference/02-world-file.md#-devices-of-the-cell).
