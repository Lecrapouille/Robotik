# 👀 Perceiving people

[⏫ Concepts](README.md)

A reception robot must know who is in front of it, how far each person is, and who comes to the desk. A camera gives none of this: it gives an image of 1280 × 720 pixels, thirty times a second. This page explains the steps that turn the images into beliefs about people, the algorithm chosen at each step, and why. The robot of `demos/Reception` uses all of them.

## 🧭 The chain

Each step is a stage of the perception pipeline of the mission (`PerceptionPipeline`, `Autonomy/Perception/CameraDetector.hpp`). A stage reads the image and the detections of the stages before it, and adds to them. The last result goes into the beliefs (`Beliefs`):

```mermaid
flowchart LR
    image[Camera image<br/>colour + depth] --> yolo[YoloxDetector<br/>boxes of people]
    yolo --> depth[DepthEstimator<br/>a 3D point per box]
    depth --> track[PersonTracker<br/>same id from image to image]
    track --> face[FaceIdentity<br/>same id when the person comes back]
    face --> beliefs[Beliefs<br/>person_1, person_2 ...]
    beliefs --> tree[Behavior tree<br/>approaching, seen, heard]
```

`DepthEstimator` and `PersonTracker` are in the core: they work for any robot. The networks are in the demos, with ONNX Runtime: `YoloxDetector` (`demos/common/YoloxDetector.hpp`, any of the 80 COCO kinds, shared with HumanoidWalk, which finds cups with it; its network is `robotik.limx.object_detector`, in the pack of the LimX) and `FaceIdentity` (Reception only).

## 🎭 First a mock

Without a renderer there is no image: a test in CI, or `robotik-run`, cannot run a detector. The scenario can ask for the truth in place of the detectors, as for the objects ([perception fidelity](../reference/glossary.md)). The scenarios of the Reception demo do it, so they run the same in every host:

```yaml
perception: { fidelity: truth }   # true positions of the people: no camera picture
```

To see the detectors at work, write `fidelity: sensed` and run the scenario in `robotik-sim`, with or without its window (`--headless`). `robotik-run` has no OpenGL and refuses it ([Simulated and real sensors](12-simulated-and-real-sensors.md)).

With `truth`, the mission writes the true position of each visible actor into the beliefs, under the id of the actor (`woman`). With `noisy_truth`, it adds noise and drops some observations. A hidden actor is not seen. The run report says which mock was used. The skills and the tree do not change: they read the beliefs, whatever filled them.

## 🧍 Find the people: YOLOX

A person detector is a neural network. It takes an image and gives boxes with a score. RobotIK uses **YOLOX-Nano** (Megvii, Apache-2.0): 3.6 MB, a few milliseconds per image on a processor.

The image is scaled into a square of 416 pixels, with grey borders where it does not fill the square. The network cuts this square into three grids of cells (8, 16 and 32 pixels wide). Each cell proposes one box, a score "there is an object here", and a score per class. The score of a person is the product of the first score and the score of the class `person`. The stage keeps the boxes above 0.3, then removes each box that covers a better one by more than 45 % (non-maximum suppression).

YOLOv8 and YOLO11 of Ultralytics are more accurate, but their license is the AGPL-3.0. A program that uses them must be published under the same license, which closes the commercial license of RobotIK. YOLOX has the same idea and a free license.

## 📏 How far: the depth, then the size

The RealSense D435 of the head gives a depth image next to the colour image. `DepthEstimator` takes the median depth around the centre of the box, which falls on the body. With the lens model, the pixel and the depth give a point in front of the camera.

The depth of the D435 gets worse with the distance: its error grows with the square of the distance, about 2 % at 2 m. The door of the hall is 8 m away. Beyond 5 m, `PersonTracker` also uses the height of the box. A person of height $H$, seen $h$ pixels tall by a lens of focal length $f$ (in pixels), is at the distance $d = f H / h$. The two distances are mixed, each with the weight of its precision. $H$ is 1.7 m: a child looks farther than it is, by the ratio of the heights.

![A side view of a camera: a person of height H at distance d is seen h pixels tall at the focal length f, so d = f · H / h. Under 5 m the depth image gives the distance; beyond, the height of the box is used too.](images/person-distance.svg)

## 🔢 The same person from image to image: the tracker

A detector sees each image alone. The tracker links the box of this image to the box of the image before. It follows the method of ByteTrack (Zhang and others, 2022), on the floor and not in the image.

Each person followed is a **track**: a position and a speed on the floor, smoothed by a Kalman filter with a constant speed. At each image, the filter first predicts where each track is now. Then the boxes are matched to the predictions, the nearest pairs first, within 1 m:

1. The sure boxes (score of 0.5 or more) are matched to all the tracks.
2. The unsure boxes (from 0.1 to 0.5) are matched to the confirmed tracks that are left. A person half hidden behind another one gives an unsure box: it keeps the track alive, but it never starts a new one.

A sure box that matches nothing starts a track. A track gets its id after three matches, so one false box makes no person. A track without a match for one second is dropped. Its id is never used again. The belief of a track is `person_<id>`.

![A sure box that matches no track starts a new track without an id. After three matches the track is confirmed as person_7. A sure or an unsure box within 1 m keeps it alive. Without a match for one second it is dropped, and its id is never used again.](images/person-track.svg)

Two people who cross very close may swap their ids: the tracker does not look at their appearance. The face, below, repairs this for the people who come back.

## 🪪 Who it is: the face

A track lives while the person stays in view. When a visitor leaves and comes back, the tracker gives a new id. To give the same id again, the robot needs to recognise the face.

**YuNet** (OpenCV Zoo, MIT) finds the faces and five points on each: the two eyes, the nose, the two corners of the mouth. The stage takes the face in the upper half of the box of a track, then turns, scales and moves it so that its five points fall on five fixed places of a square of 112 pixels (a similarity transform, fitted by least squares). **SFace** (OpenCV Zoo, Apache-2.0) turns this square into 128 numbers, the **embedding** of the face.

Two embeddings of the same person point in nearly the same direction. Their cosine is near 1, and SFace says it is the same person above 0.363. A person is not in two places: an identity seen on another track less than a second ago is not given to this face. The people of the simulation are made from the same body of MakeHuman, and a child can look like its mother to SFace. A face that matches no one starts a new identity, named after the track where it was first seen. A person who comes back on a new track gets the old id, so the beliefs about this person, and what the robot remembers of it, stay. Each new view of a known face moves the mean embedding of the person, which gets surer.

![The box of a track gives the upper half of the body. YuNet finds the face and five points, the face is aligned into a square of 112 pixels, and SFace turns it into 128 numbers. The cosine with each known face decides: above 0.363 the old id comes back, else a new identity starts.](images/person-face.svg)

The ArcFace models of InsightFace are more accurate, but they are for research only, not for a product. SFace has a free license.

A face must be about 64 pixels wide to be recognised: with 720 pixels over 42 degrees, this is a face at 2.2 m. The robot sees a person far away, but it knows who it is only near the desk.

## 🚶 Who comes: the speed toward the robot

The tracker gives a speed. The part of this speed on the line from the person to the robot is the **approach speed**: positive when the person comes nearer, negative when it goes away, zero when it passes by. The query `(approaching p)` holds when this speed is 0.25 m/s or more and the person is nearer than 5 m. The query has no hysteresis: a tree that must not change its mind keeps what it decided with `(memory k)`.

![A top view: the tracker gives the speed v of the person. Its part on the line from the person to the robot is the approach speed.](images/approach-speed.svg)

## 👁 Look at the person: the gaze

The skill `LookAt` of the plugin turns the head toward the face of the person the robot attends to. The point of the face is the belief, lifted to 1.5 m above the floor. Seen in the frame of the yaw link of the head, the point gives the turn left or right, atan2(y, x). Seen in the frame of the pitch link, it gives the turn up or down, $\operatorname{atan2}(-z, \sqrt{x^2 + y^2})$. The joints move at 1.5 rad/s at most, inside their limits. Below 0.02 rad of error they do not move, so the head does not shake. When the person is not seen any more, the head looks at the last place seen for two seconds, then to the front.

## 🎯 Whom to look at: the attention

The node `Attend` chooses one person among the people seen. Each person gets a score: 2 when the person comes and was not greeted, 3 when the person spoke to the robot and got no answer, and 1 / (1 + distance). The robot changes to another person only when its score is greater by 0.5. Without this margin, the head would jump between two people at the same distance.

## 👂 Hear: a perfect transcript first

A `microphone` sensor of the world file hears the sentences of the story said within its range. The robot gets the words of a sentence when the sentence ends, as with a real speech recognizer. The speaker is named as the robot knows it: the person of its beliefs nearest to the voice, within 1 m, or `unknown`. It is a mock of speech recognition and of the direction of the sound, written in the run report. The robot speaks with a `speaker` actuator; its sentences go into the story, so that `(said robot hello)` can start an event.

A sentence of the story may carry its meaning: the slots it tells (`name: Alice Dupont`) and asks. With `hearing: { fidelity: meaning }`, the microphone gives these slots with the words: a second mock, of the understanding. The check-in of Reception reads the slots and asks for the missing ones. With `text`, the robot gets the words only; a language model that finds the slots is future work.

## 🚧 Limits

- The networks are trained on photos. The people of the simulator are rendered models: check that the detector finds them. If it does not, the simulator knows the true boxes of the actors, and can make the images to train it again.
- The tracker matches on the floor only. Two people who cross closer than the gate may swap their ids until a face repairs it.
- The distance from the box height assumes a standing adult of 1.7 m, and a box not cut by the edge of the image.
- No detector runs in `robotik-run`: it draws no picture. A scenario for it must ask for a mock (`fidelity: truth`); `robotik-sim --headless` draws the pictures offscreen.
- The person detector runs 10 times a second and the face search twice a second, on the part of the image above the shoulders of the people not told yet. On a 30 Hz camera this keeps the simulator at real time (about 0.1 s of computing per simulated second). A child close behind an adult may stay inside the box of the adult and be missed.
- The microphone has no noise and never misses a word. Its speaker is the nearest belief, which may be wrong when two people talk side by side.

## 📁 Source

| File | What |
|------|------|
| `include/RobotIK/Autonomy/Perception/PersonTracker.hpp` | The tracker |
| `include/RobotIK/Autonomy/Beliefs.hpp` | `WorldPerson`, `approachSpeed`, `remember` |
| `src/RobotIK/Autonomy/BeliefQueries.hpp` (private) | The queries on the beliefs |
| `include/RobotIK/Robot/Sensors/Microphone.hpp`, `Robot/Actuators.hpp` | The microphone and the speaker |
| `demos/common/YoloxDetector.hpp` | YOLOX with ONNX Runtime, the kinds of objects chosen by name |
| `demos/Reception/src/PeopleDetectors.cpp` | YuNet and SFace with ONNX Runtime |
| `demos/Reception/src/ReceptionSkills.cpp` | `LookAt`, `Say`, `Attend`, `Remember` |

## 🔗 See also

- [Skills, the scheduler and behavior trees](07-skills-and-behavior-trees.md#-reactive-behaviors): the conditions on the beliefs, and the reactive behaviors.
- [Story file](../reference/07-story-file.md): how the people of the simulation move and talk.
- [Reception scenarios](../../demos/Reception/README.md)
