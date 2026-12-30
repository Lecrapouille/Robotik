# 🧠 Neural networks in ONNX files

[⏫ Extensions](../README.md)

A camera network finds objects in a picture. A learned controller makes a robot walk. Both are files in the ONNX format, and ONNX Runtime runs them. These headers are what every robot with such a network writes again: the preparation of the picture, the decoding of the boxes, the session on one thread, the skill that stands before it walks. They know no robot, no joint and no scenario. The network of one robot, with its own list of inputs, stays in its plugin ([LimxWalk.hpp](../../demos/HumanoidWalk/src/LimxWalk.hpp), [DuckPolicy.cpp](../../demos/MicroDuck/src/DuckPolicy.cpp)).

A camera network reads one picture. A learned controller reads several successive observations and its previous action.

![A 640 by 480 frame leaves 104 padded rows. A three-sample history places the newest block first.](inputs.svg)

| Header | What it gives (`robotik::onnx`) | Example caller |
|---|---|---|
| [YoloxDetector.hpp](YoloxDetector.hpp) | `YoloxDetector`: a detector for any of the 80 COCO kinds | [Café](../../demos/HumanoidWalk/src/Cafe.cpp), [Reception](../../demos/Reception/src/Plugin.cpp) |
| [OnnxVision.hpp](OnnxVision.hpp) | `fillAxis`, `letterbox`, `suppress`, `openModel` | [Reception face detectors](../../demos/Reception/src/PeopleDetectors.cpp) |
| [PolicyRuntime.hpp](PolicyRuntime.hpp) | `numbers`, `Session::run` | [MicroDuck](../../demos/MicroDuck/src/DuckPolicy.cpp) |
| [PolicySkills.hpp](PolicySkills.hpp) | `StandSkill`, `damp`, `clamped` | [MicroDuck](../../demos/MicroDuck/src/DuckSkills.cpp), [Humanoid walk](../../demos/HumanoidWalk/src/WalkScenario.cpp) |

A plugin asks for them in its `.mk` ([Extensions](../README.md#-use-one)). ONNX Runtime is then downloaded once, at the first build of such a plugin.

## 📷 From a pixel to a detection

**Resize once per accepted frame.** YOLOX skips invalid pictures and frames
that arrive before the configured period. For a picture of width $W$ and
height $H$, it fits the image into a square of side $S=416$.

$$
s = \min(S/W, S/H), \qquad u(i)=u_0+(i+0.5)/s-0.5
$$

Here $u_0$ is the start of the selected region. The half pixels align pixel
centres. `fillAxis` stores the two neighbours and the fractional part of $u$
once per column and row. With horizontal and vertical fractions $a,b$,
the four neighbouring intensities give one output value per channel.

$$
I=(1-b)((1-a)I_{00}+aI_{10})+b((1-a)I_{01}+aI_{11})
$$

For 640 × 480, $s=0.65$. The picture occupies the top 416 × 312 pixels.
The remaining 104 rows have value 114. YOLOX requests blue, green and red
planes, in that order. A centred resize would shift all decoded boxes.

**Decode a proposal.** The three grids use strides $d=8,16,32$.
There are $52^2+26^2+13^2=3549$ rows of 85 values. At grid cell $(i,j)$,
the first four values give the centre and size in original image pixels.

$$
(c_x,c_y)=\frac{d}{s}(i+r_0,j+r_1), \qquad
(w,h)=\frac{d}{s}(e^{r_2},e^{r_3})
$$

For class index $k$, the score is $r_4 r_{5+k}$. For example, an object
score of 0.8 and a cup score of 0.6 give 0.48. The default threshold of
0.3 keeps that proposal. A score does not identify a particular cup.

**Remove repeated boxes.** Within each class, `suppress` visits proposals
in descending score order. It drops a proposal if its intersection over
union with a kept box exceeds the configured overlap.

$$
\operatorname{IoU}(A,B)=\frac{|A\cap B|}{|A|+|B|-|A\cap B|}
$$

Finally the detector clips the boxes to the image and publishes their
centres. The tracker handles identity across frames.

## 🚶 From joint readings to targets

**Load the contract.** `numbers` reads a numeric array and checks its length.
The joint order in the contract also orders the angles, speeds, gains and
action scales. Swapping two joints can preserve the shape and still command
the wrong motor. `Session` sets both ONNX thread counts to one. Inference
can allocate and has no hard real-time guarantee.

**Build one sample.** LimX uses $N$ joints. Rotate the world down direction
into the IMU frame with the inverse orientation. Append the values below
in order, using the scales and clipping bounds from the contract.

| Values | Count |
|---|---:|
| Angular velocity, projected gravity, requested forward, lateral and yaw speeds | 9 |
| Joint positions relative to the reference posture | $N$ |
| Joint speeds | $N$ |
| Previous clipped actions | $N$ |

For 31 joints this gives $9+3N=102$ floats. With a history of $H$ samples
the input shape is $[1,H(9+3N)]$. At reset the previous actions are zero.
The first sample fills all slots. Later samples enter at the front and the
oldest drops out. Keep the same drive across consecutive walking skills.

**Convert actions to angles.** For output $a_i$, clipping bound $C$,
joint scale $s_i$ and reference angle $q_i^0$, the target is

$$
q_i^*=q_i^0+s_i\,\operatorname{clamp}(a_i,-C,C).
$$

For example, $q_i^0=0.2$ rad, $s_i=0.25$ rad and a clipped action of
$-0.4$ give a target of $0.1$ rad. The joint controller tracks this angle.

**Check balance at every step.** With physics step $\Delta t$ and
decimation $D$, the nominal policy period is $D\Delta t$. The motor loops
keep the last targets between updates. If the IMU is missing or invalid,
or if projected gravity has $g_z>-0.5$, the drive requests zero joint
velocity for damping and reports the cause. Upright gives $g_z=-1$.
