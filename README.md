<div align="center">

# semantic-grasp-sort

**Name the objects. The robot finds them, grasps them and drops each one through the hole of its shape.**

[![Middleware](https://img.shields.io/badge/ROS_2-Humble-22314E)](https://docs.ros.org/en/humble/)
[![Detection](https://img.shields.io/badge/GroundingDINO-open_vocabulary-8A63D2)](https://github.com/IDEA-Research/GroundingDINO)
[![Segmentation](https://img.shields.io/badge/Segment_Anything-ViT--B-1F6FEB)](https://github.com/facebookresearch/segment-anything)
[![Pose](https://img.shields.io/badge/PCL-ICP_in_C++-00599C)](https://pointclouds.org/)
[![Thesis](https://img.shields.io/badge/Thesis-PDF-D9772B)](https://drive.google.com/file/d/1-g2KR2vEGqs08c-eGh18Ury6Ij95Afkh/view?usp=sharing)

<img src="docs/media/hero.webp" width="100%" alt="A UR5 arm picks up a cube, a cylinder, a heart and a star one after another and places each into the matching hole of a wooden box">

*One run on the real robot, in fifteen photos. [Watch the video](https://drive.google.com/file/d/1lchcGoLG_MkdSDwfpWdgDptCE-CSb-gN/view).*

</div>

The children's toy with the shape-sorting box, solved by a UR5. The vision models were **never trained on these objects**:
what to look for is a sentence, *“white star, white heart, yellow circle, white cube”*.

<img src="docs/media/numbers.svg" width="100%" alt="65 of 80 objects sorted end to end on the real robot; 0 images of training data: the shapes are named in a sentence; 95 % segmentation success on the real robot; 6D pose for every object, from one RGB-D image">

<div align="center">

[How it works](#how-it-works) · [Does it work?](#does-it-work) · [Limits](#limits) · [Quick start](#quick-start)

</div>

---

## How it works

<img src="docs/media/how-it-works.svg" width="100%" alt="A sentence and a camera image go to GroundingDINO, which draws boxes, and SAM, which cuts out masks. The mask picks points from the depth cloud, ICP aligns a CAD model to them, and MoveIt picks the object up and drops it into the matching hole.">

<table>
<tr>
<td width="50%"><img src="docs/media/perception.webp" width="100%" alt="The camera image turns into boxes, masks and scores for each object"></td>
<td width="50%"><img src="docs/media/icp.jpg" width="100%" alt="Point cloud from the camera, estimated object poses, and both on top of each other"></td>
</tr>
<tr>
<td><b>What and where</b><br>Boxes from GroundingDINO, masks from Segment Anything. The star's mask is incomplete; that will matter below.</td>
<td><b>The exact pose</b><br>ICP moves a CAD model until it fits the measured points. The mask gives it a good first guess.</td>
</tr>
<tr>
<td><img src="docs/media/wrist-turn.jpg" width="100%" alt="The gripper holding the star before and after turning the wrist"></td>
<td><img src="docs/media/gazebo.jpg" width="100%" alt="The same task in the Gazebo simulator"></td>
</tr>
<tr>
<td><b>Fitting the hole</b><br>The wrist turns the object until it lines up with the opening.</td>
<td><b>Rehearsed in simulation</b><br>The same nodes run in Gazebo and on the real arm.</td>
</tr>
</table>

### Who decides what

| Question | Answered by | Because |
|---|---|---|
| Where is the “white star”? | **GroundingDINO** | it understands words, so a new object is a new phrase |
| Which pixels are the star? | **Segment Anything** | the pose needs a clean outline, not a box |
| Where is it in space, and how is it turned? | **ICP** on the depth points | geometry is more exact than any guess from an image |
| How to get there? | **MoveIt** | it finds joint motions that keep the arm from hitting itself |

---

## Does it work?

20 trials on the real robot and 20 in simulation, four objects each.

<img src="docs/media/funnel.svg" width="100%" alt="Real robot: of 80 objects, 76 segmented, 72 with a correct pose, 65 sorted. Simulation: 80, 73, 71, 69.">

On the real robot **most losses happen in the last step**: the object is found, and slips or misses the hole. In simulation most are lost
earlier: the models sometimes take one shape for another, for example a circle for a heart.

<img src="docs/media/shapes.svg" width="100%" alt="Objects sorted out of 20 on the real robot: circle 18, heart 18, square 18, star 11. In simulation: 19, 16, 18, 16.">

**The star is the hard one.** Its mask is often incomplete, so its pose is less exact, and its slanted sides slide when the gripper closes.

<details>
<summary><b>The numbers per step</b></summary>
<br>

| | Real robot | Simulation |
|---|---|---|
| Segmentation | 95.0 % | 91.3 % |
| Pose, if segmented | 94.7 % | 97.3 % |
| Pick and place, if the pose was found | 90.3 % | 97.2 % |
| **Sorted, start to end** | **65 of 80** | **69 of 80** |

The thesis also reports 88.8 % for both. That score gives a third of a point for every step passed, so it is higher than the share of objects that end up in the box.

</details>

---

## Limits

- **The camera looks from one fixed pose**, before the motion starts. If an object is moved after that, the robot does not notice.
- **The prompt needs colours**, and the tops of the objects are painted to stand out.
- **Each shape needs a CAD model** for the exact pose. The words are open, the geometry is not.
- **The arm does not know the table.** Only self-collision is checked while it moves.
- **The wrist limits the workspace**, because it must stay able to turn the object to the hole.

---

## Quick start

These packages belong into the Robot40 workspace of Poznan University of Technology, which is not public. It contains the robot description
and the MoveIt configuration. The [`Dockerfile`](Dockerfile) sets up ROS 2, CUDA and the models.

In simulation:

```bash
ros2 launch robot40_simulation gazebo.launch.py world_name:=my_table_world.world simulate_wrist_camera:=true
```

```bash
ros2 launch robot40_right_ur5_moveit_config move_group.launch.py use_sim_time:=True
```

Find the objects (starts segmentation and ICP):

```bash
ros2 launch robot40_icp detect_objects.launch.py
```

Sort them:

```bash
python3 src/robot40_right_ur5_moveit_config/scripts/pick_and_place/pick_and_place_tf.py
```

On the real robot, start the camera and the robot driver instead of Gazebo.

<details>
<summary><b>What is where</b></summary>
<br>

| | |
|---|---|
| `src/robot40_sam` | GroundingDINO and Segment Anything, publishes `/object_mask` |
| `src/robot40_icp` | pose estimation in C++, publishes `/object_poses` |
| `src/robot40_right_ur5_moveit_config/scripts/pick_and_place` | the sorting script and its settings |
| `src/robot40_description/meshes` | the four shapes |

</details>

---

## Credits

Engineering thesis by Bartłomiej Hryniewski and Kamila Kiełb, supervised by Dominik Belter, Poznan University of Technology, 2026.
Built on Robot40, made by researchers and students of the same university.

---

<div align="center">

**More of my work**<br>
[drone-control](https://github.com/taliyuh/drone-control) · [moveit-servo-pose-tracking](https://github.com/taliyuh/moveit-servo-pose-tracking) · [tiago-collision-prediction](https://github.com/taliyuh/tiago-collision-prediction) · [swarm-herding-drone](https://github.com/taliyuh/swarm-herding-drone) · [lol-match-predictor](https://github.com/taliyuh/lol-match-predictor) · [ecg-signal-analyser](https://github.com/taliyuh/ecg-signal-analyser)

</div>
