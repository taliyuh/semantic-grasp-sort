<div align="center">

# semantic-grasp-sort

**Name the objects. The robot finds them, grasps them and drops each one through the hole of its shape.**

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-80515c?style=flat-square&labelColor=1f2328)](https://docs.ros.org/en/humble/)
[![GroundingDINO open vocabulary](https://img.shields.io/badge/GroundingDINO-open_vocabulary-80515c?style=flat-square&labelColor=1f2328)](https://github.com/IDEA-Research/GroundingDINO)
[![Segment Anything ViT-B](https://img.shields.io/badge/Segment_Anything-ViT--B-80515c?style=flat-square&labelColor=1f2328)](https://github.com/facebookresearch/segment-anything)
[![PCL ICP in C++](https://img.shields.io/badge/PCL-ICP_in_C%2B%2B-80515c?style=flat-square&labelColor=1f2328)](https://pointclouds.org/)
[![Thesis PDF](https://img.shields.io/badge/Thesis-PDF-80515c?style=flat-square&labelColor=1f2328)](https://drive.google.com/file/d/1-g2KR2vEGqs08c-eGh18Ury6Ij95Afkh/view?usp=sharing)

[How it works](#how-it-works) · [Results](#results) · [Limits](#limits) · [Quick start](#quick-start)

</div>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/hero-dark.webp">
  <img src="docs/media/hero-light.webp" width="100%" alt="A UR5 arm picks up a cube, a cylinder, a heart and a star one after another and places each into the matching hole of a wooden box, while a diagram shows which step is running">
</picture>

<div align="center">

*One run on the real robot, in fifteen photos. [Watch the video](https://drive.google.com/file/d/1lchcGoLG_MkdSDwfpWdgDptCE-CSb-gN/view).*

</div>

The shape-sorting box is a toy for small children. Here a UR5 solves it. The vision models were **never trained on these objects**:
what to look for is a sentence, *“white star, white heart, yellow circle, white cube”*.

---

## How it works

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/system-dark.svg">
  <img src="docs/media/system-light.svg" width="100%" alt="Block diagram. A sentence and the colour image go to GroundingDINO, which finds boxes; Segment Anything turns the boxes into masks. ICP fits a CAD model to the depth points under each mask and gives a pose. MoveIt picks the object up and drops it into its hole with the UR5.">
</picture>

The shaded parts are this repository. Words find the object, geometry finds its exact pose, and MoveIt plans arm motions that avoid self-collision.

### What and where

<table>
<tr>
<td width="50%"><img src="docs/media/perception.webp" width="100%" alt="The camera image turns into boxes, masks and scores for each object"></td>
<td width="50%" valign="top"><b>1. Boxes</b><br>GroundingDINO finds each phrase of the sentence in the image.<br><br><b>2. Masks</b><br>Segment Anything cuts the object out of its box.<br><br><b>3. Scores</b><br>The mask of the star is incomplete. That will matter below.</td>
</tr>
</table>

### The exact pose

<img src="docs/media/icp.jpg" width="100%" alt="Point cloud from the camera, estimated object poses, and both on top of each other">

ICP moves a CAD model until it fits the measured points. The mask gives it a good first guess.

### Fitting the hole

<table>
<tr>
<td width="50%"><img src="docs/media/wrist-turn.jpg" width="100%" alt="The gripper holding the star before and after turning the wrist"></td>
<td width="50%"><img src="docs/media/gazebo.jpg" width="100%" alt="The same task in the Gazebo simulator"></td>
</tr>
<tr>
<td>The wrist turns the object until it lines up with the opening.</td>
<td>The same nodes run in Gazebo and on the real arm.</td>
</tr>
</table>

---

## Results

20 trials on the real robot and 20 in simulation, four objects each.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/results-dark.svg">
  <img src="docs/media/results-light.svg" width="100%" alt="Left: of 80 objects on the real robot 76 were segmented, 72 got a correct pose and 65 were sorted; in simulation 80, 73, 71, 69. Right: sorted out of 20 by shape, real then simulation: circle 18 and 19, heart 18 and 16, square 18 and 18, star 11 and 16.">
</picture>

- **On the real robot most losses happen in the last step.** The object is found, and slips or misses the hole.
- **In simulation most are lost earlier.** The models sometimes take one shape for another, for example a circle for a heart.
- **The star is the hard one.** Its pose is less exact, and its slanted sides slide when the gripper closes.

<details>
<summary><b>The numbers per step</b></summary>
<br>

| | Real robot | Simulation |
|---|---|---|
| Segmentation | 95.0% | 91.3% |
| Pose, if segmented | 94.7% | 97.3% |
| Pick and place, if the pose was found | 90.3% | 97.2% |
| **Sorted, start to end** | **65 of 80** | **69 of 80** |

The thesis also reports 88.8% for both. That score gives a third of a point for every step passed, so it is higher than the share of objects that end up in the box.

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
[drone-control](https://github.com/taliyuh/drone-control) · [precise-manipulation](https://github.com/taliyuh/precise-manipulation) · [moveit-servo-pose-tracking](https://github.com/taliyuh/moveit-servo-pose-tracking) · [tiago-collision-prediction](https://github.com/taliyuh/tiago-collision-prediction) · [swarm-herding-drone](https://github.com/taliyuh/swarm-herding-drone) · [lol-match-predictor](https://github.com/taliyuh/lol-match-predictor) · [ecg-signal-analyser](https://github.com/taliyuh/ecg-signal-analyser)

</div>
