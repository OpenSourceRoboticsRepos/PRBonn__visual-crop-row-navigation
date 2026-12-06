---
venue: ICRA
year: 2020
repo: PRBonn__visual-crop-row-navigation
url: https://github.com/PRBonn/visual-crop-row-navigation
commit: 6ddfa6c
paper: Visual Servoing-based Navigation for Monitoring Row-Crop Fields
languages: C++
ros: ROS 1 Melodic (upstream tested on Kinetic)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/entrypoint.sh, docker/run_demo.sh, docker/sim_demo.launch, docker/agribot_vs_sim.yaml, docker/make_field.py, docker/evaluate.py, docker/wait_for_crops.py, docker/sim_fixes.patch
base_image: osrf/ros:melodic-desktop-full
gpu_required: "no"
data: "synthetic (straight row-crop field generated in the container from the PRBonn/agribot plant meshes; agribot sim pinned at 3e47736)"
demo: "headless gzserver (Xvfb + llvmpipe) with the AgriBot robot (front + back camera) in a generated 3-row field; agribot_vs_node drives it; ground-truth evaluator prints the paper's Table I metrics and [demo] RESULT"
run_command: docker build --progress=plain -t osrr/prbonn__visual-crop-row-navigation:demo . && docker run --rm --cpus=3 --name osrr_vcrn -e ROS_DOMAIN_ID=331 -e ROWS=3 osrr/prbonn__visual-crop-row-navigation:demo
result: partial
result_detail: "Closed loop in Gazebo: row following works (first pass of an 8 m row 0.59 +- 0.41 cm from the row, max 1.8 cm; paper 0.65-0.87 +- 0.83-1.53 cm; 0 crops missed) and the end-of-row camera switch fires (1.5-1.7 m beyond row end, paper ~1.3 m), but the transition into the next row fails (robot reverses toward the wrong side and re-enters row 0): 1/3 rows visited, demo RESULT FAIL; RTF 0.16"
fixes: "agribot sim cloned from separate repo (pinned); OpenCV-3 era code built on Melodic; patch: node published wall time on /clock (fights gzserver under use_sim_time) -> /vs_clock; patch: segfault reading cam.lines[0] before first image; max_row_num must be > 1000 (main loop gated by an iteration counter, upstream 20 = 1 s of control); start node only when crops visible (window jumps to (0,0) when empty); sim parameter file written (1280x720 cameras, HSV for emissive-green plants, window/offset); field generator + ground-truth evaluator written"
image_size: 3.0 GB
build_minutes: 2
work_minutes: 115
date: "2026-12-07"
---

## Summary

The repository is a single ROS 1 C++ node (`agribot_vs_node`). It does image-based visual servoing along crop rows with a front and a back camera. At the end of a row it moves to the next row by switching cameras and driving direction and shifting its tracking window. It uses no map and no localization. The bag file in the README is an empty link, so the evaluation is done in simulation: the Gazebo robot (AgriBot, with front and back cameras) comes from the separate repo PRBonn/agribot, pinned at commit 3e47736.

I built both on ROS Melodic (Gazebo 9, OpenCV 3.2) in one Docker image. The demo runs headless and CPU-only: gzserver renders the two 1280x720 cameras with llvmpipe under Xvfb. A generated straight field follows the paper's simulation setup:
- crop-row distance ~ N(0.5, 0.05) m;
- 5-15 cm gaps between crops;
- the agribot `small_plant` mesh.

The VS node drives the robot, and an evaluator computes the paper's Table I metrics from Gazebo ground truth.

To get the node running at all, four upstream defects had to be worked around:
- it publishes wall time on `/clock`;
- it segfaults before the first image arrives;
- its main loop stops after `max_row_num` = 20 iterations;
- its tracking window jumps to (0,0) whenever it is empty.

After these fixes, **row following reproduces the paper's accuracy**: 0.59 ± 0.41 cm on an 8 m row and 0.73 ± 0.54 cm on a 5 m row, against 0.65-0.87 ± 0.83-1.53 cm in the paper, with 0 crops missed. The end-of-row state machine fires: the robot switches cameras, exits the row about 1.5-1.7 m beyond its end (paper: about 1.3 m) and switches again ("TURNING", window shift). However, **the transition into the next row failed** with the parameters I tuned. The robot reversed toward the wrong side (+y, away from the next row), re-acquired row 0 and drove back along it. Only 1 of 3 rows was visited, so the demo prints `RESULT: FAIL`.

The authors' simulation parameter file is not published. The shipped `params/agribot_vs_run.yaml` is a Husky/real-robot mask-tuning config (`mask_tune: true`, `single_camera_mode: true`). Making row switching work would need tuning of `nh_offset`, the mode 3/4 gains and the camera geometry parameters (`rho`, `tz`, `ty`). The 90-minute time box ran out first. Each trial costs about 10-15 minutes because the real-time factor is only 0.16.

## Repository

- `src/agribot_vs_node.cpp` is the main loop:
  - `switching_controller` is a 4-mode state machine: follow the row forward with the front camera; switch cameras and exit the row; shift the window and enter the next row in reverse with the back camera; and so on.
  - `compute_feature_point` computes the feature s = [X, Y, Θ] from the line fitted to the crops in the window.
  - `Controller` computes ω from the interaction matrix (pseudo-inverse).
- `src/agribot_vs_nodehandler.cpp` handles ROS I/O. The image callbacks do HSV thresholding, then contours, then crop centers, then the points inside the window, then `cv::fitLine`.
- `params/agribot_vs_run.yaml` holds the parameters. `launch/visualservoing.launch` starts the node plus `usb_cam` (real robot).
- PRBonn/agribot (separate repo) provides:
  - `agribot_control/urdf/agribot.xacro`, the robot with diff-drive, p3d and two 1280x720 cameras tilted 60°;
  - `agribot_gazebo/models/{big,small}_plant`;
  - a world with only 1 crop row and a Python crop-row generator. The paper's Fields 1-4 are not included.

## Steps

1. Read the code and the paper (arXiv 1909.12754). The paper's simulation setup is a 20 m × 10 m field with 8 rows, δ = 50 ± 5 cm and crop gaps of 5-15 cm. Table I reports:
   - distance to the crop rows: 0.651-0.872 ± 0.826-1.534 cm;
   - missed crops per row: 2.17-4.38 (a crop counts as missed if it is more than 10 cm from the trajectory);
   - visited rows: 100% (a row counts as visited if fewer than 5 crops were missed).

   The paper also reports an end-of-row maneuvering space of about 1.3 m.
2. Dockerfile on `osrf/ros:melodic-desktop-full` (already local; packages come from snapshots.ros.org). It adds `ros-melodic-gazebo-ros-control` and Xvfb/mesa, clones agribot at the pinned commit and copies `agribot_control` and `agribot_gazebo` into the workspace. `catkin build -j3` succeeded on the first attempt: the code still uses the OpenCV-3 `CV_*` constants, which is fine on Melodic.
3. `docker/make_field.py` generates the world and ground-truth CSVs. With `big_plant` (about 28 cm wide) at 5-15 cm pitch the rows render as continuous green blobs. I switched to `small_plant` (about 9 cm) with 5-15 cm gaps, which renders like the paper's figure.
4. First run: the node segfaulted (exit -11). The main loop calls `compute_feature_point`, which reads `cam.lines[0]` before any image has arrived. I patched it to skip the control step until both cameras have sent a frame (`docker/sim_fixes.patch`). The same patch re-targets the node's `/clock` publisher (it publishes `ros::Time::now()` on `/clock`, which would fight gzserver under `use_sim_time`) to `/vs_clock`.
5. The robot then drove straight with no `/cmd_vel` updates. The main loop body runs only while `cnt < max_row_num`, where `cnt` is the loop counter (capped at 1000). With `max_row_num: 20` the node publishes for 20 iterations (1 s) and then stops. I set `max_row_num: 100000` in `docker/agribot_vs_sim.yaml`.
6. `nh_p: 0` forever: the first frames were blank, so `Compute_nh_ex` returned (0,0) and the window jumped to the image corner and stayed there. `docker/wait_for_crops.py` (a launch-prefix) now starts the node only once crops are visible. I also moved the spawn to x = -0.8 m, so the row is in the window from the start.
7. Run r3 (3 rows × 8 m, `nh_offset` 300): the robot followed row 0 accurately, switched cameras at the end and then switched again ("TURNING", window shifted 638 → 338 px). In reverse it curved toward +y (up to 0.75 m), lost the shifted window, re-acquired row 0 and drove back along it. The row-switch geometry (about 200 px row spacing at the top of the back image) suggested an offset of about 200 px.
8. Run r4 (3 rows × 5 m, `nh_offset` 200): same behaviour. The robot followed row 0, then after the turn moved to y = +0.68 m (the next row is at y = -0.56 m) and came back along row 0. I stopped there because of the time box. The default `TIME_LIMIT` is 150 sim s, which keeps a default run to about 16 minutes of wall time.

## Result

Run r3 (`-e ROWS=3 -e TIME_LIMIT=400`, stopped at 146 sim s; host load 8.4 at start):

```
[field] 3 rows at y=['0.000', '-0.564', '-1.137'], length 8.0 m, 129 crops -> /tmp/field.world
[eval] t=9.0 s: robot entered row 0 (y=0.000)
[demo] field: 3 straight rows, 7.9 m long, row distance [0.564, 0.572] m, 129 crops
[demo] run: 146 sim s in 914 wall s (RTF 0.16), stop: time limit
[demo] row sequence entered: [0]
[demo] distance to crop row: 2.557 +- 5.05 cm (max 27.952 cm)   [paper Table I: 0.65-0.87 +- 0.83-1.53 cm]
[demo] missed crops per row: [0, 43, 43] (avg 28.67)   [paper: 2.17-4.38]
[demo] visited rows: 1/3 = 33%   [paper: 100%]
[demo] end-of-row maneuvering length beyond row end [m]: [1.68, 1.67]   [paper: ~1.3 m]
[demo] RESULT: FAIL
[demo] agribot_vs state-machine events: 7 camera switches, 2 row entries (TURNING)
```

The 2.56 cm figure mixes in the failed return pass. Computed offline from `trajectory.csv`, the first forward pass along row 0 alone (x in [0.3, end-0.3]) gives:

| run | row length | samples | distance to row |
|---|---|---|---|
| r3 | 8 m | 846 | 0.59 ± 0.41 cm (max 1.81) |
| r4 | 5 m | 495 | 0.73 ± 0.54 cm (max 2.42) |

Run r4 (`ROWS=3 LENGTH=5`, `nh_offset` 200; host load 15.8): 93 sim s in 575 wall s (RTF 0.16), rows entered [0], missed [0, 27, 27], end-of-row excursions [1.66, 1.53] m, RESULT FAIL.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/PRBonn__visual-crop-row-navigation.git
cd PRBonn__visual-crop-row-navigation
docker build --progress=plain -t osrr/prbonn__visual-crop-row-navigation:demo .
mkdir -p results
docker run --rm --cpus=3 --name osrr_vcrn -e ROS_DOMAIN_ID=331 -e ROWS=3 -e LENGTH=8 -e TIME_LIMIT=150 \
    -v $PWD/results:/results osrr/prbonn__visual-crop-row-navigation:demo
# -> results/{summary.json,trajectory.csv,trajectory.png,launch.log,roslog/}
```

The ROS master listens on port 11300+ROS_DOMAIN_ID and the Gazebo master on 11400+ROS_DOMAIN_ID. To try other parameters, mount your own yaml and run `roslaunch -p $ROS_MASTER_PORT visual_crop_row_navigation sim_demo.launch params:=/path/to/your.yaml` inside the container.

## Limitations / notes

- **Row switching is not reproduced.** The paper's main claim beyond row following (100% of rows visited) could not be shown with the parameters I tuned. The authors' simulation parameters, their simulated Fields 1-4 and the bag file are not published.
- I used a synthetic straight field built from the agribot plant meshes (`small_plant`). Curved fields (paper Fields 3 and 4) were not generated.
- Software rendering only (the GPU was down): the real-time factor is 0.16 with 3 CPU cores (gzserver about 280% CPU) and host load 8-17.
- Ground truth comes from `/gazebo/model_states`. The robot's `/pose` p3d topic adds 1 cm Gaussian noise, so I did not use it.
- Upstream files are untouched. The two source fixes live in `docker/sim_fixes.patch` and are applied to the build copy only.
