# CLAUDE.md

## What this is

`visual_crop_row_navigation` (PRBonn, ICRA 2020, "Visual Servoing-based Navigation for Monitoring
Row-Crop Fields", Ahmadi et al.): a ROS 1 C++ node (`agribot_vs_node`) that drives a robot with a
front and a back camera along crop rows by image-based visual servoing, and switches to the next row
at the end of a row only by switching cameras / driving direction and shifting the tracking window
(no map, no localization). The Gazebo robot + field simulation lives in the separate repo
[PRBonn/agribot](https://github.com/PRBonn/agribot) (packages `agribot_control`, `agribot_gazebo`).

## Build (native)

catkin package; deps: roscpp, cv_bridge, image_transport, sensor_msgs, dynamic_reconfigure, OpenCV
(2.4/3.x; uses the old `CV_*` C constants, so OpenCV 4 / Noetic would need patches), Eigen >= 3.3.
`catkin build visual_crop_row_navigation`. Upstream tested on Kinetic; the Docker image uses Melodic.

## Run

`roslaunch visual_crop_row_navigation visualservoing.launch` (real robot: starts two `usb_cam`
nodes + the VS node with `params/agribot_vs_run.yaml`; note that file has `mask_tune: true` and
`single_camera_mode: true`, i.e. it only shows HSV masks and uses one camera).

Topics: subscribes `/front/rgb/image_raw`, `/back/rgb/image_raw` (also `/amcl_pose`, `/odometry/raw`,
`/imu/data`, unused by the controller); publishes `/cmd_vel`, `/vs_msg` (err_x, err_theta) and,
unfortunately, `/clock` (wall time stamps -> breaks `use_sim_time`; the Docker build re-targets it to
`/vs_clock`). Opens OpenCV `imshow` windows (needs a display; Xvfb in Docker).

## Architecture

- `src/agribot_vs_node.cpp` - main loop at `fps`: `switching_controller` (state machine, modes 1-4:
  follow row forward with front cam -> no crops left in window -> switch cameras, exit row -> no crops
  in either camera -> shift window by `nh_offset` px, enter next row) -> `compute_feature_point`
  (feature s = [X, Y, Theta] of the fitted row line) -> `Controller` (interaction matrix, velocity
  `vf_des`, angular velocity from pseudo-inverse with gains `lambda_*`) -> publish.
- `src/agribot_vs_nodehandler.cpp` - ROS I/O; image callbacks run `CropRow_Tracking` (HSV threshold
  -> contours -> centers -> points inside the window -> `cv::fitLine`).
- `src/agribot_vs.cpp` - all vision/control maths. `params/agribot_vs_run.yaml` - parameters.

## Docker (replication)

- `Dockerfile` (FROM `osrf/ros:melodic-desktop-full`): clones PRBonn/agribot at a pinned commit, copies
  `agribot_control` + `agribot_gazebo` and this package into `/ws/src`, patches the `/clock` publisher
  (build copy only), `catkin build -j3`.
- `docker/entrypoint.sh` - sources ROS, sets `ROS_MASTER_URI` port 11300+ROS_DOMAIN_ID and
  `GAZEBO_MASTER_URI` port 11400+ROS_DOMAIN_ID, starts Xvfb (software OpenGL for gzserver cameras).
- `docker/run_demo.sh` (default CMD) - `make_field.py` generates a straight field (ROWS, LENGTH, DELTA
  row distance ~ N(0.5, 0.05) m, crops with 5-15 cm gaps, like the paper's sim) -> `sim_demo.launch`
  (gzserver, AgriBot spawned before row 0, `agribot_vs_node` with `docker/agribot_vs_sim.yaml`,
  `docker/evaluate.py`) -> prints paper Table I metrics and `[demo] RESULT: PASS|FAIL`.
- `docker/agribot_vs_sim.yaml` - parameters tuned for the simulated AgriBot (1280x720 cameras, 60 deg tilt).
- `docker/evaluate.py` - ground truth from `/gazebo/model_states`; distance to crop row, missed crops
  (> 10 cm from trajectory), visited rows (< 5 missed), end-of-row excursion; writes
  `/results/{summary.json,trajectory.csv,trajectory.png}`.

```
docker build --progress=plain -t osrr/prbonn__visual-crop-row-navigation:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=331 -v $PWD/results:/results osrr/prbonn__visual-crop-row-navigation:demo
```

## Replication findings (2026-12-07)

- Upstream main loop only runs while an iteration counter (capped at 1000) is `< max_row_num` (20 in
  the shipped yaml = 1 s of control); the sim yaml sets `max_row_num: 100000`.
- When the tracking window holds no points, `Compute_nh_ex` returns (0,0) and the window jumps to the
  image corner for good -> the node must start only once crops are visible (`docker/wait_for_crops.py`).
- Row following works (first pass of an 8 m row: 0.59 +- 0.41 cm from the row, paper 0.65-0.87 cm),
  and the end-of-row camera switch fires, but with the parameters tuned here the transition into the
  next row fails (robot reverses toward the wrong side and re-traverses row 0). The authors' simulation
  parameter file is not published; `nh_offset`, gains `lambda_*_3/4`, `rho`, `tz` would need tuning.
- Gazebo RTF ~0.16 with two 1280x720 cameras rendered by llvmpipe on 3 CPU cores.
