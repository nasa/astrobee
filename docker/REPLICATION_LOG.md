---
venue: ICRA
year: 2022
repo: nasa__astrobee
url: https://github.com/nasa/astrobee
commit: bf43a42
paper: "AstroLoc: An Efficient and Robust Localizer for a Free-flying Robot (DOI 10.1109/ICRA46639.2022.9811919)"
languages: C++, Python, CMake
ros: ROS 1 Noetic
upstream_docker: "Dockerfiles in scripts/docker + prebuilt GHCR images (ghcr.io/nasa/astrobee:latest[-base]-ubuntu20.04, 2025-03) pull and run; the ROS apt key in the base image is expired"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.bash, docker/demo/loc_monitor.py
base_image: ghcr.io/nasa/astrobee:latest-base-ubuntu20.04 (build cache from ghcr.io/nasa/astrobee:latest-ubuntu20.04)
gpu_required: "no"
data: "downloaded astrobee_media submodule (ISS world/meshes, ~130 MB); otherwise synthetic (Gazebo sim)"
demo: "448 unit tests of 13 AstroLoc localization packages, then headless Gazebo ISS sim: undock + 2 moves via executive, graph-localizer pose (/gnc/ekf) scored against ground truth"
run_command: docker build --progress=plain -f docker/Dockerfile.demo -t osrr/nasa__astrobee:demo . && docker run --rm --name osrr_astrobee --cpus=3 -e ROS_MASTER_URI=http://localhost:11742 osrr/nasa__astrobee:demo
result: success
result_detail: "448/448 localization unit tests pass; sim undock + 2 moves reach targets within 0.016/0.007 m; graph localizer vs truth over 138 s: pos RMSE 1.5 mm, max 14 mm, 100% CONFIDENCE_GOOD; [demo] RESULT: PASS"
fixes: "rebuild HEAD (2025-12) on the 2025-03 GHCR build cache with catkin -j3; fetch empty description/media submodule at pinned commit (Resource not found: astrobee_iss); disable expired ROS apt key for the xvfb install; robot:=sim_pub needed with dds:=false (else sys_monitor fault blocks moves); move target out of keep-out zone"
image_size: 17.8 GB
build_minutes: 38
work_minutes: 150
date: "2026-12-09"
---

## Summary

NASA's Astrobee Robot Software (ARS) is the full flight software + Gazebo simulator of the Astrobee
free-flyers on the ISS. The ICRA 2022 paper that uses this repository is *AstroLoc: An Efficient and Robust
Localizer for a Free-flying Robot* (R. Soussan, V. Kumar, B. Coltin, T. Smith; NASA Ames; pp. 4106-4112;
DOI 10.1109/ICRA46639.2022.9811919). Its graph-based localizer lives in `localization/`. At HEAD
(2025-12) this code is the successor system AstroLoc2 (ICRA 2025), built on the same libraries
(`graph_optimizer`, `sliding_window_graph_optimizer`, `factor_adders`, `graph_factors`, `imu_integration`,
GTSAM).

Upstream ships Dockerfiles (`scripts/docker/`) and prebuilt images on GHCR. I followed their
`astrobee_quick` recipe in `docker/Dockerfile.demo`: the GHCR base image (deps), the GHCR 2025-03 build as
catkin cache, an incremental rebuild of the checked-out HEAD with 3 jobs, plus the localization unit tests.
The demo runs 448 unit tests of 13 AstroLoc packages (all pass). It then runs the complete simulator
headless (ISS world, graph localizer on simulated sparse-map features + IMU) and commands an undock and two
moves through the executive. Both targets are reached within 2 cm. The localizer output stays within 1.5 mm
RMSE of Gazebo ground truth.

The paper's own evaluation uses real ISS datasets with ground truth, which are not public. So the
paper's accuracy numbers (cm-level on ISS data) could not be compared. The sim features are noise-free,
so the mm-level sim error only shows that the pipeline works, not the paper's accuracy.

## Repository

- ~150 catkin packages: `localization/` (AstroLoc graph localizer/VIO, sparse mapping, marker tracking,
  optical flow, depth odometry), `gnc/` (ctl, fam), `mobility/` (planners, choreographer, mapper),
  `management/` (executive, sys_monitor, faults), `behaviors/`, `simulation/` (Gazebo plugins incl. a
  sparse-map feature simulator), `communications/` (ff_msgs, DDS bridges), `hardware/` drivers.
- The submodule `description/media` (nasa/astrobee_media: ISS/granite worlds, robot meshes) is empty in a
  non-recursive clone. The other submodules (`avionics`, `platform`) are NASA-internal and not needed.
- Upstream Docker: `scripts/docker/{astrobee_base,astrobee,astrobee_quick,test_astrobee}.Dockerfile`,
  `build.sh`/`run.sh`. Prebuilt `ghcr.io/nasa/astrobee:latest-base-ubuntu20.04` (3.95 GB) and
  `:latest-ubuntu20.04` (9.7 GB, built from commit 2cec0a6 of 2025-03-10) still pull.
- `.dockerignore` excludes `scripts/docker/` but keeps `.git` (needed by the quick recipe's mtime reset).

## Steps

1. Found the paper via the ICRA 2022 metadata CSV (AstroLoc; code "released to the public"). The repo README
   and `localization/readme.md` cite it.
2. Pulled both GHCR images. Ran my headless sim script on the prebuilt `latest-ubuntu20.04` (with scripts
   mounted and xvfb installed on the fly) to develop the demo while HEAD compiled:
   - `apt-get update` fails: `EXPKEYSIG F42ED6FBAB17C654 Open Robotics`. Fix: move the ROS list aside for
     the Ubuntu-only xvfb install.
   - `sim.launch dds:=false` with the default `robot:=sim`: after 30 s sys_monitor raises faults
     "Never received heartbeat from and unable to load comms_bridge / dds_ros_bridge" (DDS is built off).
     The executive then rejects moves: "Command simpleMove6DOF not accepted in op state fault". Fix:
     `robot:=sim_pub` (its config lists those nodes as not running), as in `simulation/running_the_sim.md`.
   - A move to (10.0, -7.0, 4.8) failed with "Keep out zone violation". I changed the target to (11.0, -7.0, 4.6).
   - Prebuilt image: PASS (targets 0.023/0.017 m, localization RMSE 1.9 mm).
3. Built `docker/Dockerfile.demo`, the `astrobee_quick` recipe on the GHCR images with
   `catkin build -j3 -p1 --make-args -j3`. It is not the upstream file as-is, because that file uses all
   cores and Docker Hub `astrobee/` tags. The main build took 23-28 min ("All 97 packages succeeded",
   32 with warnings). Test targets for 13 localization packages took 9 min (26 packages).
   - The first version copied `docker/` into the source tree. Editing the demo script then invalidated the
     long layer. Fix: `COPY --exclude=docker` (one extra full rebuild).
4. First run on my image: the unit tests passed, but `roslaunch` died with `Resource not found: astrobee_iss`. The
   `description/media` submodule is empty in this checkout, while the prebuilt image has it. Fix: a layer
   after the main build fetches nasa/astrobee_media at the superproject's pinned commit 1cb0620 and builds
   its 8 catkin packages (55 s).
5. Final run: PASS (below). The container exits by itself in ~9 min (tests ~5 min, sim ~3.5 min).

## Result

```
[demo] === Part 1: unit tests of the AstroLoc localization packages ===
Summary: 448 tests, 0 errors, 0 failures, 0 skipped
[demo]   localization_common: 56 tests, 0 errors, 0 failures, 0 skipped
[demo]   graph_factors: 105 tests, 0 errors, 0 failures, 0 skipped
[demo]   factor_adders: 54 tests, 0 errors, 0 failures, 0 skipped
[demo]   imu_integration: 21 tests, ...   graph_optimizer: 5   sliding_window_graph_optimizer: 9
[demo]   optimization_common: 8  optimizers: 3  localization_measurements: 19  node_adders: 38
[demo]   nodes: 47  vision_common: 80  ros_graph_localizer: 3   (all 0 errors, 0 failures)
[demo] unit tests: all passed
[demo] === Part 2: headless simulation (Gazebo server, ISS world, graph localizer) ===
[demo] localizer up after ~5s
Operating State: Ready
Mobility State: Docked
[demo]   topic /graph_loc/state rate: 15.086 Hz
[demo]   topic /loc/ml/features rate: 3.012 Hz
[demo]   topic /hw/imu rate: 62.500 Hz
[demo]   topic /gnc/ekf rate: 59.466 Hz
[demo] teleop_tool -undock
    undock command completed successfully!
[demo]   truth position after undock: 10.2798 -9.8065 4.2955
[demo] teleop_tool -move -pos 10.9 -8.5 4.6
    simpleMove6DOF command completed successfully!
[demo]   truth position: 10.901 -8.516 4.598 target: 10.9 -8.5 4.6 error: 0.016 m
[demo] teleop_tool -move -pos 11.0 -7.0 4.6 -att 1.5708 0 0 1
    simpleMove6DOF command completed successfully!
[demo]   truth position: 10.994 -7.004 4.600 target: 11.0 -7.0 4.6 error: 0.007 m
[demo] Localization (/gnc/ekf vs /loc/truth/pose) over the whole run:
[demo]   n_truth 8652  n_est 8323  n_matched 8323
[demo]   confidence_good 8323  confidence_poor 0  confidence_lost 0
[demo]   pos_rmse_m 0.0015  pos_mean_m 0.0007  pos_max_m 0.0142
[demo]   rot_mean_deg 0.030  rot_max_deg 0.967
[demo]   ml_features_mean 113.7
[demo]   duration_s 138.4
[demo] RESULT: PASS
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/nasa__astrobee.git
cd nasa__astrobee
# (~40 min on 3 cores; pulls ~14 GB of GHCR images; fetches description/media if the submodule is empty)
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/nasa__astrobee:demo .
docker run --rm --name osrr_astrobee --cpus=3 -e ROS_MASTER_URI=http://localhost:11742 osrr/nasa__astrobee:demo
# options: -e DEMO_SKIP_TESTS=1 | -e DEMO_SKIP_SIM=1 | -e DEMO_TOL_POS=0.3 | -e DEMO_TOL_LOC=0.2 | -e DEMO_SPEED=1
```

On hosts whose default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void` (no GPU is used).

## Limitations / notes

- The repo at HEAD contains AstroLoc2 (ICRA 2025), not the exact ICRA 2022 code. The 2022 version
  (tightly coupled VIO + map-based graph localizer) is only in older upstream releases. The local clone has no
  tags or history for it, and it was not built separately.
- The paper's results come from ISS datasets with ground truth, and no public download was found. The sim's sparse-map
  features are noise-free projections, so the 1.5 mm RMSE is a functional check, not a comparison with the
  paper's numbers. The tools to replay bags (`localization_analysis`, `run_offline_replay`) are built and
  would allow that evaluation if data were available.
- Image is 17.8 GB, because it keeps the full build tree (cached build/devel copied from the GHCR image).
- DDS (RTI) is built off (`configure.sh -D`), as in the upstream images, so GDS connectivity is not available.
- At sim shutdown, nodelets print `boost::lock_error` and "Failed to unload nodelet". This is harmless.
- `ROS_DOMAIN_ID` has no effect (ROS 1). Isolation comes from the container network namespace and master port 11742.
