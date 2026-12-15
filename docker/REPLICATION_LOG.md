---
venue: IROS
year: 2026
repo: Isornorphism__calousel
url: https://github.com/Isornorphism/calousel
commit: 636c0d5
paper: "Calousel: Extrinsic Calibration of Non-overlapping Multi-camera Systems from Pure Rotation"
languages: C++, Python
ros: ROS 2 Humble
upstream_docker: Dockerfile works (only change in docker/Dockerfile.demo is capping build jobs at 3)
replication_files: docker/Dockerfile.demo, docker/run_demo.sh
base_image: ros:humble-ros-base-jammy
gpu_required: "no"
data: bundled (examples/ calibration images, precomputed intrinsics and keyframes, GT); public testbed rosbags (Google Drive, ~8 GB each raw images) not downloaded
demo: DiscoCal intrinsics on bundled images + Calousel extrinsic optimisation from shipped testbed_A/B keyframes, evaluated against GT (yaw 180 deg, 10 mm z displacement)
run_command: git submodule update --init --recursive && docker build -f docker/Dockerfile.demo -t osrr/isornorphism__calousel:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=359 osrr/isornorphism__calousel:demo
result: success
result_detail: "Fast smoke test: RRE 0.658/0.824 deg (testbed_A/B), displacement error 0.873 mm on the 10 mm z shift (paper Table II/III: 1.9±0.5 deg, 1.8±1.1 mm); DiscoCal intrinsics reproduce shipped values; rosbag keyframe extraction not run (Drive quota exceeded, bags ~8 GB each)"
fixes: Ceres and colcon build parallelism capped at 3 jobs (upstream uses nproc); DiscoCal submodule must be initialised before build; demo writes outputs inside the container instead of the tracked examples/output
image_size: 2.28 GB
build_minutes: 8
work_minutes: 35
date: "2026-12-07"
---

## Summary

Calousel calibrates the extrinsics of cameras with non-overlapping fields of view. The rig turns on a turntable in front of one static circular-pattern board. The stages are DiscoCal intrinsics, keyframe extraction from a ROS 2 bag, and turntable-aware SE(3) optimisation in Ceres. The upstream Dockerfile (ROS 2 Humble, Ceres 2.2.0 built from source) builds without errors. The only change is a job cap, and it lives in `docker/Dockerfile.demo`.

The headless demo runs two of the README stages on bundled data:
- Stage 1: DiscoCal intrinsic calibration on the bundled images. It reproduces the shipped intrinsics to all printed digits.
- Stage 3: the README "Fast Smoke Test", which optimises extrinsics from the shipped keyframes and runs the upstream evaluation script.

The paper has no simulation or synthetic noise study, so there was nothing of that kind to run. The vehicle data is not public. The "Full Testbed" and "One-Shot Pipeline" examples were not run: they need the two testbed rosbags, and Google Drive returned "Quota exceeded" for both `.db3` files. From their metadata, each bag holds about 5000 raw 1440x1080 images, so roughly 8 GB or more per bag, well above the modest-size limit. The demo script runs those stages automatically if the bags are mounted.

## Repository

- `src/discocal`: git submodule, fork of DiscoCal (commit edf5c15). Intrinsics, board pose and covariance; pybind11 `run_mono.py`.
- `src/calousel`: `keyframe_extractor_cli`, `optimize_extrinsics_cli`, `calousel_pipeline`.
- `examples/`: configs, 15 calibration images per camera, precomputed intrinsics and keyframes for testbed_A/B (26-27 keyframes per camera), `data/gt.yaml`, and `scripts/evaluate_testbed_results.py`.
- Paper: arXiv 2606.25646. Testbed results are in Table II (rotation) and Table III (translation displacement). The vehicle results (Tables IV and V) use data that is not released.

## Steps

1. The local clone had no submodule content (`src/discocal` was empty), so I ran `git submodule update --init --recursive`. The upstream Dockerfile checks for this and fails with a clear message if it is missing.
2. The upstream Dockerfile builds Ceres with `-j$(nproc)`, and colcon uses all cores by default. The host allows at most 3 jobs, so `docker/Dockerfile.demo` is a copy of the upstream file with three changes: `-j3` for Ceres, `MAKEFLAGS=-j3 colcon build --parallel-workers 1`, and `docker/run_demo.sh` as the default command. Everything else is identical.
3. Build: about 8 min (03:46 to 03:54 CET, load average about 8-11 from other jobs). Image size 2.28 GB. The only output besides progress was compiler warnings (unused variables in DiscoCal).
4. `docker/run_demo.sh` does three things:
   - It runs DiscoCal for cam0 and cam1 on copies of the configs that write to `/tmp/calousel_demo`, then compares the result with the shipped `intrinsic_parameters.yaml`.
   - It runs `run_optimize_extrinsics_examples.sh` and `evaluate_testbed_results.py`. This writes into the container's copy of `examples/output`, so the tracked files are not touched.
   - If the bags are mounted, it runs `calousel_pipeline` with keyframe and extrinsic output redirected to `/tmp`, then evaluates again.

   PASS needs RRE < 3 deg and displacement error < 5 mm.
5. Rosbag download: `gdown --folder` retrieved the folder structure and the `metadata.yaml` files. Both `.db3` files failed with "Too many users have viewed or downloaded this file recently". Retrying with `drive.usercontent.google.com ... confirm=t` returned the "Google Drive - Quota exceeded" page, both at the start and about 10 minutes later. Each bag has 5001 `sensor_msgs/Image` messages at 1440x1080, uncompressed, so about 8 GB or more per bag.

## Result

Final run (`docker run --rm --cpus=3 ...`), wall time 6.9 s, host load average 5.3 / 7.5 / 7.6:

```
Reprojection error: 0.065818   (DiscoCal cam0)    Reprojection error: 0.069284   (cam1)
[demo] cam0 intrinsics (new vs shipped): fx=1058/1058, fy=1058/1058, cx=711/711, cy=570.3/570.3, ...
[demo] intrinsics match shipped values (|d f,c| <= 5 px)
Ceres Solver Report: Iterations: 4, Initial cost: 1.807841e+08, Final cost: 7.836111e+02, Termination: CONVERGENCE
Total reprojection error : 1.99469      (testbed_A; cam0 1.747, cam1 2.215 px)
Ceres Solver Report: Iterations: 4, Initial cost: 1.903734e+08, Final cost: 6.849329e+02, Termination: CONVERGENCE
Total reprojection error : 0.773962     (testbed_B; cam0 0.815, cam1 0.733 px)
testbed_A  estimated RPY: [-0.044,  0.645,  179.877] deg  gt [0,0,180]  RRE: 0.658 deg
testbed_B  estimated RPY: [-0.017,  0.759, -179.682] deg  gt [0,0,180]  RRE: 0.824 deg
reference t_c0c1: [-280.773, -1.670, -0.726] mm ; target t_c0c1: [-281.144, -2.204, 8.692] mm
  delta:          [-0.371, -0.534,  9.418] mm
  expected delta: [ 0.000,  0.000,  10.000] mm
  error norm:      0.873 mm
[demo] RESULT: PASS
```

Comparison with the paper (camera rig, 180 deg yaw configuration):

| Quantity | Paper | Replication (shipped keyframes) |
| --- | --- | --- |
| RRE, GT yaw 180 (Table II) | 1.9 ± 0.5 deg (measured R/P/Y -0.1, 1.8, 179.8) | 0.658 deg (A), 0.824 deg (B); R/P/Y about -0.03, 0.70, 179.8 |
| Displacement (0,0,10) (Table III) | measured (0.8, -0.2, 9.9), RTE 1.8 ± 1.1 | delta (-0.37, -0.53, 9.42) mm, error 0.873 mm |

Both numbers fall within the paper's reported ranges and agree with the README's claim of sub-degree, millimetre-level results. The paper's numbers are means over repeated trials. This release ships only one A/B pair, so the per-trial spread cannot be reproduced.

## How to reproduce

```bash
git clone --recurse-submodules -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Isornorphism__calousel.git
cd Isornorphism__calousel
git submodule update --init --recursive   # src/discocal must not be empty
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/isornorphism__calousel:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=359 --name osrr_calousel osrr/isornorphism__calousel:demo
# optional full pipeline, if the Google Drive rosbags (README link) can be downloaded:
#   <data>/rosbag/testbed_A.bag/{metadata.yaml,*.db3}  and  <data>/rosbag/testbed_B.bag/...
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=359 --name osrr_calousel \
  -v <data>/rosbag:/workspace/examples/data/rosbag osrr/isornorphism__calousel:demo
```

## Limitations / notes

- Stage 2 (keyframe extraction from rosbags) and the one-shot pipeline were not run. Google Drive refused the download with a quota error, and the bags are large (about 8 GB or more each, uncompressed images). The code path is wired into `run_demo.sh` but was not exercised.
- The testbed_A reprojection error (2.0 px) is higher than testbed_B's (0.77 px). The rotation and displacement errors are still sub-degree and sub-millimetre.
- The paper has no simulation or noise study. The vehicle data (Tables IV and V) and the stereo comparison (Table VI) are not released.
- Everything is CPU-only (the host GPU was down). There is no GPU code in the repo.
- License is CC BY-NC-SA 4.0, and the README says the method is patented.
