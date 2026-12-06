# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

PBACalib (Chen et al., RA-L 2023): targetless extrinsic calibration between a high-resolution (Livox) LiDAR and a camera, using a single textured plane seen from several poses. Camera poses and sparse 3D points come from COLMAP SfM; the LiDAR plane in each frame constrains a plane-induced bundle adjustment that jointly refines camera poses and the LiDAR->camera transform. The method is implemented in **MATLAB** (`matlab/`); `ros_ws/` holds ROS 1 C++ tools to record images + accumulated LiDAR scans; `shell/` wraps COLMAP for the SfM step.

## Architecture

- `matlab/main_cali_real.m` — top-level script for real data (hard-coded `data_path`, K, D, rough `TInit`). Pipeline:
  1. `utils/f_load_data` (imgs `img_un/`, pcds `pcd/`, sorted by integer part of the filename; `pcds_raw{k}` is indexed by COLMAP image_id),
  2. `colmap/read_model` (`models/{cameras,images,points3D}.txt`) -> `containers.Map`s; `utils/f_planeChooseInCamera` keeps the dominant SfM plane,
  3. `utils/f_dataPreprocess2` + `LM_solver/f_optm_MLE_cam` — plane-constrained camera-only BA,
  4. `LM_solver/f_initT_withPlane` — closed-form init of rotation (SVD on plane normals), translation and SfM scale; rejects degenerate data (`conf`, `lambda_min`),
  5. `utils/f_dataPreprocess` (LiDAR plane + covariance per frame, `f_findPlaneWithpx`, `f_calcPlaneCovariance`) + `LM_solver/f_optm_MLE_with_cam` — final LM over camera poses and extrinsic (Lie-algebra params, analytic Jacobians in `LM_solver/jocbian/`).
- `matlab/main_cali_simu.m` — Monte-Carlo evaluation on Gazebo data with ground truth `TGt` (paths hard-coded to the authors' disk).
- MATLAB-only dependencies: `pcread`/`pcdownsample` and `ransac` (Computer Vision Toolbox), `createns`/`knnsearch`/`rangesearch` (Statistics), `rotm2quat`/`eul2rotm` (Robotics), `string` arithmetic (`"a"+"b"`) in `f_load_data` and in the optimisers' progress prints, `max(x,[],'all')`.
- `ros_ws/src/livox_cam_tools` — `liv_map_cam_recorder`, `img_recorder`, `livox_map_{real,simu}`, `bag_extractor` (catkin; cv_bridge, pcl_ros; OpenCV 3 legacy C API, so ROS Melodic).

## Data

Authors' Google Drive folder `15Ev3qeRZoKknBvDcjrhP_d7PFisJME6W`: `real/scene2` (12 frames, `img`, `img_un`, ascii PCD with intensity, COLMAP `models/`) and `simu/noise-0.0{1,2,3}` (12 Gazebo frames each; GT in `main_cali_simu.m`).

## Docker (replication)

- `Dockerfile` — `gnuoctave/octave:9.4.0` + statistics 1.7.3 + gdown. Runs the upstream MATLAB functions unmodified in Octave through `docker/run_calib.m` (headless equivalent of `main_cali_real.m`, also simu mode with GT error) and shims in `docker/octave_shims/`: MATLAB-toolbox replacements (`pcread` ascii PCD, `ransac` MSAC, `createns`/`knnsearch`/`rangesearch` blocked brute force, `rotm2quat` [w x y z], `eul2rotm`), MATLAB semantics (`max(...,'all')`, `expm` returning NaN instead of aborting on non-finite input), Octave-compatible `f_load_data` (no string arithmetic), and two speed-only equivalent rewrites (`f_calcPlaneCovariance` vectorised, `f_findPlaneWithpx` single concatenation). Shims dir is added last so it shadows upstream copies. Runtime: real ~9 min, simu noise-0.02 ~36 min (single core, interpreted LM loops).
- `docker/run_demo.sh [all|real|simu] [noise-0.02]` — fetches data if missing (`docker/fetch_data.sh`, `docker/data_files.txt`), runs real/scene2 and a simu set, prints `[demo] RESULT: PASS|FAIL`.
- `docker/Dockerfile.ros` — ROS Melodic build of `ros_ws`; default command `docker/ros_check.sh` checks the 5 executables.

```bash
docker build -t osrr/chenfeiyi__pbacalib:demo --progress=plain .
docker run --rm --name osrr_pbacalib -v /path/to/data:/data osrr/chenfeiyi__pbacalib:demo        # all
docker build -f docker/Dockerfile.ros -t osrr/chenfeiyi__pbacalib:ros --progress=plain .
docker run --rm --name osrr_pbacalib_ros osrr/chenfeiyi__pbacalib:ros
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/chenfeiyi__pbacalib:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/chenfeiyi__pbacalib:demo osrr/chenfeiyi__pbacalib:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
