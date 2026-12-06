# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

NanoMap (Florence, Carter, Ware, Tedrake, ICRA 2018): a data structure for fast, pose-uncertainty-aware proximity (k-nearest-neighbour) queries over a *history of depth frames* instead of a fused voxel map. Each depth frame keeps its own k-d tree; frames are linked by relative transforms from a pose history. A query in the current body frame is transformed backwards through the chain until a frame whose FOV contains it (and is not occluded) is found; the NN in that frame is returned together with the accumulated (axis-aligned) uncertainty.

This repository is a **bare library snapshot**: flat `.h/.cc` files, no build system, no README, no tests, no `main`. The maintained ROS package is `peteflorence/nanomap_ros` (newer version of the same files, plus `nanoflann_two.hpp`, a gtest file and example nodes).

## Architecture

- `nanomap.h/.cc` — `NanoMap` facade: `AddPose` (timestamped 6-DOF, ~100 Hz), `AddPointCloud` (organized `pcl::PointCloud<PointXYZ>` in sensor RDF frame, buffered until a later pose allows interpolation), `AddPoseUpdates` (sliding-window pose corrections, ≥2 poses, ≥10 Hz), `KnnQuery(NanoMapKnnArgs)`, `SetCameraInfo(binning, w, h, K)`, `SetBodyToRdf`, `SetNumDepthImageHistory`.
- `pose_manager.*` — deque of poses (newest first), interpolation, relative transforms `inv(T_to) * T_from`.
- `structured_point_cloud_chain.*` — deque of (edge transform, cloud) newest first; `KnnQuery` implements Algorithm 1 of the paper (sigma grows by 0.005 m per edge).
- `structured_point_cloud.h` + `kd_tree_two.h` — per-frame nanoflann k-d tree (NaNs skipped). `kd_tree_two.h` has **no include guard** and includes `nanoflann_two.hpp`, which is **not in this repo**.
- `fov_evaluator.*` — behind / laterally outside / beyond horizon (hard-coded 10 m here) / occluded / free_space via projection with K and the organized cloud (`cloud->at(px, py)`; the cloud must be organized with width = w/binning).
- `nanomap_visualizer.*`, `frustum_visualization.h` — ROS-only (RViz markers); not needed by the core.
- `nanomap_types.h` includes `<pcl_conversions/pcl_conversions.h>` (ROS) although only `pcl::PointCloud<pcl::PointXYZ>` is used.

Known quirks of this snapshot: `pose_manager.h` uses `std::deque` without `#include <deque>` (relied on ROS headers); `AddPoseUpdates` does not update all edges (the nanomap_ros gtest `UpdatePoses.VerifyCanUpdateAll` fails; fixed later in nanomap_ros); no `SetSensorRange`.

## Build / run (replication, Docker)

All replication files are untracked additions: `Dockerfile`, `docker/`.

```bash
docker build --progress=plain -t osrr/peteflorence__nanomap:demo .
docker run --rm --name osrr_nanomap osrr/peteflorence__nanomap:demo      # gtest + 2 benchmarks, prints [demo] RESULT
docker run --rm osrr/peteflorence__nanomap:demo /opt/nanomap/build/nanomap_bench <binning> <frames> <history> <octo_res> <seed>
```

- Base `ubuntu:20.04`, apt: Eigen, PCL 1.10 (headers only used), OctoMap 1.9.3 + DynamicEDT3D, gtest. CPU only.
- `docker/CMakeLists.txt` builds the four core `.cc` files into `libnanomap.a` (visualizer excluded), `nanomap_bench`, and `test_nanomap`.
- `docker/stub_include/pcl_conversions/pcl_conversions.h` replaces the ROS header (and adds the missing std includes).
- `nanoflann_two.hpp` and `test/test_nanomap.cpp` are downloaded from `peteflorence/nanomap_ros@650e80b` at build time (`SetSensorRange` line removed from the test).
- `docker/bench/nanomap_bench.cpp`: synthetic fly-through (spheres + cylinders + ground, ray-cast depth camera with K of upstream `benchmarking_node`, 30 Hz depth, 90 Hz poses with odometry drift). Compares NanoMap vs single-frame k-d tree vs OctoMap(0.6 m)+DynamicEDT3D: insertion time, per-query time (in-FOV, behind, grid sets), accuracy vs analytic distance, Fig.10-style total time vs #queries, Fig.11-style pose-correction time. Exits 0 and prints `[bench] RESULT: PASS` if the checks hold.
- `docker/run_demo.sh`: runs the gtest (reported, not gating) and the benchmark at 80x60 (binning 4) and 320x240.

## Docker (replication)

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/peteflorence__nanomap:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/peteflorence__nanomap:demo osrr/peteflorence__nanomap:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
