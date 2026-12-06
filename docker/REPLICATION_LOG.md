---
venue: ICRA
year: 2018
repo: peteflorence__nanomap
url: https://github.com/peteflorence/nanomap
commit: 32c987c
paper: "NanoMap: Fast, Uncertainty-Aware Proximity Queries with Lazy Search Over Local 3D Data"
languages: C++
ros: none (core is ROS-free; ROS-only visualizer not built; pcl_conversions replaced by a stub header)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/CMakeLists.txt, docker/run_demo.sh, docker/stub_include/pcl_conversions/pcl_conversions.h, docker/bench/nanomap_bench.cpp
base_image: ubuntu:20.04
gpu_required: "no"
data: synthetic (ray-cast depth frames of a random sphere/cylinder world, generated in the container)
demo: "builds NanoMap core + nanomap_ros gtest; synthetic 30 Hz depth fly-through with drifting 90 Hz poses, NanoMap vs single-frame k-d tree vs OctoMap(0.6 m)+DynamicEDT3D: insertion/query/pose-correction timings and distance accuracy"
run_command: docker build --progress=plain -t osrr/peteflorence__nanomap:demo . && docker run --rm --name osrr_nanomap osrr/peteflorence__nanomap:demo
result: success
result_detail: "80x60: NanoMap insert 0.43 ms/frame vs OctoMap+EDT 4.8 ms, query 3.3 us (in-FOV) / 4.4 us (behind), 1000 queries 3.7-4.8 ms vs 4.9 ms, crossover ~1-1.5k queries; pose correction 0.01-0.7 ms vs 4-225 ms; in-FOV median dist error 0.10 m; gtest 4/5 (VerifyCanUpdateAll fails, upstream bug fixed later in nanomap_ros)"
fixes: "missing nanoflann_two.hpp fetched from nanomap_ros@650e80b; ROS pcl_conversions header replaced by stub; missing #include <deque> supplied via stub; kd_tree_two.h has no include guard (include only via nanomap.h); CMakeLists written; nanomap_ros test adapted (SetSensorRange removed)"
image_size: 3.43 GB
build_minutes: 3
work_minutes: 35
date: "2026-12-06"
---

## Summary

The repository is a bare snapshot of the NanoMap C++ library (14 flat `.h/.cc` files; no build system, README, tests or main). I wrote a ROS-free CMake build, fetched the missing `nanoflann_two.hpp` (and the gtest file) from the sibling repo `peteflorence/nanomap_ros` at a pinned commit, and wrote a synthetic benchmark. It flies a simulated depth camera through random obstacles with drifting odometry poses and compares NanoMap with a single-frame k-d tree and OctoMap (0.6 m voxels, as in the paper) plus DynamicEDT3D. The benchmark measures insertion, query, total-per-frame and pose-correction times, and checks returned distances against analytic ground truth. Everything ran CPU-only. The qualitative claims of the paper reproduce: NanoMap has a very cheap build and slower queries, so it is faster for up to about 10^3 queries per frame, and pose corrections are 2-3 orders of magnitude cheaper.

## Repository

- Files: `nanomap.{h,cc}` (facade), `pose_manager.*`, `structured_point_cloud_chain.*` (Algorithm 1 query), `structured_point_cloud.h`, `kd_tree_two.h` (nanoflann wrapper), `fov_evaluator.*`, plus ROS-only `nanomap_visualizer.*`, `frustum_visualization.h`.
- Dependencies: Eigen, PCL (only `pcl::PointCloud<PointXYZ>`), nanoflann (`nanoflann_two.hpp`, **not included**), ROS `pcl_conversions` header (included but not used).
- The maintained version is `peteflorence/nanomap_ros` (newer code: `SetSensorRange`, a fixed `AddPoseUpdates`, a gtest, and a ROS `benchmarking_node`). The paper's benchmark dataset and scripts were on Docker Hub `flamitdraper/mapping` and were not used.

## Steps

1. Read all sources. `kd_tree_two.h` includes `nanoflann_two.hpp`, which is missing. `gh search code` found it in `peteflorence/nanomap_ros/src` (nanoflann 1.2.2, BSD). The Dockerfile downloads it, along with `test/test_nanomap.cpp`, from commit `650e80b02f29`.
2. Paper (arXiv 1802.09076) and nanomap_ros README: Fig. 10 (total time vs number of queries) and Fig. 11 (time to absorb n corrected poses) are the timing results. Both are plots only, with no tables. Values read off the README figures (Skylake i7, single core, 320x240 depth, 20 m range, N=150):
   - NanoMap best case: about 1 ms at 1 query, 2.6 ms at 1000, 6.7 ms at 6000.
   - NanoMap worst case: about 7.3 ms at 1000 queries, 25 ms at 6000.
   - OctoMap (0.6 m): about 47 ms flat. Voxblox: about 45 ms. Ewok: about 15 ms.
   - Crossover with the fused maps: about 10^4 queries.
   - Pose correction: NanoMap about 0.05 ms (1 pose), 1.9 ms (100), 12 ms (1000). OctoMap about 47 ms, 4.7 s and 45 s.
3. Wrote `docker/CMakeLists.txt`, which builds the four core `.cc` files into `libnanomap.a`, the benchmark, and the gtest. Base image: `ubuntu:20.04` with apt `libpcl-dev`, `liboctomap-dev`, `libdynamicedt3d-dev` and `libgtest-dev`.
4. First build errors:
   - `pose_manager.h:30: error: 'deque' in namespace 'std' does not name a template type`. The upstream code relied on the ROS headers to pull in `<deque>`. Fixed in the stub `pcl_conversions.h`, which includes `pcl/point_cloud.h`, `pcl/point_types.h`, `<deque>`, `<memory>`, `<vector>` and `<limits>`.
   - `kd_tree_two.h: redefinition of 'struct PointCloudTwo<T>'`: the header has no include guard. Fixed by including it only through `nanomap.h`.
5. gtest from nanomap_ros (with `SetSensorRange` removed): 4 of 5 pass. `UpdatePoses.VerifyCanUpdateAll` fails because some edges are not updated by `AddPoseUpdates`. A diff against nanomap_ros shows that this function and `PoseManager::AddPose` were later fixed there ("grab oldest pose time we care about, before deleting anything"). It is an upstream bug of this snapshot. The benchmark shows it too: a 300-pose correction changes only 43 of about 100 affected edges.
6. Benchmark harness `docker/bench/nanomap_bench.cpp`:
   - Scene: 220 spheres and 220 vertical cylinders plus a ground plane.
   - Trajectory: 5 m/s with a lateral and vertical sinusoid.
   - Camera: ray-cast pinhole depth with upstream K (fx=205.27, 320x240, binning 1 or 4), 20 m range, depth noise 0.002·z².
   - Depth at 30 Hz; poses at 90 Hz with random-walk position and yaw drift (the noisy poses go to all mappers).
   - Every 10th frame after the history fills (N=150), three query sets of 1000 points each, in the current body frame: in-FOV, behind the camera, and the 10x10x10 grid from upstream `benchmarking_node`.
   - Accuracy: the returned NN distance is compared with the analytic distance to the scene from the true pose. Queries inside obstacles are excluded.
   - Baselines: the last frame's k-d tree (upstream KDTreeTwo), and OctoMap 0.6 m with DynamicEDT3D (incremental `update()`, `getDistance`).
   - Pose correction: `AddPoseUpdates` with the last n true poses, against re-inserting the affected clouds into a fresh OcTree. This OctoMap figure is a lower bound for a full rebuild.
7. The first run's PASS check counted queries inside obstacles as invalid. I changed the accounting to exclude them, then reran.

## Result

Host load: `uptime` load average 22.8 to 26.0 on 16 cores during the run (the host was busy). CPU only, single-threaded benchmark.

```
[demo] gtest: [  PASSED  ] 4 tests.  [  FAILED  ] UpdatePoses.VerifyCanUpdateAll
=== benchmark A: 80x60 binned depth, N=150 (300 frames, ~3600 pts/frame) ===
  NanoMap AddPointCloud 0.431 ms | kd-tree build 0.344 | OctoMap insert 2.716 + EDT update 2.049
  per-query us: nanomap fov 3.26, behind 4.37, grid 6.38 | kd last frame ~0.7-0.8 | octomap_edt 0.04-0.09
  fov_status: fov  free_space=11311 laterally_outside_fov=141 occluded=3548; behind  behind=761 free_space=14239
  accuracy (median |err| m / % overestimating >0.3 m):
    nanomap/fov 0.101/30.8%  nanomap/behind 0.275/48.1%  nanomap/grid 0.170/38.4%
    kdtree_last_frame/fov 0.104/31.3%  kdtree_last_frame/behind 5.399/100%  grid 3.099/86.3%
    octomap_edt/fov 0.225/7.5%  behind 0.228/6.8%  grid 0.204/10.0%
  total ms   n=1: NM 0.43 | kd 0.34 | Octo 4.77;  n=1000: NM 3.69 (best) 4.80 (worst) | Octo 4.85
             n=6000: NM 19.98 / 26.62 | Octo 5.30;  n=1e5: NM 326 / 437 | Octo 13.7
  pose correction (ms) n=2: 0.012 vs 4.33; n=10: 0.039 vs 10.96; n=100: 0.245 vs 86.2; n=300: 0.723 vs 225
  [bench] RESULT: PASS
=== benchmark B: 320x240 depth, N=150 (240 frames, ~59k pts/frame) ===
  NanoMap AddPointCloud 8.195 ms | kd-tree build 7.403 | OctoMap insert 17.188 + EDT 1.720
  per-query us: nanomap fov 5.45, behind 10.91, grid 10.19 | kd ~1.8-2.4 | octomap_edt ~0.04
  nanomap/fov median err 0.106 m; octomap_edt/fov 0.250 m
  total ms  n=1: NM 8.20 | Octo 18.91;  n=1000: NM 13.64 / 19.10 | Octo 18.96;  n=6000: NM 40.9 / 73.7 | Octo 19.2
  pose correction (ms) n=100: 0.204 vs 572; n=300: 0.734 vs 1633
  [bench] RESULT: PASS
[demo] RESULT: PASS (gtest exit 1)
```

Comparison with the paper:
- NanoMap's own costs are in the paper's range:
  - Insertion: 0.4 ms (80x60) to 8 ms (320x240), against about 1 ms in the paper.
  - Queries: 3-11 µs each. The paper's 1000-query totals of 2.6 ms (best) and 7.3 ms (worst) imply about 2-7 µs per query.
  - Pose corrections: 0.01-0.7 ms, against 0.05-4 ms in the paper.
- The ordering versus OctoMap reproduces: NanoMap is cheaper for few queries and pose corrections are 2-3 orders of magnitude faster. The crossover is lower than the paper's ~10^4: about 1-1.5k queries here, against 10^4 in the paper. Here OctoMap insertion costs 5-19 ms, not about 47 ms, because the world is small and sparse, and the EDT is updated incrementally. In the paper, OctoMap's cost was dominated by the 320x240, 20 m urban scans.
- Accuracy: for in-FOV queries NanoMap matches the single-frame k-d tree (median error 0.10 m). For queries behind the camera it is far better (0.27 m against 5.4 m), because it searches the history. OctoMap+EDT has fewer overestimates (it fuses all frames) but a voxel-limited median error of about 0.22 m.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/peteflorence__nanomap.git
cd peteflorence__nanomap
docker build --progress=plain -t osrr/peteflorence__nanomap:demo .
docker run --rm --name osrr_nanomap osrr/peteflorence__nanomap:demo
# custom: binning frames history octomap_res seed
docker run --rm osrr/peteflorence__nanomap:demo /opt/nanomap/build/nanomap_bench 4 300 150 0.6 7
```
The build log is in `/data/ecervera/replication_scratch/peteflorence__nanomap/build.log`; run logs are `run1.log` and `run2.log` in the same folder. Total runtime of the demo is about 30 s.

## Limitations / notes

- The data is synthetic, not the paper's Unity urban flight log (which was on the `flamitdraper/mapping` Docker Hub image). Voxblox and Ewok baselines were not built; OctoMap+DynamicEDT3D stands in for the fused-map baselines.
- The Fig. 10/11-style totals are composed as mean insertion + n × mean per-query time. The OctoMap pose-correction figure is a lower bound: it re-inserts only the affected clouds into a fresh tree.
- This snapshot hard-codes the sensor horizon to 10 m and has the `AddPoseUpdates` bug noted above (fixed in nanomap_ros). The demo does not gate on the gtest; it reports its exit code.
- `KnnQuery` applies the full edge transform, including translation, to the sigma vector. This is upstream behaviour and inflates the FOV bounding box when searching history.
- The host was heavily loaded (load average 22-26 on 16 cores), so absolute timings are noisy. The CPU differs from the paper's Skylake i7. The GPU was not used and is not needed.
- The image is 3.4 GB, mostly `libpcl-dev` (only the PCL headers are needed).
