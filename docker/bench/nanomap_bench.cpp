// Replication benchmark harness for NanoMap (ICRA 2018). Not part of upstream.
//
// A simulated depth camera (pinhole, K from upstream's benchmarking_node) flies
// through a random forest of spheres / vertical cylinders above a ground plane.
// Poses are given to the mappers with accumulated odometry drift (noisy poses).
// For each frame we time:
//   * NanoMap: AddPose (90 Hz) + AddPointCloud (30 Hz), history N=150
//   * single-frame k-d tree (last cloud only, upstream KDTreeTwo/nanoflann)
//   * OctoMap (0.6 m voxels, like the paper) + DynamicEDT3D distance field
// and the per-query cost of nearest-obstacle queries for three query sets:
//   fov    : points inside the current camera frustum (NanoMap best case)
//   behind : points behind the camera (forces NanoMap to search history; worst case)
//   grid   : 10x10x10 grid in [-5,5]^3 around the body (upstream benchmarking_node)
// Accuracy: returned nearest-obstacle distance vs analytic ground truth distance
// computed from the TRUE pose and the analytic scene.
// Finally the pose-correction benchmark of the paper (Fig. 11): time to absorb a
// correction of the last n poses (NanoMap::AddPoseUpdates vs OctoMap re-insertion).

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <random>
#include <string>
#include <vector>
#include <map>
#include <sstream>

#include "nanomap.h"
// kd_tree_two.h (no include guard upstream) comes in via nanomap.h

#include <octomap/octomap.h>
#include <dynamicEDT3D/dynamicEDTOctomap.h>

using Clock = std::chrono::steady_clock;
static double ms_since(Clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

// ---------------------------------------------------------------- scene
struct Sphere { Vector3 c; double r; };
struct Cyl { double x, y, r, h; };
struct Scene {
  std::vector<Sphere> spheres;
  std::vector<Cyl> cyls;
};

static const double kSpeed = 5.0;  // m/s
static Vector3 TruePos(double t) {
  return Vector3(kSpeed * t, 2.0 * std::sin(0.3 * t), 2.0 + 0.3 * std::sin(0.5 * t));
}
static double TrueYaw(double t) {
  double dx = kSpeed, dy = 2.0 * 0.3 * std::cos(0.3 * t);
  return std::atan2(dy, dx);
}
static Quat YawQuat(double yaw) { return Quat(Eigen::AngleAxisd(yaw, Vector3::UnitZ())); }

static Scene MakeScene(std::mt19937& rng, double length) {
  Scene s;
  std::uniform_real_distribution<double> ux(4.0, length), uy(-15.0, 15.0), uz(0.5, 5.0);
  std::uniform_real_distribution<double> ur(0.3, 1.2), ucr(0.2, 0.6), uh(2.0, 8.0);
  auto clear_of_path = [&](double x, double y, double z, double r) {
    double t = x / kSpeed;
    Vector3 p = TruePos(t);
    double d = std::hypot(p.y() - y, z < 0 ? 0 : (p.z() - z));
    return d > r + 1.2;
  };
  int tries = 0;
  while ((int)s.spheres.size() < 220 && tries++ < 100000) {
    Sphere sp{Vector3(ux(rng), uy(rng), uz(rng)), ur(rng)};
    if (clear_of_path(sp.c.x(), sp.c.y(), sp.c.z(), sp.r)) s.spheres.push_back(sp);
  }
  tries = 0;
  while ((int)s.cyls.size() < 220 && tries++ < 100000) {
    Cyl c{ux(rng), uy(rng), ucr(rng), uh(rng)};
    if (std::abs(TruePos(c.x / kSpeed).y() - c.y) > c.r + 1.2) s.cyls.push_back(c);
  }
  return s;
}

// analytic distance from world point to scene surface (0 if inside)
static double TrueDistance(const Scene& s, const Vector3& q) {
  double d = std::max(0.0, q.z());  // ground plane z=0
  for (auto& sp : s.spheres) d = std::min(d, std::max(0.0, (q - sp.c).norm() - sp.r));
  for (auto& c : s.cyls) {
    double radial = std::max(0.0, std::hypot(q.x() - c.x, q.y() - c.y) - c.r);
    double vert = q.z() > c.h ? q.z() - c.h : (q.z() < 0 ? -q.z() : 0.0);
    d = std::min(d, std::hypot(radial, vert));
  }
  return d;
}

// ray: o + t*dir, return smallest t>0 hit (inf if none)
static double RayCast(const Scene& s, const std::vector<int>& sph_idx, const std::vector<int>& cyl_idx,
                      const Vector3& o, const Vector3& dir) {
  double best = std::numeric_limits<double>::infinity();
  if (dir.z() < -1e-9) best = -o.z() / dir.z();
  for (int i : sph_idx) {
    const Sphere& sp = s.spheres[i];
    Vector3 oc = o - sp.c;
    double a = dir.squaredNorm(), b = oc.dot(dir), c = oc.squaredNorm() - sp.r * sp.r;
    double disc = b * b - a * c;
    if (disc < 0) continue;
    double t = (-b - std::sqrt(disc)) / a;
    if (t > 1e-6 && t < best) best = t;
  }
  for (int i : cyl_idx) {
    const Cyl& cy = s.cyls[i];
    double ox = o.x() - cy.x, oy = o.y() - cy.y;
    double a = dir.x() * dir.x() + dir.y() * dir.y();
    if (a < 1e-12) continue;
    double b = ox * dir.x() + oy * dir.y(), c = ox * ox + oy * oy - cy.r * cy.r;
    double disc = b * b - a * c;
    if (disc < 0) continue;
    double t = (-b - std::sqrt(disc)) / a;
    if (t > 1e-6 && t < best) {
      double z = o.z() + t * dir.z();
      if (z >= 0 && z <= cy.h) best = t;
    }
  }
  return best;
}

// ---------------------------------------------------------------- camera
struct Camera {
  int W, H;
  Matrix3 K;           // for this resolution
  Matrix3 body_to_rdf;
  double max_range = 20.0;
};

// organized cloud in sensor RDF frame (camera at body origin)
static PointCloudPtr RenderDepth(const Scene& s, const Camera& cam, const Vector3& p, const Quat& q,
                                 std::mt19937& rng) {
  std::vector<int> sph, cyl;
  for (int i = 0; i < (int)s.spheres.size(); i++)
    if ((s.spheres[i].c - p).norm() < cam.max_range + 1.5 + s.spheres[i].r) sph.push_back(i);
  for (int i = 0; i < (int)s.cyls.size(); i++)
    if (std::hypot(s.cyls[i].x - p.x(), s.cyls[i].y - p.y()) < cam.max_range + 1.5 + s.cyls[i].r) cyl.push_back(i);
  Matrix3 Kinv = cam.K.inverse();
  Matrix3 R_wr = q.toRotationMatrix() * cam.body_to_rdf.transpose();  // rdf -> world
  std::normal_distribution<double> n01(0.0, 1.0);
  PointCloudPtr cloud(new pcl::PointCloud<pcl::PointXYZ>(cam.W, cam.H));
  cloud->is_dense = false;
  const float nanv = std::numeric_limits<float>::quiet_NaN();
  for (int v = 0; v < cam.H; v++) {
    for (int u = 0; u < cam.W; u++) {
      Vector3 d_rdf = Kinv * Vector3(u + 0.5, v + 0.5, 1.0);  // z = 1 -> t is depth
      double t = RayCast(s, sph, cyl, p, R_wr * d_rdf);
      pcl::PointXYZ& pt = cloud->at(u, v);
      if (!(t < cam.max_range)) { pt.x = pt.y = pt.z = nanv; continue; }
      t += 0.002 * t * t * n01(rng);  // stereo-like depth noise
      Vector3 P = t * d_rdf;
      pt.x = P.x(); pt.y = P.y(); pt.z = P.z();
    }
  }
  return cloud;
}

// ---------------------------------------------------------------- stats
struct Stat {
  std::vector<double> v;
  void add(double x) { v.push_back(x); }
  double mean() const { double s = 0; for (double x : v) s += x; return v.empty() ? NAN : s / v.size(); }
  double pct(double p) const {
    if (v.empty()) return NAN;
    std::vector<double> w = v; std::sort(w.begin(), w.end());
    return w[std::min(w.size() - 1, (size_t)(p * (w.size() - 1) + 0.5))];
  }
};
struct AccStat {
  Stat abs_err; int n = 0, valid = 0, over = 0;  // over: overestimates distance by > 0.3 m (unsafe)
  // queries inside obstacles / below ground (truth == 0) are not counted
  void add(bool ok, double est, double truth) {
    if (!(truth > 0)) return;
    n++;
    if (!ok) return;
    valid++;
    abs_err.add(std::abs(est - truth));
    if (est - truth > 0.3) over++;
  }
};

static Matrix4 PoseMat(const Vector3& p, const Quat& q) {
  Matrix4 T = Matrix4::Identity();
  T.block<3, 3>(0, 0) = q.toRotationMatrix();
  T.block<3, 1>(0, 3) = p;
  return T;
}
static NanoMapTime ToTime(double t) {
  uint32_t sec = (uint32_t)std::floor(t);
  uint32_t nsec = (uint32_t)std::llround((t - sec) * 1e9);
  if (nsec >= 1000000000u) { sec++; nsec -= 1000000000u; }
  return NanoMapTime(sec, nsec);
}

struct Frame { double t; PointCloudPtr cloud; Vector3 p_noisy; Quat q_noisy; };

int main(int argc, char** argv) {
  int binning = argc > 1 ? std::atoi(argv[1]) : 4;    // 1 -> 320x240, 4 -> 80x60
  int num_frames = argc > 2 ? std::atoi(argv[2]) : 300;
  int history = argc > 3 ? std::atoi(argv[3]) : 150;
  double octo_res = argc > 4 ? std::atof(argv[4]) : 0.6;
  unsigned seed = argc > 5 ? std::atoi(argv[5]) : 7;
  std::mt19937 rng(seed);

  Matrix3 K_full;
  K_full << 205.27, 0.0, 160.0, 0.0, 205.27, 120.0, 0.0, 0.0, 1.0;  // upstream benchmarking_node
  Camera cam;
  cam.W = 320 / binning; cam.H = 240 / binning;
  cam.K = K_full / binning; cam.K(2, 2) = 1.0;
  cam.body_to_rdf << 0, -1, 0, 0, 0, -1, 1, 0, 0;  // upstream

  const double cam_hz = 30.0, pose_hz = 90.0;  // 3 poses per depth frame
  double length = kSpeed * num_frames / cam_hz + 30.0;
  Scene scene = MakeScene(rng, length);
  printf("[bench] scene: %zu spheres, %zu cylinders, ground plane; path %.0f m at %.1f m/s\n",
         scene.spheres.size(), scene.cyls.size(), kSpeed * num_frames / cam_hz, kSpeed);
  printf("[bench] camera %dx%d (binning %d), 20 m range, %d frames @30 Hz, poses @90 Hz, history N=%d, octomap res %.2f m\n",
         cam.W, cam.H, binning, num_frames, history, octo_res);

  NanoMap nanomap;
  nanomap.SetCameraInfo((double)binning, 320.0, 240.0, K_full);
  nanomap.SetNumDepthImageHistory(history);
  nanomap.SetBodyToRdf(cam.body_to_rdf);

  octomap::OcTree octree(octo_res);
  octomap::point3d bbx_min(-10, -25, -1), bbx_max(length + 25, 25, 12);
  DynamicEDTOctomap edt(5.0f, &octree, bbx_min, bbx_max, false);

  // odometry drift (random walk in world frame)
  std::normal_distribution<double> n_pos(0.0, 0.004), n_yaw(0.0, 0.0004);
  Vector3 drift_p = Vector3::Zero(); double drift_yaw = 0.0;

  Stat t_nm_pose, t_nm_insert, t_kd_insert, t_oc_insert, t_oc_edt, t_render;
  std::map<std::string, Stat> t_query;      // per-query microseconds
  std::map<std::string, AccStat> acc;
  std::map<std::string, std::map<std::string, int>> fov_hist;
  std::vector<NanoMapPose> all_true_poses;
  std::vector<Frame> frames;
  KDTreeTwo<double> last_kd;
  bool have_last = false;
  Vector3 last_p; Quat last_q;
  int total_points = 0;

  int pose_idx = 0;
  for (int f = 0; f < num_frames; f++) {
    double t_cloud = f / cam_hz;
    // poses up to and including one step after the cloud time (needed for interpolation)
    double t_need = t_cloud + 1.0 / pose_hz;
    Vector3 p_noisy; Quat q_noisy;
    while (pose_idx / pose_hz <= t_need + 1e-9) {
      double tp = pose_idx / pose_hz;
      drift_p += Vector3(n_pos(rng), n_pos(rng), 0.25 * n_pos(rng));
      drift_yaw += n_yaw(rng);
      Vector3 pt = TruePos(tp);
      double yaw = TrueYaw(tp);
      NanoMapPose noisy(Eigen::AngleAxisd(drift_yaw, Vector3::UnitZ()) * pt + drift_p, YawQuat(yaw + drift_yaw), ToTime(tp));
      NanoMapPose truth(pt, YawQuat(yaw), ToTime(tp));
      all_true_poses.push_back(truth);
      auto t0 = Clock::now();
      nanomap.AddPose(noisy);
      t_nm_pose.add(ms_since(t0));
      if (std::abs(tp - t_cloud) < 1e-9) { p_noisy = noisy.position; q_noisy = noisy.quaternion; }
      pose_idx++;
    }
    // render at true pose
    auto t0 = Clock::now();
    PointCloudPtr cloud = RenderDepth(scene, cam, TruePos(t_cloud), YawQuat(TrueYaw(t_cloud)), rng);
    t_render.add(ms_since(t0));
    for (auto& p : cloud->points) if (!std::isnan(p.z)) total_points++;

    // NanoMap insertion
    t0 = Clock::now();
    nanomap.AddPointCloud(cloud, ToTime(t_cloud), f);
    t_nm_insert.add(ms_since(t0));

    // single-frame kd-tree insertion
    t0 = Clock::now();
    last_kd.InitializeNew(cloud);
    t_kd_insert.add(ms_since(t0));
    have_last = true; last_p = p_noisy; last_q = q_noisy;

    // OctoMap insertion (world frame from noisy pose) + EDT update
    Matrix3 R_wr = q_noisy.toRotationMatrix() * cam.body_to_rdf.transpose();
    t0 = Clock::now();
    octomap::Pointcloud oc;
    oc.reserve(cloud->size());
    for (auto& p : cloud->points) {
      if (std::isnan(p.z)) continue;
      Vector3 w = R_wr * Vector3(p.x, p.y, p.z) + p_noisy;
      oc.push_back((float)w.x(), (float)w.y(), (float)w.z());
    }
    octree.insertPointCloud(oc, octomap::point3d(p_noisy.x(), p_noisy.y(), p_noisy.z()), cam.max_range);
    t_oc_insert.add(ms_since(t0));
    t0 = Clock::now();
    edt.update();
    t_oc_edt.add(ms_since(t0));

    frames.push_back({t_cloud, cloud, p_noisy, q_noisy});

    // ----- queries (once the history is reasonably deep)
    if (f >= std::min(history, num_frames / 2) && f % 10 == 0) {
      // the "current" body pose = latest pose given to NanoMap (true & believed)
      double t_now = (pose_idx - 1) / pose_hz;
      Vector3 p_true = TruePos(t_now); Quat q_true = YawQuat(TrueYaw(t_now));
      Vector3 p_cur_noisy = Eigen::AngleAxisd(drift_yaw, Vector3::UnitZ()) * p_true + drift_p;
      Quat q_cur_noisy = YawQuat(TrueYaw(t_now) + drift_yaw);
      Matrix4 T_w_body_noisy = PoseMat(p_cur_noisy, q_cur_noisy);
      // relative transform current body -> last cloud body (noisy), for the kd baseline
      Matrix4 T_last_cur = PoseMat(last_p, last_q).inverse() * T_w_body_noisy;

      std::uniform_real_distribution<double> uu(0, cam.W), uv(0, cam.H), ud(0.6, 9.5);
      std::uniform_real_distribution<double> bx(-6.0, -1.0), by(-3.0, 3.0), bz(-1.5, 1.5);
      std::map<std::string, std::vector<Vector3>> sets;
      Matrix3 Kinv = cam.K.inverse();
      for (int i = 0; i < 1000; i++) {
        Vector3 r = ud(rng) * (Kinv * Vector3(uu(rng), uv(rng), 1.0));
        sets["fov"].push_back(cam.body_to_rdf.transpose() * r);
        sets["behind"].push_back(Vector3(bx(rng), by(rng), bz(rng)));
      }
      for (int ix = 0; ix < 10; ix++) for (int iy = 0; iy < 10; iy++) for (int iz = 0; iz < 10; iz++)
        sets["grid"].push_back(Vector3(-5 + ix * 10.0 / 9, -5 + iy * 10.0 / 9, -5 + iz * 10.0 / 9));

      for (auto& kv : sets) {
        const std::string& name = kv.first;
        const auto& qs = kv.second;
        // truth
        std::vector<double> truth(qs.size());
        Matrix3 Rt = q_true.toRotationMatrix();
        for (size_t i = 0; i < qs.size(); i++) truth[i] = TrueDistance(scene, Rt * qs[i] + p_true);

        // --- NanoMap
        std::vector<NanoMapKnnReply> replies(qs.size());
        NanoMapKnnArgs args;
        args.axis_aligned_linear_covariance = Vector3(0.1, 0.1, 0.1);
        args.early_exit = false;
        t0 = Clock::now();
        for (size_t i = 0; i < qs.size(); i++) {
          args.query_point_current_body_frame = qs[i];
          replies[i] = nanomap.KnnQuery(args);
        }
        t_query["nanomap/" + name].add(ms_since(t0) * 1000.0 / qs.size());
        for (size_t i = 0; i < qs.size(); i++) {
          auto& r = replies[i];
          std::ostringstream os; os << r.fov_status;
          fov_hist[name][os.str()]++;
          bool ok = !r.closest_points_in_frame_id.empty();
          double est = ok ? (r.closest_points_in_frame_id[0] - r.query_point_in_frame_id).norm() : 0;
          acc["nanomap/" + name].add(ok, est, truth[i]);
          if (truth[i] > 0 && r.fov_status == NanoMapFovStatus::free_space)
            acc["nanomap(free_space only)/" + name].add(ok, est, truth[i]);
        }

        // --- single-frame kd-tree (last cloud only)
        std::vector<double> kd_est(qs.size()); std::vector<bool> kd_ok(qs.size());
        t0 = Clock::now();
        for (size_t i = 0; i < qs.size(); i++) {
          Vector4 qa; qa << qs[i], 1.0;
          Vector3 qb = (T_last_cur * qa).head<3>();
          Vector3 qr = cam.body_to_rdf * qb;
          last_kd.SearchForNearest<1>(qr.x(), qr.y(), qr.z());
          kd_ok[i] = !last_kd.closest_pts.empty();
          if (kd_ok[i]) { auto& c = last_kd.closest_pts[0]; kd_est[i] = (Vector3(c.x, c.y, c.z) - qr).norm(); }
        }
        t_query["kdtree_last_frame/" + name].add(ms_since(t0) * 1000.0 / qs.size());
        for (size_t i = 0; i < qs.size(); i++) acc["kdtree_last_frame/" + name].add(kd_ok[i], kd_est[i], truth[i]);

        // --- OctoMap + DynamicEDT3D
        std::vector<double> oc_est(qs.size());
        t0 = Clock::now();
        for (size_t i = 0; i < qs.size(); i++) {
          Vector4 qa; qa << qs[i], 1.0;
          Vector3 w = (T_w_body_noisy * qa).head<3>();
          oc_est[i] = edt.getDistance(octomap::point3d(w.x(), w.y(), w.z()));
        }
        t_query["octomap_edt/" + name].add(ms_since(t0) * 1000.0 / qs.size());
        for (size_t i = 0; i < qs.size(); i++)
          acc["octomap_edt/" + name].add(oc_est[i] >= 0, oc_est[i], truth[i]);
      }
    }
  }
  (void)have_last;

  printf("[bench] rendered %d frames, avg %.0f valid points/frame, render %.1f ms/frame\n", num_frames,
         (double)total_points / num_frames, t_render.mean());

  printf("\n=== Insertion time per depth frame (ms): mean / p50 / p95 ===\n");
  printf("  %-28s %8.3f %8.3f %8.3f\n", "NanoMap AddPointCloud", t_nm_insert.mean(), t_nm_insert.pct(0.5), t_nm_insert.pct(0.95));
  printf("  %-28s %8.4f %8.4f %8.4f\n", "NanoMap AddPose (per pose)", t_nm_pose.mean(), t_nm_pose.pct(0.5), t_nm_pose.pct(0.95));
  printf("  %-28s %8.3f %8.3f %8.3f\n", "kd-tree (last frame) build", t_kd_insert.mean(), t_kd_insert.pct(0.5), t_kd_insert.pct(0.95));
  printf("  %-28s %8.3f %8.3f %8.3f\n", "OctoMap insertPointCloud", t_oc_insert.mean(), t_oc_insert.pct(0.5), t_oc_insert.pct(0.95));
  printf("  %-28s %8.3f %8.3f %8.3f\n", "DynamicEDT3D update", t_oc_edt.mean(), t_oc_edt.pct(0.5), t_oc_edt.pct(0.95));

  printf("\n=== Per-query time (us, mean over query batches) ===\n");
  for (auto& kv : t_query) printf("  %-34s %9.3f\n", kv.first.c_str(), kv.second.mean());

  printf("\n=== NanoMap fov_status histogram per query set ===\n");
  for (auto& kv : fov_hist) {
    printf("  %-7s", kv.first.c_str());
    for (auto& s : kv.second) printf(" %s=%d", s.first.c_str(), s.second);
    printf("\n");
  }

  printf("\n=== Accuracy vs analytic ground-truth distance (m) ===\n");
  printf("  %-44s %6s %6s %8s %8s %8s\n", "method/set", "n", "valid", "med|err|", "p90|err|", "over>0.3");
  for (auto& kv : acc)
    printf("  %-44s %6d %6d %8.3f %8.3f %7.1f%%\n", kv.first.c_str(), kv.second.n, kv.second.valid,
           kv.second.abs_err.pct(0.5), kv.second.abs_err.pct(0.9),
           kv.second.valid ? 100.0 * kv.second.over / kv.second.valid : 0.0);

  // Fig. 10 style: total time = insertion + n queries (best case: fov, worst case: behind)
  double nm_ins = t_nm_insert.mean();
  double oc_ins = t_oc_insert.mean() + t_oc_edt.mean();
  double kd_ins = t_kd_insert.mean();
  printf("\n=== Fig.10-style total time per frame (ms) = insertion + n_queries * per-query ===\n");
  printf("  %8s %14s %14s %14s %14s\n", "n_query", "NanoMap(best)", "NanoMap(worst)", "kd(lastframe)", "OctoMap+EDT");
  for (int nq : {1, 1000, 6000, 60000, 100000}) {
    printf("  %8d %14.2f %14.2f %14.2f %14.2f\n", nq, nm_ins + nq * t_query["nanomap/fov"].mean() / 1000.0,
           nm_ins + nq * t_query["nanomap/behind"].mean() / 1000.0,
           kd_ins + nq * t_query["kdtree_last_frame/fov"].mean() / 1000.0,
           oc_ins + nq * t_query["octomap_edt/fov"].mean() / 1000.0);
  }

  // Fig. 11 style: correct the last n poses
  printf("\n=== Fig.11-style pose-correction time (ms) ===\n");
  printf("  %8s %10s %14s %14s %14s\n", "n_poses", "clouds", "NanoMap", "NM edges chg", "OctoMap(reins)");
  bool nm_faster_all = true;
  for (int n : {2, 10, 100, 300}) {
    if (n > (int)all_true_poses.size()) break;
    std::vector<NanoMapPose> upd(all_true_poses.end() - n, all_true_poses.end());
    std::vector<Matrix4> e_before = nanomap.GetCurrentEdges();
    auto t0 = Clock::now();
    nanomap.AddPoseUpdates(upd);
    double nm_ms = ms_since(t0);
    std::vector<Matrix4> e_after = nanomap.GetCurrentEdges();
    int changed = 0;
    for (size_t k = 0; k < std::min(e_before.size(), e_after.size()); k++)
      if ((e_before[k] - e_after[k]).norm() > 1e-9) changed++;
    // OctoMap: re-insert, into a fresh tree, the clouds whose poses were corrected
    // (lower bound of a rebuild; a correct OctoMap update needs a full rebuild)
    double t_first = n > 0 ? (all_true_poses.size() - n) / pose_hz : 0;
    octomap::OcTree tree2(octo_res);
    int nclouds = 0;
    t0 = Clock::now();
    for (auto& fr : frames) {
      if (fr.t + 1e-9 < t_first) continue;
      nclouds++;
      Vector3 p = TruePos(fr.t); Quat q = YawQuat(TrueYaw(fr.t));
      Matrix3 R_wr = q.toRotationMatrix() * cam.body_to_rdf.transpose();
      octomap::Pointcloud oc;
      for (auto& pt : fr.cloud->points) {
        if (std::isnan(pt.z)) continue;
        Vector3 w = R_wr * Vector3(pt.x, pt.y, pt.z) + p;
        oc.push_back((float)w.x(), (float)w.y(), (float)w.z());
      }
      tree2.insertPointCloud(oc, octomap::point3d(p.x(), p.y(), p.z()), cam.max_range);
    }
    double oc_ms = ms_since(t0);
    printf("  %8d %10d %14.4f %14d %14.2f\n", n, nclouds, nm_ms, changed, oc_ms);
    if (nclouds > 0 && !(nm_ms < oc_ms)) nm_faster_all = false;
  }
  std::vector<Matrix4> edges = nanomap.GetCurrentEdges();
  printf("  NanoMap chain length after updates: %zu edges\n", edges.size());

  // ----- verdict
  const AccStat& a = acc["nanomap/fov"];
  double fov_med = a.abs_err.pct(0.5);
  bool ok_valid = a.valid > 0.99 * a.n;
  bool ok_acc = fov_med < 0.25;
  bool ok_chain = (int)edges.size() == std::min(history, num_frames);
  bool ok_insert = nm_ins < oc_ins;
  printf("\n[bench] checks: fov valid=%d/%d (%s), fov median err %.3f m (%s), chain=%zu (%s), "
         "NanoMap insert %.2f ms < OctoMap+EDT %.2f ms (%s), pose-correction faster (%s)\n",
         a.valid, a.n, ok_valid ? "ok" : "FAIL", fov_med, ok_acc ? "ok" : "FAIL", edges.size(),
         ok_chain ? "ok" : "FAIL", nm_ins, oc_ins, ok_insert ? "ok" : "FAIL", nm_faster_all ? "ok" : "FAIL");
  bool pass = ok_valid && ok_acc && ok_chain && ok_insert && nm_faster_all;
  printf("[bench] RESULT: %s\n", pass ? "PASS" : "FAIL");
  return pass ? 0 : 1;
}
