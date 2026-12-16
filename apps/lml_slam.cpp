// Runs LiDAR odometry (+ optional loop closure) on one KITTI raw drive and writes
// TUM trajectories, per-frame timings, accepted loops (checked against OXTS) and a summary.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>

#include <omp.h>

#include "lml/cli.hpp"
#include "lml/kitti_io.hpp"
#include "lml/map_io.hpp"
#include "lml/slam.hpp"
#include "lml/trajectory.hpp"

using namespace lml;

namespace {

double percentile(std::vector<double> v, double q) {
  if (v.empty()) {
    return 0.0;
  }
  std::sort(v.begin(), v.end());
  const auto idx = static_cast<std::size_t>(std::round(q * static_cast<double>(v.size() - 1)));
  return v[idx];
}

std::vector<StampedPose> stamped(const Drive& d, const std::vector<SE3>& poses) {
  std::vector<StampedPose> out;
  for (std::size_t i = 0; i < poses.size(); ++i) {
    out.push_back({d.stamps[i], poses[i]});
  }
  return out;
}

void usage() {
  std::cerr << "usage: lml_slam --drive DIR --out DIR [--oxts DIR --calib-imu FILE]\n"
               "  [--method point_to_plane|gicp] [--no-loops] [--max-frames N]\n"
               "  [--save-map FILE] [--keyframe-dist M] [--scan-to-scan]\n"
               "  [--stride N] [--drop a:b,c:d] [--keep-head S] [--cv-dt]\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    Args a(argc, argv);
    if (!a.has("drive") || !a.has("out")) {
      usage();
      return 2;
    }
    const std::string out_dir = a.required("out");
    std::filesystem::create_directories(out_dir);
    FrameSelection sel;
    sel.stride = a.integer("stride", 1);
    sel.drop = parse_windows(a.str("drop"));
    sel.keep_head_s = a.num("keep-head", 0.0);
    const Drive drive = load_drive(a.required("drive"), a.str("oxts"), a.str("calib-imu"),
                                   a.integer("max-frames", 0), sel);

    SlamParams p;
    p.odom.reg.method = method_from_string(a.str("method", "point_to_plane"));
    p.loop.reg.method = p.odom.reg.method;
    p.odom.keyframe_distance = a.num("keyframe-dist", p.odom.keyframe_distance);
    p.odom.scan_to_scan = a.has("scan-to-scan");
    p.odom.deskew = !a.has("no-deskew");
    p.odom.deskew_sign = a.num("deskew-sign", 1.0);
    p.odom.time_scaled_velocity = a.has("cv-dt");
    p.odom.coarse_to_fine_start = a.has("cv-dt");  // the "time-aware" baseline gets both
    p.enable_loop_closure = !a.has("no-loops");
    p.loop.sc_threshold = a.num("sc-threshold", p.loop.sc_threshold);
    p.loop.radius_search = a.num("radius-search", p.loop.radius_search);

    Slam slam(p);
    const auto t_start = std::chrono::steady_clock::now();
    double io_ms = 0.0;
    for (std::size_t i = 0; i < drive.frames.size(); ++i) {
      const auto t_io = std::chrono::steady_clock::now();
      const Cloud scan = to_cloud(read_velodyne_bin(drive.scan_path(i)), 0.0, 1e9);
      io_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_io)
                   .count();
      slam.process(static_cast<int>(i), drive.stamps[i], scan);
      if (i % 100 == 0) {
        std::cerr << drive.name << " frame " << i << "/" << drive.frames.size()
                  << " keyframes=" << slam.stats().keyframes
                  << " loops=" << slam.stats().loops_accepted << "\n";
      }
    }
    const double wall_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();

    write_tum(out_dir + "/odometry.tum", stamped(drive, slam.odometry_poses()));
    if (p.enable_loop_closure) {
      write_tum(out_dir + "/loop_closed.tum", stamped(drive, slam.optimized_poses()));
    }
    if (drive.has_ground_truth) {
      write_tum(out_dir + "/ground_truth.tum", stamped(drive, drive.ground_truth));
    }
    if (a.has("save-map")) {
      save_map(a.str("save-map"), slam.loop_detector().keyframes(), slam.keyframe_poses());
    }

    // Loops, checked against the OXTS ground truth.
    std::ofstream lc(out_dir + "/loops.csv");
    lc << "query_kf,match_kf,query_frame,match_frame,source,sc_distance,fitness,rmse,"
          "gt_distance_m,rel_err_trans_m,rel_err_rot_deg\n";
    int loops_true = 0;
    for (const auto& c : slam.loops()) {
      const auto& kfs = slam.loop_detector().keyframes();
      const auto fq = static_cast<std::size_t>(kfs[static_cast<std::size_t>(c.query)].frame_index);
      const auto fm = static_cast<std::size_t>(kfs[static_cast<std::size_t>(c.match)].frame_index);
      double gt_dist = -1.0;
      double et = -1.0;
      double er = -1.0;
      if (drive.has_ground_truth) {
        const SE3 rel_gt = drive.ground_truth[fm].inverse() * drive.ground_truth[fq];
        const SE3 e = rel_gt.inverse() * c.T_match_query;
        gt_dist = rel_gt.translation().norm();
        et = e.translation().norm();
        er = e.so3().log().norm() * 180.0 / M_PI;
        if (et < 1.0 && er < 3.0) {
          ++loops_true;
        }
      }
      lc << c.query << ',' << c.match << ',' << drive.frames[fq] << ',' << drive.frames[fm] << ','
         << c.source << ',' << c.sc_distance << ',' << c.fitness << ',' << c.rmse << ',' << gt_dist
         << ',' << et << ',' << er << '\n';
    }

    std::ofstream ft(out_dir + "/frame_times.csv");
    ft << "frame,odometry_ms\n";
    for (std::size_t i = 0; i < slam.stats().frame_ms.size(); ++i) {
      ft << drive.frames[i] << ',' << slam.stats().frame_ms[i] << '\n';
    }

    const auto& st = slam.stats();
    const double mean_ms = st.odom_ms_total / std::max(1, st.frames);
    std::ofstream js(out_dir + "/summary.json");
    js << std::fixed << std::setprecision(4);
    js << "{\n"
       << "  \"drive\": \"" << drive.name << "\",\n"
       << "  \"method\": \"" << to_string(p.odom.reg.method) << "\",\n"
       << "  \"scan_to_scan\": " << (p.odom.scan_to_scan ? "true" : "false") << ",\n"
       << "  \"deskew\": " << (p.odom.deskew ? "true" : "false") << ",\n"
       << "  \"time_scaled_velocity\": " << (p.odom.time_scaled_velocity ? "true" : "false")
       << ",\n"
       << "  \"coarse_to_fine_start\": " << (p.odom.coarse_to_fine_start ? "true" : "false")
       << ",\n"
       << "  \"stride\": " << sel.stride << ",\n"
       << "  \"drop_windows\": " << sel.drop.size() << ",\n"
       << "  \"loop_closure\": " << (p.enable_loop_closure ? "true" : "false") << ",\n"
       << "  \"frames\": " << st.frames << ",\n"
       << "  \"first_frame\": " << drive.frames.front() << ",\n"
       << "  \"last_frame\": " << drive.frames.back() << ",\n"
       << "  \"duration_s\": " << drive.stamps.back() << ",\n"
       << "  \"gt_path_length_m\": "
       << (drive.has_ground_truth ? path_length(drive.ground_truth) : -1.0) << ",\n"
       << "  \"keyframes\": " << st.keyframes << ",\n"
       << "  \"loops_accepted\": " << st.loops_accepted << ",\n"
       << "  \"loops_consistent_with_gt\": " << loops_true << ",\n"
       << "  \"pose_graph_optimizations\": " << st.optimizations << ",\n"
       << "  \"odometry_ms_mean\": " << mean_ms << ",\n"
       << "  \"odometry_ms_median\": " << percentile(st.frame_ms, 0.5) << ",\n"
       << "  \"odometry_ms_p95\": " << percentile(st.frame_ms, 0.95) << ",\n"
       << "  \"loop_detection_ms_total\": " << st.loop_ms_total << ",\n"
       << "  \"pose_graph_ms_total\": " << st.graph_ms_total << ",\n"
       << "  \"scan_io_ms_total\": " << io_ms << ",\n"
       << "  \"wall_time_s\": " << wall_s << ",\n"
       << "  \"omp_threads\": " << omp_get_max_threads() << "\n"
       << "}\n";
    std::cerr << "done: " << st.frames << " frames, " << st.keyframes << " keyframes, "
              << st.loops_accepted << " loops (" << loops_true << " consistent with GT), "
              << mean_ms << " ms/frame odometry\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
