// Tightly coupled LiDAR-inertial odometry on one KITTI raw drive (offline): IMU preintegration
// and raw point-to-plane residuals in one iSAM2 smoother, IMU deskewing, gravity / velocity
// initialisation. Writes the causal and the smoothed trajectories (TUM), per-scan logs and a
// summary.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include <omp.h>

#include "lml/cli.hpp"
#include "lml/imu.hpp"
#include "lml/kitti_io.hpp"
#include "lml/tight_lio.hpp"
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

std::string vec_json(const Vec3& v) {
  char buf[128];
  std::snprintf(buf, sizeof(buf), "[%.6g, %.6g, %.6g]", v.x(), v.y(), v.z());
  return buf;
}

void usage() {
  std::cerr << "usage: lml_tlio --drive DIR --oxts DIR --calib-imu FILE --imu100 FILE\n"
               "  --imu100-timestamps FILE --out DIR [--time-offset-ms X] [--stride N]\n"
               "  [--drop a:b,c:d] [--keep-head S] [--deskew imu|cv|none] [--acc-noise X] "
               "[--gyro-noise X]\n"
               "  [--acc-bias-rw X] [--gyro-bias-rw X] [--lidar-sigma X] [--init-scans N]\n"
               "  [--max-iterations N] [--max-frames N]\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Args a(argc, argv);
    if (!a.has("drive") || !a.has("out")) {
      usage();
      return 2;
    }
    const std::string out = a.required("out");
    std::filesystem::create_directories(out);
    FrameSelection sel;
    sel.stride = a.integer("stride", 1);
    sel.drop = parse_windows(a.str("drop"));
    sel.keep_head_s = a.num("keep-head", 0.0);
    const Drive drive = load_drive(a.required("drive"), a.required("oxts"), a.required("calib-imu"),
                                   a.integer("max-frames", 0), sel);
    const SE3 T_velo_imu = read_rigid_calib(a.required("calib-imu"));
    for (double x : drive.stamps_abs) {
      if (!std::isfinite(x)) {
        throw std::runtime_error("missing LiDAR timestamps");
      }
    }
    auto imu = read_oxts_imu_concat(a.required("imu100"), a.required("imu100-timestamps"));

    TightLioParams p;
    p.time_offset = a.num("time-offset-ms", 0.0) * 1e-3;
    p.deskew = deskew_mode_from_string(a.str("deskew", "imu"));
    p.acc_noise = a.num("acc-noise", p.acc_noise);
    p.gyro_noise = a.num("gyro-noise", p.gyro_noise);
    p.acc_bias_rw = a.num("acc-bias-rw", p.acc_bias_rw);
    p.gyro_bias_rw = a.num("gyro-bias-rw", p.gyro_bias_rw);
    p.lidar_sigma = a.num("lidar-sigma", p.lidar_sigma);
    p.init_scans = a.integer("init-scans", p.init_scans);
    p.max_iterations = a.integer("max-iterations", p.max_iterations);

    TightLio lio(p, std::move(imu), T_velo_imu);
    std::vector<TightLioFrame> frames;
    const auto t_start = std::chrono::steady_clock::now();
    double io_ms = 0.0;
    for (std::size_t i = 0; i < drive.frames.size(); ++i) {
      const auto t_io = std::chrono::steady_clock::now();
      const Cloud scan = to_cloud(read_velodyne_bin(drive.scan_path(i)), 0.0, 1e9);
      io_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_io)
                   .count();
      for (auto& f : lio.process(scan, drive.stamps_abs[i])) {
        frames.push_back(f);
      }
      if (i % 100 == 0) {
        std::cerr << drive.name << " scan " << i << "/" << drive.frames.size() << "\n";
      }
    }
    for (auto& f : lio.finish()) {
      frames.push_back(f);
    }
    const double wall_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    if (frames.size() != drive.frames.size()) {
      throw std::runtime_error("estimator returned a different number of frames");
    }

    std::vector<StampedPose> causal;
    std::vector<StampedPose> smoothed;
    std::vector<StampedPose> gt;
    const auto sm = lio.smoothed_poses();
    for (std::size_t i = 0; i < frames.size(); ++i) {
      causal.push_back({drive.stamps[i], frames[i].pose_velo});
      smoothed.push_back({drive.stamps[i], sm[i]});
      gt.push_back({drive.stamps[i], drive.ground_truth[i]});
    }
    write_tum(out + "/tight_causal.tum", causal);
    write_tum(out + "/tight_smoothed.tum", smoothed);
    write_tum(out + "/ground_truth.tum", gt);

    const auto sb = lio.smoothed_biases();
    std::ofstream fc(out + "/frames.csv");
    fc << "frame,t,gap_s,ms,iterations,correspondences,keyframe,vx,vy,vz,bgx,bgy,bgz,bax,bay,baz,"
          "s_bgx,s_bgy,s_bgz,s_bax,s_bay,s_baz\n";
    std::vector<double> ms;
    int lidar_skipped = 0;
    double iters = 0.0;
    for (std::size_t i = 0; i < frames.size(); ++i) {
      const auto& f = frames[i];
      ms.push_back(f.ms);
      iters += f.iterations;
      lidar_skipped += (i > 0 && f.correspondences == 0) ? 1 : 0;
      char buf[640];
      std::snprintf(buf, sizeof(buf),
                    "%d,%.4f,%.4f,%.3f,%d,%d,%d,%.5f,%.5f,%.5f,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,"
                    "%.6g,%.6g,%.6g,%.6g,%.6g,%.6g\n",
                    drive.frames[i], drive.stamps[i], f.prior_gap_s, f.ms, f.iterations,
                    f.correspondences, f.keyframe ? 1 : 0, f.velocity_nav.x(), f.velocity_nav.y(),
                    f.velocity_nav.z(), f.gyro_bias.x(), f.gyro_bias.y(), f.gyro_bias.z(),
                    f.acc_bias.x(), f.acc_bias.y(), f.acc_bias.z(), sb[i].first.x(),
                    sb[i].first.y(), sb[i].first.z(), sb[i].second.x(), sb[i].second.y(),
                    sb[i].second.z());
      fc << buf;
    }

    double ms_mean = 0.0;
    for (double x : ms) {
      ms_mean += x / static_cast<double>(ms.size());
    }
    const InertialInit& init = lio.inertial_initialisation();
    // Roll and pitch of the gravity alignment (R = Rz Ry Rx), next to the OXTS INS attitude of
    // the first scan. The OXTS values are for validation only; the estimator never reads them.
    const Mat3 Rn = init.R_nav_imu0.matrix();
    const double roll0 = std::atan2(Rn(2, 1), Rn(2, 2)) * 180.0 / M_PI;
    const double pitch0 = -std::asin(std::clamp(Rn(2, 0), -1.0, 1.0)) * 180.0 / M_PI;
    const OxtsPacket ox0 =
        read_oxts_file(a.required("oxts") + "/data/" + frame_stem(drive.frames.front()) + ".txt");
    std::ofstream js(out + "/summary.json");
    js << std::setprecision(6);
    js << "{\n"
       << "  \"drive\": \"" << drive.name << "\",\n"
       << "  \"scans\": " << frames.size() << ",\n"
       << "  \"stride\": " << sel.stride << ",\n"
       << "  \"drop_windows\": " << sel.drop.size() << ",\n"
       << "  \"deskew\": \"" << to_string(p.deskew) << "\",\n"
       << "  \"time_offset_ms\": " << p.time_offset * 1e3 << ",\n"
       << "  \"params\": {\"acc_noise\": " << p.acc_noise << ", \"gyro_noise\": " << p.gyro_noise
       << ", \"acc_bias_rw\": " << p.acc_bias_rw << ", \"gyro_bias_rw\": " << p.gyro_bias_rw
       << ", \"lidar_sigma\": " << p.lidar_sigma << ", \"init_scans\": " << p.init_scans
       << ", \"max_iterations\": " << p.max_iterations << "},\n"
       << "  \"init\": {\"ok\": " << (init.ok ? "true" : "false")
       << ", \"gravity_imu0\": " << vec_json(init.gravity_imu0)
       << ", \"gravity_norm_free\": " << init.gravity_norm_free
       << ", \"tilt_from_free_deg\": " << init.tilt_from_free_deg
       << ", \"residual_rms\": " << init.residual_rms << ", \"roll_pitch_deg\": [" << roll0 << ", "
       << pitch0 << "]" << ", \"oxts_roll_pitch_deg\": [" << ox0.roll * 180.0 / M_PI << ", "
       << ox0.pitch * 180.0 / M_PI << "]" << ", \"v0_imu0\": "
       << vec_json(init.velocities_imu0.empty() ? Vec3::Zero() : init.velocities_imu0.front())
       << "},\n"
       << "  \"final_gyro_bias_smoothed\": " << vec_json(sb.back().first) << ",\n"
       << "  \"final_acc_bias_smoothed\": " << vec_json(sb.back().second) << ",\n"
       << "  \"scans_without_lidar_factor\": " << lidar_skipped << ",\n"
       << "  \"mean_iterations\": " << iters / static_cast<double>(frames.size()) << ",\n"
       << "  \"ms_mean\": " << ms_mean << ",\n"
       << "  \"ms_median\": " << percentile(ms, 0.5) << ",\n"
       << "  \"ms_p95\": " << percentile(ms, 0.95) << ",\n"
       << "  \"ms_max\": " << percentile(ms, 1.0) << ",\n"
       << "  \"scan_io_ms_total\": " << io_ms << ",\n"
       << "  \"wall_time_s\": " << wall_s << ",\n"
       << "  \"gt_path_length_m\": " << path_length(drive.ground_truth) << ",\n"
       << "  \"omp_threads\": " << omp_get_max_threads() << "\n"
       << "}\n";
    std::cerr << "done: " << frames.size() << " scans, median " << percentile(ms, 0.5)
              << " ms/scan, " << lidar_skipped << " scans without LiDAR factor\n";
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
