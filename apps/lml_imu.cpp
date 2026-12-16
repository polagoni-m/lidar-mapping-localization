// LiDAR-IMU experiments on one KITTI raw drive, given a LiDAR odometry trajectory:
//   1. LiDAR-inertial smoothing (GTSAM CombinedImuFactor) with 100 Hz and 10 Hz OXTS,
//      a LiDAR-factors-only baseline and IMU-only dead reckoning (written as TUM files);
//   2. LiDAR-IMU rotation / translation hand-eye calibration vs calib_imu_to_velo, with
//      injected extrinsic perturbations;
//   3. LiDAR-IMU time offset estimation with injected clock offsets.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "lml/cli.hpp"
#include "lml/imu.hpp"
#include "lml/imu_calib.hpp"
#include "lml/kitti_io.hpp"
#include "lml/lio.hpp"
#include "lml/trajectory.hpp"

namespace fs = std::filesystem;
using namespace lml;

namespace {

constexpr double kDeg = M_PI / 180.0;

void write_traj(const std::string& path, const std::vector<double>& t, const std::vector<SE3>& T) {
  std::vector<StampedPose> out;
  for (std::size_t i = 0; i < T.size(); ++i) {
    out.push_back({t[i], T[i]});
  }
  write_tum(path, out);
}

double angle_deg(const SO3& a, const SO3& b) { return (a.inverse() * b).log().norm() / kDeg; }

std::string vec_json(const Vec3& v) {
  char buf[128];
  std::snprintf(buf, sizeof(buf), "[%.6f, %.6f, %.6f]", v.x(), v.y(), v.z());
  return buf;
}

/// Hand-eye motion pairs over windows of `win` scans (stride `stride`), keeping windows whose
/// LiDAR rotation exceeds min_deg. A from LiDAR odometry; B rotation from the integrated gyro
/// (100 Hz), B translation from OXTS INS pose increments (the only IMU-frame translation
/// available without a velocity estimate).
std::vector<MotionPair> make_pairs(const std::vector<SE3>& odom, const std::vector<double>& t,
                                   const std::vector<SE3>& T_w_imu,
                                   const std::vector<ImuSample>& imu, double tau, int win,
                                   int stride, double min_deg, const SO3& R_perturb) {
  std::vector<MotionPair> pairs;
  for (std::size_t i = 0; i + win < odom.size(); i += stride) {
    const std::size_t j = i + win;
    const SE3 A = odom[i].inverse() * odom[j];
    if (A.so3().log().norm() < min_deg * kDeg || t[j] - t[i] > 2.0 * win * 0.11) {
      continue;
    }
    const SO3 Rg = integrate_gyro(imu, t[i] + tau, t[j] + tau);
    const SE3 ins = T_w_imu[i].inverse() * T_w_imu[j];
    // An IMU mounted with the extra rotation R_perturb measures B' = D^-1 B D.
    const SE3 D(R_perturb, Vec3::Zero());
    pairs.push_back({A, D.inverse() * SE3(Rg, ins.translation()) * D});
  }
  return pairs;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Args args(argc, argv);
    const std::string out = args.required("out");
    fs::create_directories(out);
    FrameSelection sel;
    sel.stride = args.integer("stride", 1);
    sel.drop = parse_windows(args.str("drop"));
    sel.keep_head_s = args.num("keep-head", 0.0);
    const Drive drive = load_drive(args.required("drive"), args.required("oxts"),
                                   args.required("calib-imu"), 0, sel);
    // --lio-only: skip the calibration experiments and run only the smoothing variants, with the
    // time offset given by --time-offset-ms (stress tests reuse the full-rate estimate).
    const bool lio_only = args.has("lio-only");
    const SE3 T_velo_imu = read_rigid_calib(args.required("calib-imu"));
    const auto odom_st = read_tum(args.required("odometry"));
    if (odom_st.size() != drive.frames.size()) {
      throw std::runtime_error("odometry and drive frame counts differ");
    }
    std::vector<SE3> odom;
    std::vector<double> t_rel;
    for (const auto& s : odom_st) {
      odom.push_back(s.T);
      t_rel.push_back(s.t);
    }
    const std::vector<double>& t_abs = drive.stamps_abs;
    for (double x : t_abs) {
      if (!std::isfinite(x)) {
        throw std::runtime_error("missing LiDAR timestamps");
      }
    }
    const auto imu100 =
        read_oxts_imu_concat(args.required("imu100"), args.required("imu100-timestamps"));
    const auto imu10 = read_oxts_imu_dir(args.required("oxts"));
    // OXTS poses of the frames on disk (IMU frame) for the INS translation increments.
    std::vector<OxtsPacket> packets;
    for (int f : drive.frames) {
      packets.push_back(read_oxts_file(args.required("oxts") + "/data/" + frame_stem(f) + ".txt"));
    }
    const std::vector<SE3> T_w_imu = oxts_to_imu_poses(packets);
    const SO3 R_nav_imu0(Eigen::AngleAxisd(packets[0].pitch, Vec3::UnitY()) *
                         Eigen::AngleAxisd(packets[0].roll, Vec3::UnitX()));
    std::printf("%s: %zu scans, %zu IMU samples at 100 Hz, %zu at 10 Hz\n", drive.name.c_str(),
                odom.size(), imu100.size(), imu10.size());

    // ---- 1. time offset (frame independent: uses rotation angles only) ----
    std::vector<SO3> lidar_R;
    for (const SE3& T : odom) {
      lidar_R.push_back(T.so3());
    }
    TimeOffsetResult tau100;
    TimeOffsetResult tau10;
    if (args.has("time-offset-ms")) {
      tau100.tau = args.num("time-offset-ms", 0.0) * 1e-3;
    } else {
      tau100 = estimate_time_offset(t_abs, lidar_R, imu100);
    }
    if (!lio_only) {
      tau10 = estimate_time_offset(t_abs, lidar_R, imu10);
    }
    if (!lio_only) {
      std::ofstream f(out + "/time_offset.csv");
      f << "imu,injected_ms,estimated_ms,error_ms,cost,cost_at_zero,intervals\n";
      auto row = [&](const char* name, double inj, const TimeOffsetResult& r, double base) {
        char buf[256];
        std::snprintf(buf, sizeof(buf), "%s,%.1f,%.2f,%.2f,%.5f,%.5f,%d\n", name, inj * 1e3,
                      r.tau * 1e3, (r.tau - base - inj) * 1e3, r.cost, r.cost_at_zero, r.intervals);
        f << buf;
      };
      row("100hz", 0.0, tau100, 0.0);
      row("10hz", 0.0, tau10, 0.0);
      for (double inj : {-0.097, -0.053, -0.021, 0.023, 0.047, 0.099}) {
        // LiDAR stamps shifted by -inj: the IMU now appears to run inj seconds ahead.
        std::vector<double> ts = t_abs;
        for (double& x : ts) {
          x -= inj;
        }
        row("100hz", inj, estimate_time_offset(ts, lidar_R, imu100), tau100.tau);
        row("10hz", inj, estimate_time_offset(ts, lidar_R, imu10), tau10.tau);
      }
    }
    std::printf("time offset: %.1f ms (100 Hz), %.1f ms (10 Hz)\n", tau100.tau * 1e3,
                tau10.tau * 1e3);

    // ---- 2. hand-eye calibration ----
    const int win = args.integer("handeye-window", 10);
    const double min_deg = args.num("handeye-min-deg", 2.0);
    const auto base_pairs =
        lio_only ? std::vector<MotionPair>()
                 : make_pairs(odom, t_abs, T_w_imu, imu100, tau100.tau, win, 1, min_deg, SO3());
    if (!lio_only) {
      std::ofstream f(out + "/handeye.csv");
      f << "trial,injected_deg,pairs,rot_err_deg,rot_err_vs_kitti_deg,roll_err_deg,pitch_err_deg,"
           "yaw_err_deg,rot_sv0,rot_sv1,rot_sv2,rot_residual_rms_deg,t_err_xy_m,t_err_z_m,"
           "trans_sv_min_over_max,weak_dir_z\n";
      std::mt19937 rng(2026);
      std::normal_distribution<double> nd(0.0, 1.0);
      int trial = 0;
      for (double inj : {0.0, 1.0, 2.0, 5.0}) {
        const int reps = inj == 0.0 ? 1 : 10;
        for (int r = 0; r < reps; ++r, ++trial) {
          Vec3 axis(nd(rng), nd(rng), nd(rng));
          axis.normalize();
          const SO3 D = SO3::exp(axis * inj * kDeg);
          const auto pairs =
              inj == 0.0 ? base_pairs
                         : make_pairs(odom, t_abs, T_w_imu, imu100, tau100.tau, win, 1, min_deg, D);
          if (pairs.size() < 3) {
            continue;
          }
          const HandEyeResult he = solve_hand_eye(pairs);
          // Truth for this trial: X' = X D.
          const SE3 X_true = T_velo_imu * SE3(D, Vec3::Zero());
          const SO3 Rerr = X_true.so3().inverse() * he.R;
          // Per-axis error in the IMU frame (x forward, y left, z up).
          const Vec3 e = Rerr.log() / kDeg;
          const Vec3 te = he.t - X_true.translation();
          // Error along the observable plane (orthogonal to the weak direction) and along it.
          const Vec3 w = he.trans_weak_direction;
          char buf[512];
          std::snprintf(buf, sizeof(buf),
                        "%d,%.1f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.5f,"
                        "%.4f\n",
                        trial, inj, he.pairs, angle_deg(X_true.so3(), he.R),
                        angle_deg(T_velo_imu.so3(), he.R), e.x(), e.y(), e.z(),
                        he.rot_singular_values(0), he.rot_singular_values(1),
                        he.rot_singular_values(2), he.rot_residual_rms_deg,
                        (te - te.dot(w) * w).norm(), std::abs(te.dot(w)),
                        he.trans_singular_values.minCoeff() / he.trans_singular_values.maxCoeff(),
                        std::abs((T_velo_imu.so3() * Vec3::UnitZ()).dot(w)));
          f << buf;
          if (inj == 0.0) {
            std::printf("hand-eye: %d pairs, rotation %.3f deg from calib_imu_to_velo, t = %s\n",
                        he.pairs, angle_deg(T_velo_imu.so3(), he.R), vec_json(he.t).c_str());
            std::ofstream j(out + "/handeye.json");
            j << "{\n  \"pairs\": " << he.pairs << ",\n  \"window_scans\": " << win
              << ",\n  \"min_rotation_deg\": " << min_deg
              << ",\n  \"rot_err_vs_kitti_deg\": " << angle_deg(T_velo_imu.so3(), he.R)
              << ",\n  \"rot_err_axes_deg\": " << vec_json(e)
              << ",\n  \"rot_singular_values\": " << vec_json(he.rot_singular_values)
              << ",\n  \"rot_residual_rms_deg\": " << he.rot_residual_rms_deg
              << ",\n  \"t_est\": " << vec_json(he.t)
              << ",\n  \"t_kitti\": " << vec_json(T_velo_imu.translation())
              << ",\n  \"trans_singular_values\": " << vec_json(he.trans_singular_values)
              << ",\n  \"trans_weak_direction\": " << vec_json(he.trans_weak_direction) << "\n}\n";
          }
        }
      }
    }

    // ---- 3. LiDAR-inertial smoothing ----
    LioParams p;
    p.time_offset = tau100.tau;
    const LioResult lio100 =
        lidar_inertial_smoothing(odom, t_abs, imu100, T_velo_imu, R_nav_imu0, p);
    LioParams p10 = p;
    p10.time_offset = 0.0;  // 10 Hz packets are the *_sync OXTS, already matched to the scans
    const LioResult lio10 =
        lidar_inertial_smoothing(odom, t_abs, imu10, T_velo_imu, R_nav_imu0, p10);
    LioParams pl = p;
    pl.use_imu = false;
    const LioResult lidar_only =
        lidar_inertial_smoothing(odom, t_abs, imu100, T_velo_imu, R_nav_imu0, pl);
    const auto dr =
        imu_dead_reckoning(odom, t_abs, imu100, T_velo_imu, R_nav_imu0, p.gravity, tau100.tau);
    write_traj(out + "/lio_imu100.tum", t_rel, lio100.lidar_poses);
    write_traj(out + "/lio_imu10.tum", t_rel, lio10.lidar_poses);
    write_traj(out + "/lio_lidar_only.tum", t_rel, lidar_only.lidar_poses);
    write_traj(out + "/imu_dead_reckoning.tum", t_rel, dr);
    write_traj(out + "/odometry.tum", t_rel, odom);
    if (drive.has_ground_truth) {
      write_traj(out + "/ground_truth.tum", t_rel, drive.ground_truth);
    }
    std::ofstream j(out + "/lio.json");
    auto lio_json = [&](const char* name, const LioResult& r, bool last) {
      j << "  \"" << name << "\": {\"imu_factors\": " << r.imu_factors
        << ", \"initial_error\": " << r.initial_error << ", \"final_error\": " << r.final_error
        << ", \"gyro_bias\": " << vec_json(r.gyro_bias)
        << ", \"acc_bias\": " << vec_json(r.acc_bias) << ", \"ms\": " << r.ms << "}"
        << (last ? "\n" : ",\n");
    };
    j << "{\n  \"drive\": \"" << drive.name << "\",\n  \"scans\": " << odom.size()
      << ",\n  \"imu100_samples\": " << imu100.size() << ",\n  \"imu10_samples\": " << imu10.size()
      << ",\n  \"time_offset_ms\": " << tau100.tau * 1e3 << ",\n";
    lio_json("imu100", lio100, false);
    lio_json("imu10", lio10, false);
    lio_json("lidar_only", lidar_only, true);
    j << "}\n";
    std::printf("LIO: %d IMU factors, %.0f ms (100 Hz); %d factors, %.0f ms (10 Hz)\n",
                lio100.imu_factors, lio100.ms, lio10.imu_factors, lio10.ms);
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
