// LiDAR-camera extrinsic mis-alignment experiment on KITTI raw drives.
// For windows of consecutive frames, inject known rotation / translation perturbations into
// the provided T_cam_velo, compute the neighbourhood statistic F and the refined extrinsic,
// and write one CSV row per trial. scripts/summarize_calib.py picks thresholds on the tuning
// drives and reports detection rates on the test drives.
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <omp.h>
#include <opencv2/imgcodecs.hpp>

#include "lml/calib_check.hpp"
#include "lml/cli.hpp"
#include "lml/kitti_io.hpp"

using namespace lml;

namespace {

std::vector<std::string> split(const std::string& s, char sep) {
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, sep)) {
    if (!item.empty()) out.push_back(item);
  }
  return out;
}

CalibFrame load_frame(const std::string& drive_dir, int frame) {
  const std::string stem = frame_stem(frame);
  const cv::Mat img =
      cv::imread(drive_dir + "/image_02/data/" + stem + ".png", cv::IMREAD_GRAYSCALE);
  if (img.empty()) {
    throw std::runtime_error("missing image for frame " + stem + " in " + drive_dir);
  }
  std::vector<uint8_t> gray(img.begin<uint8_t>(), img.end<uint8_t>());
  return make_calib_frame(
      gray, img.cols, img.rows,
      lidar_depth_edges(read_velodyne_bin(drive_dir + "/velodyne_points/data/" + stem + ".bin")));
}

Vec3 random_unit(std::mt19937& rng) {
  std::normal_distribution<double> n(0.0, 1.0);
  Vec3 v(n(rng), n(rng), n(rng));
  return v.normalized();
}

}  // namespace

int main(int argc, char** argv) {
  try {
    Args a(argc, argv);
    if (!a.has("drives") || !a.has("calib-dir") || !a.has("out")) {
      std::cerr << "usage: lml_calib_check --drives D1,D2,... --calib-dir DIR --out FILE.csv\n"
                   "  [--window N] [--window-stride N] [--trials N] [--seed S]\n";
      return 2;
    }
    const std::string calib_dir = a.required("calib-dir");
    const CameraCalib cam = read_camera_calib(calib_dir + "/calib_cam_to_cam.txt", 2);
    const SE3 T_true = read_rigid_calib(calib_dir + "/calib_velo_to_cam.txt");
    const int window = a.integer("window", 10);
    const int stride = a.integer("window-stride", 30);
    const int trials = a.integer("trials", 2);
    std::mt19937 rng(static_cast<unsigned>(a.integer("seed", 2026)));
    CalibCheckParams params;
    params.refine_translation = a.has("refine-translation");

    struct Level {
      const char* kind;
      double magnitude;  // deg for rotation, m for translation
    };
    const std::vector<Level> levels = {{"none", 0.0},        {"rotation", 0.5},
                                       {"rotation", 1.0},    {"rotation", 2.0},
                                       {"translation", 0.05}, {"translation", 0.10},
                                       {"translation", 0.20}};

    std::ofstream csv(a.required("out"));
    csv << "drive,window_start,frames,edge_points,kind,magnitude,trial,inj_rot_deg,inj_trans_m,"
           "score_true,score_perturbed,F_perturbed,F_true,est_corr_rot_deg,est_corr_trans_m,"
           "residual_rot_deg,residual_trans_m,refine_evals,ms\n";
    for (const std::string& drive_dir : split(a.required("drives"), ',')) {
      const std::string name = std::filesystem::path(drive_dir).filename().string();
      const std::vector<int> frames = list_frames(drive_dir + "/velodyne_points/data");
      for (std::size_t w0 = 0; w0 + static_cast<std::size_t>(window) <= frames.size();
           w0 += static_cast<std::size_t>(stride)) {
        std::vector<CalibFrame> win;
        std::size_t npts = 0;
        for (int k = 0; k < window; ++k) {
          win.push_back(load_frame(drive_dir, frames[w0 + static_cast<std::size_t>(k)]));
          npts += win.back().points.size();
        }
        const double s_true = alignment_score(win, cam, T_true);
        const double F_true = fraction_worse_neighbours(win, cam, T_true, params);
        for (const Level& lv : levels) {
          for (int t = 0; t < (lv.magnitude == 0.0 ? 1 : trials); ++t) {
            const auto t0 = std::chrono::steady_clock::now();
            Vec6 d = Vec6::Zero();
            if (std::string(lv.kind) == "rotation") {
              d.tail<3>() = random_unit(rng) * lv.magnitude * M_PI / 180.0;
            } else if (std::string(lv.kind) == "translation") {
              d.head<3>() = random_unit(rng) * lv.magnitude;
            }
            const SE3 T_bad = SE3::exp(d) * T_true;
            const double s_bad = alignment_score(win, cam, T_bad);
            const double F_bad =
                lv.magnitude == 0.0 ? F_true : fraction_worse_neighbours(win, cam, T_bad, params);
            int evals = 0;
            const SE3 T_ref = refine_extrinsic(win, cam, T_bad, params, &evals);
            const SE3 corr = T_ref * T_bad.inverse();
            const SE3 resid = T_ref * T_true.inverse();
            const double ms = std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - t0)
                                  .count();
            csv << name << ',' << frames[w0] << ',' << window << ',' << npts << ',' << lv.kind
                << ',' << lv.magnitude << ',' << t << ','
                << d.tail<3>().norm() * 180.0 / M_PI << ',' << d.head<3>().norm() << ','
                << s_true << ',' << s_bad << ',' << F_bad << ',' << F_true << ','
                << corr.so3().log().norm() * 180.0 / M_PI << ',' << corr.translation().norm()
                << ',' << resid.so3().log().norm() * 180.0 / M_PI << ','
                << resid.translation().norm() << ',' << evals << ',' << ms << '\n';
          }
        }
        std::cerr << name << " window " << frames[w0] << ": F_true=" << F_true
                  << " edge points/frame=" << npts / static_cast<std::size_t>(window) << "\n";
      }
    }
    std::cerr << "threads: " << omp_get_max_threads() << "\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
