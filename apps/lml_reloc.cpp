// Global relocalization benchmark: localize scans with no initial pose in a map saved by
// lml_slam --save-map, and score them against OXTS ground truth.
//
// Query sets
//   heldout : frames of the mapped segment that were not keyframes (not in the map)
//   revisit : frames after the mapped segment that come back within --revisit-radius of it
//   negative: frames of other drives (different streets), which must be rejected
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <omp.h>

#include "lml/cli.hpp"
#include "lml/kitti_io.hpp"
#include "lml/map_io.hpp"
#include "lml/relocalization.hpp"
#include "lml/trajectory.hpp"

using namespace lml;

namespace {

struct Tally {
  int n = 0;
  int accepted = 0;
  int success = 0;
  int wrong = 0;
  std::vector<double> err_t;
  std::vector<double> err_r;
  std::vector<double> ms;
};

double median(std::vector<double> v) {
  if (v.empty()) {
    return -1.0;
  }
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}

double pct(std::vector<double> v, double q) {
  if (v.empty()) {
    return -1.0;
  }
  std::sort(v.begin(), v.end());
  return v[static_cast<std::size_t>(std::round(q * static_cast<double>(v.size() - 1)))];
}

std::vector<std::string> split(const std::string& s, char sep) {
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, sep)) {
    if (!item.empty()) {
      out.push_back(item);
    }
  }
  return out;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    Args a(argc, argv);
    if (!a.has("map") || !a.has("drive") || !a.has("out")) {
      std::cerr << "usage: lml_reloc --map FILE --drive DIR --oxts DIR --calib-imu FILE --out DIR\n"
                   "  [--revisit-radius M] [--revisit-min-gap S] [--negatives DIR1,DIR2] "
                   "[--negative-stride N]\n"
                   "  [--success-trans M] [--success-rot DEG] [--method point_to_plane|gicp]\n";
      return 2;
    }
    const std::string out_dir = a.required("out");
    std::filesystem::create_directories(out_dir);
    const Drive drive =
        load_drive(a.required("drive"), a.required("oxts"), a.required("calib-imu"));
    RelocParams rp;
    rp.reg.method = method_from_string(a.str("method", "point_to_plane"));
    rp.verify_top = a.integer("verify-top", rp.verify_top);
    rp.ring_key_candidates = a.integer("ring-key-candidates", rp.ring_key_candidates);
    const bool skip_heldout = a.has("skip-heldout");
    const double succ_t = a.num("success-trans", 0.5);
    const double succ_r = a.num("success-rot", 2.0);
    const double revisit_radius = a.num("revisit-radius", 10.0);

    Relocalizer reloc(load_map(a.required("map")), rp);
    const auto& map = reloc.map();
    std::set<int> in_map;
    int last_map_frame = 0;
    for (const auto& kf : map) {
      in_map.insert(kf.frame_index);
      last_map_frame = std::max(last_map_frame, kf.frame_index);
    }

    // Expected pose of drive frame i in the map frame, through the map keyframe closest in GT.
    // Only map keyframes at least `max_stamp` old are considered (revisits must come back later,
    // not just continue past the end of the map).
    auto expected = [&](std::size_t i, double max_stamp, double* gt_dist) {
      std::size_t best = 0;
      double bd = std::numeric_limits<double>::infinity();
      for (std::size_t k = 0; k < map.size(); ++k) {
        if (map[k].stamp > max_stamp) {
          continue;
        }
        const auto f = static_cast<std::size_t>(map[k].frame_index);
        const double d =
            (drive.ground_truth[f].translation() - drive.ground_truth[i].translation()).norm();
        if (d < bd) {
          bd = d;
          best = k;
        }
      }
      *gt_dist = bd;
      const auto fk = static_cast<std::size_t>(map[best].frame_index);
      return map[best].pose * drive.ground_truth[fk].inverse() * drive.ground_truth[i];
    };

    std::ofstream csv(out_dir + "/queries.csv");
    csv << "set,drive,frame,accepted,success,gt_dist_to_map_m,match_kf,sc_distance,fitness,rmse,"
           "err_trans_m,err_rot_deg,verified,ms\n";
    std::map<std::string, Tally> tallies;

    auto run_query = [&](const std::string& set, const std::string& dname, int frame,
                         const Cloud& scan, bool has_truth, const SE3& T_exp, double gt_dist) {
      const RelocResult r = reloc.localize(scan);
      double et = -1.0;
      double er = -1.0;
      bool success = false;
      if (has_truth) {
        const SE3 e = T_exp.inverse() * r.T_map_query;
        et = e.translation().norm();
        er = e.so3().log().norm() * 180.0 / M_PI;
        success = r.accepted && et < succ_t && er < succ_r;
      }
      Tally& t = tallies[set];
      t.n++;
      t.accepted += r.accepted ? 1 : 0;
      t.success += success ? 1 : 0;
      t.wrong += (r.accepted && !success) ? 1 : 0;
      t.ms.push_back(r.ms);
      if (success) {
        t.err_t.push_back(et);
        t.err_r.push_back(er);
      }
      csv << set << ',' << dname << ',' << frame << ',' << r.accepted << ',' << success << ','
          << gt_dist << ',' << r.match << ',' << r.sc_distance << ',' << r.fitness << ',' << r.rmse
          << ',' << et << ',' << er << ',' << r.verified << ',' << r.ms << '\n';
    };

    for (std::size_t i = 0; i < drive.frames.size(); ++i) {
      const int fi = static_cast<int>(i);
      std::string set;
      double gt_dist = 0.0;
      SE3 T_exp;
      if (fi <= last_map_frame) {
        if (in_map.count(fi) != 0) {
          continue;  // this scan is part of the map
        }
        set = "heldout";
        if (skip_heldout) {
          continue;
        }
      } else {
        set = "revisit";
      }
      const double max_stamp =
          set == "revisit" ? drive.stamps[i] - a.num("revisit-min-gap", 60.0) : 1e18;
      T_exp = expected(i, max_stamp, &gt_dist);
      if (set == "revisit" && gt_dist > revisit_radius) {
        continue;  // not in the mapped area
      }
      const Cloud scan = to_cloud(read_velodyne_bin(drive.scan_path(i)), 0.0, 1e9);
      run_query(set, drive.name, drive.frames[i], scan, true, T_exp, gt_dist);
      if (tallies[set].n % 50 == 0) {
        std::cerr << set << " " << tallies[set].n << " queries, " << tallies[set].success
                  << " successes\n";
      }
    }

    const int neg_stride = a.integer("negative-stride", 5);
    for (const std::string& nd : split(a.str("negatives"), ',')) {
      const Drive other = load_drive(nd, "", "");
      for (std::size_t i = 0; i < other.frames.size(); i += static_cast<std::size_t>(neg_stride)) {
        const Cloud scan = to_cloud(read_velodyne_bin(other.scan_path(i)), 0.0, 1e9);
        run_query("negative", other.name, other.frames[i], scan, false, SE3(), -1.0);
      }
    }

    std::ofstream js(out_dir + "/summary.json");
    js << std::fixed << std::setprecision(4) << "{\n"
       << "  \"map_keyframes\": " << map.size() << ",\n"
       << "  \"map_last_frame_position\": " << last_map_frame << ",\n"
       << "  \"method\": \"" << to_string(rp.reg.method) << "\",\n"
       << "  \"verify_top\": " << rp.verify_top << ",\n"
       << "  \"ring_key_candidates\": " << rp.ring_key_candidates << ",\n"
       << "  \"success_trans_m\": " << succ_t << ",\n"
       << "  \"success_rot_deg\": " << succ_r << ",\n"
       << "  \"omp_threads\": " << omp_get_max_threads() << ",\n"
       << "  \"sets\": {\n";
    std::size_t k = 0;
    for (const auto& [name, t] : tallies) {
      js << "    \"" << name << "\": {\"queries\": " << t.n << ", \"accepted\": " << t.accepted
         << ", \"success\": " << t.success << ", \"wrong_accepts\": " << t.wrong
         << ", \"success_rate\": " << (t.n ? static_cast<double>(t.success) / t.n : 0.0)
         << ", \"accept_rate\": " << (t.n ? static_cast<double>(t.accepted) / t.n : 0.0)
         << ", \"median_err_trans_m\": " << median(t.err_t)
         << ", \"median_err_rot_deg\": " << median(t.err_r) << ", \"median_ms\": " << median(t.ms)
         << ", \"p95_ms\": " << pct(t.ms, 0.95) << "}" << (++k < tallies.size() ? "," : "") << "\n";
      std::cerr << name << ": " << t.success << "/" << t.n << " success, " << t.accepted
                << " accepted, " << t.wrong << " wrong accepts\n";
    }
    js << "  }\n}\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
