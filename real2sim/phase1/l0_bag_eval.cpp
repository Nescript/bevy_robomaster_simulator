#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <list>
#include <map>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tools/trajectory.hpp"

namespace
{
constexpr double PI = 3.14159265358979323846;
constexpr std::array<double, 4> HORIZONS{0.05, 0.10, 0.14, 0.20};
constexpr double FUTURE_TOLERANCE_S = 0.025;
constexpr double SPHERE_RADIUS_M = 0.017;
constexpr double SHOT_COOLDOWN_S = 0.040;
constexpr double BULLET_SPEED_MPS = 23.0;

struct ArmorObservation
{
  auto_aim::Color color{auto_aim::Color::extinguish};
  auto_aim::ArmorName name{auto_aim::ArmorName::not_armor};
  auto_aim::ArmorType type{auto_aim::ArmorType::small};
  auto_aim::ArmorPriority priority{auto_aim::ArmorPriority::fifth};
  double confidence{0.0};
  std::vector<cv::Point2f> points;
  cv::Point2f center;
  Eigen::Vector3d pnp_world{Eigen::Vector3d::Constant(
    std::numeric_limits<double>::quiet_NaN())};

  auto_aim::Armor makeArmor() const
  {
    const cv::Rect box = points.empty() ? cv::Rect() : cv::boundingRect(points);
    auto_aim::Armor armor(color, name, type, confidence, box, points);
    armor.priority = priority;
    return armor;
  }
};

struct Frame
{
  double stamp{0.0};
  double dt{0.0};
  std::array<double, 5> K{};
  std::array<double, 5> D{};
  bool has_tf{false};
  Eigen::Vector3d t_g2w{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond q_g2w{Eigen::Quaterniond::Identity()};
  Eigen::Matrix3d R_c2g{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d t_c2g{Eigen::Vector3d::Zero()};
  uint32_t width{0};
  uint32_t height{0};
  std::vector<ArmorObservation> armors;
};

std::vector<std::string> split(const std::string & line)
{
  std::vector<std::string> out;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) out.push_back(field);
  return out;
}

double number(const std::string & text)
{
  if (text == "nan" || text == "NaN" || text.empty())
    return std::numeric_limits<double>::quiet_NaN();
  return std::stod(text);
}

auto_aim::Color parseColor(const std::string & value)
{
  if (value == "red") return auto_aim::Color::red;
  if (value == "blue") return auto_aim::Color::blue;
  if (value == "purple") return auto_aim::Color::purple;
  return auto_aim::Color::extinguish;
}

auto_aim::ArmorName parseName(const std::string & value)
{
  for (std::size_t i = 0; i < auto_aim::ARMOR_NAMES.size(); ++i)
    if (value == auto_aim::ARMOR_NAMES[i]) return static_cast<auto_aim::ArmorName>(i);
  return auto_aim::ArmorName::not_armor;
}

auto_aim::ArmorType parseType(const std::string & value)
{
  return value == "big" ? auto_aim::ArmorType::big : auto_aim::ArmorType::small;
}

std::vector<Frame> readTrace(const std::string & path)
{
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot open trace: " + path);
  std::vector<Frame> frames;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(input, line)) {
    ++line_number;
    if (line.empty()) continue;
    const auto f = split(line);
    try {
      if (f[0] == "F") {
        if (f.size() < 33) throw std::runtime_error("short F row");
        Frame frame;
        frame.stamp = number(f[1]);
        frame.dt = number(f[2]);
        frame.K = {number(f[3]), number(f[4]), number(f[5]), number(f[6]), 0.0};
        for (int i = 0; i < 5; ++i) frame.D[i] = number(f[7 + i]);
        frame.has_tf = std::stoi(f[12]) != 0;
        frame.t_g2w = Eigen::Vector3d(number(f[13]), number(f[14]), number(f[15]));
        frame.q_g2w = Eigen::Quaterniond(
          number(f[16]), number(f[17]), number(f[18]), number(f[19])).normalized();
        for (int r = 0; r < 3; ++r)
          for (int c = 0; c < 3; ++c) frame.R_c2g(r, c) = number(f[20 + r * 3 + c]);
        frame.t_c2g = Eigen::Vector3d(number(f[29]), number(f[30]), number(f[31]));
        const int expected_armors = std::stoi(f[32]);
        if (f.size() > 34) {
          frame.width = static_cast<uint32_t>(std::stoul(f[33]));
          frame.height = static_cast<uint32_t>(std::stoul(f[34]));
        }
        frames.push_back(frame);
        if (expected_armors < 0) throw std::runtime_error("negative armor count");
      } else if (f[0] == "A") {
        if (frames.empty() || f.size() < 20) throw std::runtime_error("orphan/short A row");
        ArmorObservation armor;
        armor.color = parseColor(f[1]);
        armor.name = parseName(f[2]);
        armor.type = parseType(f[3]);
        armor.priority = static_cast<auto_aim::ArmorPriority>(std::stoi(f[4]));
        armor.confidence = number(f[5]);
        for (int i = 0; i < 4; ++i)
          armor.points.emplace_back(number(f[6 + i * 2]), number(f[7 + i * 2]));
        armor.center = std::accumulate(
          armor.points.begin(), armor.points.end(), cv::Point2f(0, 0)) * 0.25F;
        armor.pnp_world = Eigen::Vector3d(number(f[14]), number(f[15]), number(f[16]));
        frames.back().armors.push_back(armor);
      } else if (f[0][0] != '#') {
        throw std::runtime_error("unknown row type: " + f[0]);
      }
    } catch (const std::exception & ex) {
      throw std::runtime_error(
        path + ":" + std::to_string(line_number) + ": " + ex.what());
    }
  }
  for (const auto & frame : frames)
    if (!std::isfinite(frame.stamp)) throw std::runtime_error("non-finite stamp in " + path);
  return frames;
}

std::chrono::steady_clock::time_point timePoint(double stamp_s, double offset_s = 0.0)
{
  const auto ns = static_cast<int64_t>(std::llround((stamp_s + offset_s) * 1e9));
  return std::chrono::steady_clock::time_point(std::chrono::nanoseconds(ns));
}

struct Projected
{
  cv::Point2f pixel;
  double depth{0.0};
};

std::optional<Projected> project(const Frame & frame, const Eigen::Vector3d & world)
{
  if (!frame.has_tf || !world.allFinite()) return std::nullopt;
  const Eigen::Matrix3d R_w2c = frame.R_c2g.transpose() * frame.q_g2w.toRotationMatrix().transpose();
  const Eigen::Vector3d camera = R_w2c * (world - frame.t_g2w) -
    frame.R_c2g.transpose() * frame.t_c2g;
  if (!camera.allFinite() || camera.z() <= 1e-4) return std::nullopt;
  const double x = camera.x() / camera.z();
  const double y = camera.y() / camera.z();
  const double x2 = x * x, y2 = y * y, xy = x * y;
  const double r2 = x2 + y2;
  const double radial = 1.0 + frame.D[0] * r2 + frame.D[1] * r2 * r2 +
    frame.D[4] * r2 * r2 * r2;
  const double xd = x * radial + 2.0 * frame.D[2] * xy + frame.D[3] * (r2 + 2.0 * x2);
  const double yd = y * radial + frame.D[2] * (r2 + 2.0 * y2) + 2.0 * frame.D[3] * xy;
  const double fx = frame.K[0], fy = frame.K[1], cx = frame.K[2], cy = frame.K[3];
  Projected out{
    cv::Point2f(static_cast<float>(fx * xd + cx), static_cast<float>(fy * yd + cy)), camera.z()};
  if (!std::isfinite(out.pixel.x) || !std::isfinite(out.pixel.y)) return std::nullopt;
  return out;
}

const Frame * nearestDetectedFrame(const std::vector<Frame> & frames, double stamp)
{
  const auto less = [](const Frame & frame, double t) { return frame.stamp < t; };
  const auto begin = std::lower_bound(frames.begin(), frames.end(), stamp, less);
  const std::size_t center = static_cast<std::size_t>(begin - frames.begin());
  const Frame * best = nullptr;
  double best_dt = FUTURE_TOLERANCE_S;
  for (int direction : {-1, 1}) {
    std::size_t i = center;
    if (direction < 0) {
      if (center == 0) continue;
      i = center - 1;
    }
    while (i < frames.size()) {
      const double dt = std::abs(frames[i].stamp - stamp);
      if (dt > FUTURE_TOLERANCE_S) break;
      if (frames[i].has_tf && !frames[i].armors.empty() && dt <= best_dt) {
        best = &frames[i];
        best_dt = dt;
      }
      if (direction < 0) {
        if (i == 0) break;
        --i;
      } else {
        ++i;
      }
    }
  }
  return best;
}

struct ErrorStats
{
  std::vector<double> values;
  double sum{0.0};
  double sum_sq{0.0};

  void add(double value)
  {
    if (!std::isfinite(value)) return;
    values.push_back(value);
    sum += value;
    sum_sq += value * value;
  }
  std::size_t size() const { return values.size(); }
  double mean() const { return values.empty() ? std::numeric_limits<double>::quiet_NaN() : sum / size(); }
  double rms() const
  {
    return values.empty() ? std::numeric_limits<double>::quiet_NaN() : std::sqrt(sum_sq / size());
  }
  double percentile(double fraction) const
  {
    if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
    std::vector<double> sorted = values;
    std::sort(sorted.begin(), sorted.end());
    return sorted[static_cast<std::size_t>(fraction * (sorted.size() - 1))];
  }
  void merge(const ErrorStats & other)
  {
    values.insert(values.end(), other.values.begin(), other.values.end());
    sum += other.sum;
    sum_sq += other.sum_sq;
  }
};

struct HorizonStats
{
  std::size_t samples{0};
  std::size_t hits{0};
  std::size_t hits_margin{0};
  ErrorStats pixels;
  void merge(const HorizonStats & other)
  {
    samples += other.samples;
    hits += other.hits;
    hits_margin += other.hits_margin;
    pixels.merge(other.pixels);
  }
};

struct ShotStats
{
  std::size_t fired{0};
  std::size_t scored{0};
  std::size_t unmatched{0};
  std::size_t hits{0};
  std::size_t hits_margin{0};
  ErrorStats pixels;
  ErrorStats lateral_m;
  void merge(const ShotStats & other)
  {
    fired += other.fired;
    scored += other.scored;
    unmatched += other.unmatched;
    hits += other.hits;
    hits_margin += other.hits_margin;
    pixels.merge(other.pixels);
    lateral_m.merge(other.lateral_m);
  }
};

struct EvalStats
{
  std::size_t frames{0};
  std::size_t eval_frames{0};
  std::size_t detected{0};
  std::size_t tracked{0};
  std::size_t converged{0};
  std::size_t control{0};
  std::size_t fire_requests{0};
  std::size_t resets{0};
  std::size_t yaw_acc_samples{0};
  double yaw_acc_sum_sq{0.0};
  std::array<HorizonStats, HORIZONS.size()> horizons;
  ShotStats shots;

  void merge(const EvalStats & other)
  {
    frames += other.frames;
    eval_frames += other.eval_frames;
    detected += other.detected;
    tracked += other.tracked;
    converged += other.converged;
    control += other.control;
    fire_requests += other.fire_requests;
    resets += other.resets;
    yaw_acc_samples += other.yaw_acc_samples;
    yaw_acc_sum_sq += other.yaw_acc_sum_sq;
    for (std::size_t i = 0; i < HORIZONS.size(); ++i) horizons[i].merge(other.horizons[i]);
    shots.merge(other.shots);
  }
};

void scorePredictionPoint(
  const Frame & future, const Eigen::Vector3d & world, HorizonStats & stats)
{
  const auto projected = project(future, world);
  if (!projected) return;
  double best_error = std::numeric_limits<double>::infinity();
  const ArmorObservation * best_armor = nullptr;
  for (const auto & armor : future.armors) {
    const double error = cv::norm(projected->pixel - armor.center);
    if (error < best_error) {
      best_error = error;
      best_armor = &armor;
    }
  }
  if (!best_armor) return;
  const double margin_px = SPHERE_RADIUS_M * std::sqrt(future.K[0] * future.K[1]) /
    std::max(1e-3, projected->depth);
  const double signed_distance = cv::pointPolygonTest(best_armor->points, projected->pixel, true);
  ++stats.samples;
  if (signed_distance >= 0.0) ++stats.hits;
  if (signed_distance >= -margin_px) ++stats.hits_margin;
  stats.pixels.add(best_error);
}

void scoreShot(
  const Frame & future, const Eigen::Vector3d & impact_world, ShotStats & stats)
{
  const auto projected = project(future, impact_world);
  if (!projected) {
    ++stats.unmatched;
    return;
  }
  double best_error = std::numeric_limits<double>::infinity();
  const ArmorObservation * best_armor = nullptr;
  for (const auto & armor : future.armors) {
    const double error = cv::norm(projected->pixel - armor.center);
    if (error < best_error) {
      best_error = error;
      best_armor = &armor;
    }
  }
  if (!best_armor) {
    ++stats.unmatched;
    return;
  }
  const double margin_px = SPHERE_RADIUS_M * std::sqrt(future.K[0] * future.K[1]) /
    std::max(1e-3, projected->depth);
  const double signed_distance = cv::pointPolygonTest(best_armor->points, projected->pixel, true);
  ++stats.scored;
  if (signed_distance >= 0.0) ++stats.hits;
  if (signed_distance >= -margin_px) ++stats.hits_margin;
  stats.pixels.add(best_error);
  if (best_armor->pnp_world.allFinite()) {
    const Eigen::Vector3d camera_world = future.t_g2w + future.q_g2w * future.t_c2g;
    const Eigen::Vector3d ray = (impact_world - camera_world).normalized();
    const Eigen::Vector3d delta = impact_world - best_armor->pnp_world;
    stats.lateral_m.add((delta - ray * delta.dot(ray)).norm());
  }
}

void configureSolver(auto_aim::Solver & solver, const Frame & frame)
{
  const cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
    frame.K[0], 0.0, frame.K[2], 0.0, frame.K[1], frame.K[3], 0.0, 0.0, 1.0);
  const cv::Mat distortion = (cv::Mat_<double>(1, 5) <<
    frame.D[0], frame.D[1], frame.D[2], frame.D[3], frame.D[4]);
  solver.setCameraModel(camera_matrix, distortion);
  solver.setGimbalToWorld(frame.q_g2w, frame.t_g2w);
  solver.setCameraToGimbal(frame.R_c2g, frame.t_c2g);
}

EvalStats evaluateTrace(
  const std::string & path, const std::string & config, double infer_delay_s,
  double resistance_coff)
{
  const std::vector<Frame> frames = readTrace(path);
  if (frames.empty()) throw std::runtime_error("empty trace: " + path);
  auto_aim::Solver solver(config);
  auto_aim::Tracker tracker(config, solver);
  auto_aim::Planner planner(config);
  EvalStats stats;
  const double t0 = frames.front().stamp;
  double last_shot = -std::numeric_limits<double>::infinity();
  bool seen_target = false;
  bool previous_target = false;

  for (std::size_t k = 0; k < frames.size(); ++k) {
    const Frame & frame = frames[k];
    ++stats.frames;
    configureSolver(solver, frame);
    std::list<auto_aim::Armor> armors;
    for (const auto & observation : frame.armors) armors.push_back(observation.makeArmor());
    auto targets = tracker.track(armors, timePoint(frame.stamp), false);
    const bool has_target = !targets.empty();
    if (seen_target && previous_target && !has_target) ++stats.resets;
    if (has_target) seen_target = true;
    previous_target = has_target;

    std::optional<auto_aim::Target> optional_target;
    if (has_target) optional_target = targets.front();
    const auto plan = planner.plan(
      optional_target, BULLET_SPEED_MPS, frame.t_g2w, Eigen::Vector3d::Zero(),
      timePoint(frame.stamp, infer_delay_s));
    const bool in_warmup = frame.stamp - t0 < 1.5;
    if (in_warmup || !frame.has_tf) continue;
    ++stats.eval_frames;
    if (!frame.armors.empty()) ++stats.detected;
    if (has_target) ++stats.tracked;
    if (plan.control) {
      ++stats.control;
      stats.yaw_acc_sum_sq += static_cast<double>(plan.yaw_acc) * plan.yaw_acc;
      ++stats.yaw_acc_samples;
    }
    if (plan.fire) ++stats.fire_requests;
    if (!has_target || !targets.front().convergened()) continue;
    ++stats.converged;
    const auto_aim::Target target = targets.front();

    for (std::size_t h = 0; h < HORIZONS.size(); ++h) {
      const Frame * future = nearestDetectedFrame(frames, frame.stamp + HORIZONS[h]);
      if (!future) continue;
      const auto state = target.predict_state_only(HORIZONS[h]);
      for (const auto & xyza : target.armor_xyza_list_for_state(state))
        scorePredictionPoint(*future, xyza.head<3>(), stats.horizons[h]);
    }

    if (plan.control && plan.fire && planner.debug_xyza_valid &&
        frame.stamp - last_shot >= SHOT_COOLDOWN_S) {
      last_shot = frame.stamp;
      ++stats.shots.fired;
      const Eigen::Vector3d impact = planner.debug_xyza.head<3>();
      const double horizontal = (impact.head<2>() - frame.t_g2w.head<2>()).norm();
      const tools::Trajectory trajectory(
        BULLET_SPEED_MPS, horizontal, impact.z() - frame.t_g2w.z(), resistance_coff);
      if (trajectory.unsolvable || !std::isfinite(trajectory.fly_time)) {
        ++stats.shots.unmatched;
        continue;
      }
      const double impact_stamp = frame.stamp + infer_delay_s + 0.025 + trajectory.fly_time;
      const Frame * future = nearestDetectedFrame(frames, impact_stamp);
      if (!future) {
        ++stats.shots.unmatched;
        continue;
      }
      // debug_xyza is already Planner's predicted 3D impact point at its fire
      // horizon; evaluate that same point at the independent future image/TF.
      scoreShot(*future, impact, stats.shots);
    }
  }
  std::cout << "trace=" << path << " frames=" << stats.frames
            << " eval_frames=" << stats.eval_frames << " detected=" << stats.detected
            << " tracked=" << stats.tracked << " converged=" << stats.converged
            << " control=" << stats.control << " fire_requests=" << stats.fire_requests
            << " resets=" << stats.resets << '\n';
  return stats;
}

double percent(std::size_t numerator, std::size_t denominator)
{
  return denominator ? 100.0 * numerator / denominator : std::numeric_limits<double>::quiet_NaN();
}

void printReport(const EvalStats & stats)
{
  std::cout << std::fixed << std::setprecision(4);
  std::cout << "SUMMARY eval_frames=" << stats.eval_frames
            << " detect_rate_pct=" << percent(stats.detected, stats.eval_frames)
            << " track_rate_pct=" << percent(stats.tracked, stats.eval_frames)
            << " converged_rate_pct=" << percent(stats.converged, stats.eval_frames)
            << " control_rate_pct=" << percent(stats.control, stats.eval_frames)
            << " resets=" << stats.resets << " yaw_acc_rms="
            << (stats.yaw_acc_samples ? std::sqrt(stats.yaw_acc_sum_sq / stats.yaw_acc_samples)
                                      : std::numeric_limits<double>::quiet_NaN())
            << '\n';
  for (std::size_t h = 0; h < HORIZONS.size(); ++h) {
    const auto & s = stats.horizons[h];
    std::cout << "PREDICT horizon_s=" << HORIZONS[h]
              << " samples=" << s.samples << " hit_pct=" << percent(s.hits, s.samples)
              << " hit_17mm_pct=" << percent(s.hits_margin, s.samples)
              << " px_mean=" << s.pixels.mean() << " px_rms=" << s.pixels.rms()
              << " px_p50=" << s.pixels.percentile(0.50)
              << " px_p95=" << s.pixels.percentile(0.95) << '\n';
  }
  std::cout << "VIRTUAL_SHOTS fired=" << stats.shots.fired << " scored=" << stats.shots.scored
            << " unmatched=" << stats.shots.unmatched
            << " hits=" << stats.shots.hits << " hits_17mm=" << stats.shots.hits_margin
            << " hit_pct=" << percent(stats.shots.hits, stats.shots.scored)
            << " hit_17mm_pct=" << percent(stats.shots.hits_margin, stats.shots.scored)
            << " hit_all_fired_pct=" << percent(stats.shots.hits_margin, stats.shots.fired)
            << " px_mean=" << stats.shots.pixels.mean()
            << " px_rms=" << stats.shots.pixels.rms()
            << " px_p95=" << stats.shots.pixels.percentile(0.95)
            << " lateral_mean_m=" << stats.shots.lateral_m.mean()
            << " lateral_rms_m=" << stats.shots.lateral_m.rms()
            << " lateral_p95_m=" << stats.shots.lateral_m.percentile(0.95) << '\n';
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    if (argc < 3)
      throw std::invalid_argument(
        "usage: l0_bag_eval <config.yaml> [--infer-delay-ms MS] <trace1.csv> [...]");
    const std::string config = argv[1];
    double infer_delay_ms = 0.0;
    std::vector<std::string> traces;
    for (int i = 2; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--infer-delay-ms" && i + 1 < argc)
        infer_delay_ms = std::stod(argv[++i]);
      else
        traces.push_back(arg);
    }
    if (traces.empty() || !std::isfinite(infer_delay_ms))
      throw std::invalid_argument("at least one trace and a finite inference delay are required");
    const YAML::Node yaml = YAML::LoadFile(config);
    const double resistance_coff = yaml["resistance_coff"]
      ? yaml["resistance_coff"].as<double>() : 0.0;
    std::cout << "=== L0 REAL-BAG FUTURE-FRAME SELF-SUPERVISED EVAL ===\n"
              << "config=" << config << " infer_delay_ms=" << infer_delay_ms
              << " warmup_s=1.5 future_tolerance_ms=25 sphere_margin_mm=17"
              << " shot_cooldown_ms=40 bullet_speed_mps=" << BULLET_SPEED_MPS
              << " enemy_color_filter=false" << '\n';
    EvalStats total;
    for (const auto & trace : traces) total.merge(evaluateTrace(trace, config, infer_delay_ms / 1e3, resistance_coff));
    std::cout << "=== AGGREGATE ===\n";
    printReport(total);
    return 0;
  } catch (const std::exception & ex) {
    std::cerr << "[l0_bag_eval] ERROR: " << ex.what() << '\n';
    return 1;
  }
}
