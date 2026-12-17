#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <list>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/CompressedImage.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_msgs/TFMessage.h>
#include <yaml-cpp/yaml.h>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/math_tools.hpp"

namespace
{
constexpr const char * IMAGE_TOPIC = "/hk_camera/image_raw/compressed";
constexpr const char * CAMERA_INFO_TOPIC = "/hk_camera/camera_info";

Eigen::Isometry3d toIsometry(const geometry_msgs::TransformStamped & msg)
{
  const auto & q_msg = msg.transform.rotation;
  Eigen::Quaterniond q(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
  q.normalize();
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = q.toRotationMatrix();
  const auto & t = msg.transform.translation;
  out.translation() = Eigen::Vector3d(t.x, t.y, t.z);
  return out;
}

cv::Mat decode(const sensor_msgs::CompressedImage & msg)
{
  if (msg.data.empty()) return {};
  cv::Mat encoded(
    1, static_cast<int>(msg.data.size()), CV_8UC1,
    const_cast<uint8_t *>(msg.data.data()));
  return cv::imdecode(encoded, cv::IMREAD_COLOR);
}

cv::Mat gammaLut(double gamma_y)
{
  cv::Mat lut(1, 256, CV_8UC1);
  for (int i = 0; i < 256; ++i)
    lut.at<uint8_t>(i) = cv::saturate_cast<uint8_t>(std::pow(i / 255.0, gamma_y) * 255.0);
  return lut;
}

template <typename T>
std::string enumValue(const std::vector<std::string> & values, T index)
{
  const int i = static_cast<int>(index);
  return i >= 0 && i < static_cast<int>(values.size()) ? values[i] : "unknown";
}

struct Options
{
  std::string config;
  std::string bag;
  std::string output;
  std::string gimbal_output;
  int max_frames{-1};
  bool gamma{true};
  double gamma_y{0.5};
};

Options parseOptions(int argc, char ** argv)
{
  if (argc < 4)
    throw std::invalid_argument(
      "usage: bag_extract <config.yaml> <input.bag> <output.csv> "
      "[--max-frames N] [--gamma 0|1] [--gamma-y G] [--gimbal-output CSV]");
  Options opt{argv[1], argv[2], argv[3]};
  for (int i = 4; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--max-frames" && i + 1 < argc)
      opt.max_frames = std::stoi(argv[++i]);
    else if (arg == "--gamma" && i + 1 < argc)
      opt.gamma = std::stoi(argv[++i]) != 0;
    else if (arg == "--gamma-y" && i + 1 < argc)
      opt.gamma_y = std::stod(argv[++i]);
    else if (arg == "--gimbal-output" && i + 1 < argc)
      opt.gimbal_output = argv[++i];
    else
      throw std::invalid_argument("unknown/incomplete option: " + arg);
  }
  if (opt.max_frames == 0 || opt.max_frames < -1 || opt.gamma_y <= 0.0)
    throw std::invalid_argument("invalid max-frames or gamma-y");
  if (opt.gimbal_output.empty()) {
    std::filesystem::path path(opt.output);
    path.replace_filename(path.stem().string() + "_gimbal.csv");
    opt.gimbal_output = path.string();
  }
  return opt;
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    ros::Time::init();
    const Options opt = parseOptions(argc, argv);
    std::filesystem::create_directories(std::filesystem::path(opt.output).parent_path());
    std::filesystem::create_directories(
      std::filesystem::path(opt.gimbal_output).parent_path());

    auto_aim::YOLO yolo(opt.config, false);
    auto_aim::Solver solver(opt.config);
    tf2_ros::Buffer tf_buffer(ros::Duration(120.0));
    // The complete offline history is already populated before any lookup.
    // This selects zero-timeout lookup semantics without ROS's threaded-listener warning.
    tf_buffer.setUsingDedicatedThread(true);

    rosbag::Bag bag;
    bag.open(opt.bag, rosbag::bagmode::Read);
    rosbag::View all_view(bag);
    std::vector<sensor_msgs::CameraInfo> camera_infos;
    std::vector<ros::Time> dynamic_tf_times;
    std::size_t expected_images = 0;
    std::size_t total_messages = 0;
    std::size_t dynamic_tf_messages = 0;
    std::size_t static_tf_messages = 0;

    // Populate the complete history first. No latest-TF fallback is used later.
    for (const rosbag::MessageInstance & m : all_view) {
      ++total_messages;
      if (m.getTopic() == "/tf" || m.getTopic() == "/tf_static") {
        const auto tf = m.instantiate<tf2_msgs::TFMessage>();
        if (!tf) continue;
        const bool is_static = m.getTopic() == "/tf_static";
        ++(is_static ? static_tf_messages : dynamic_tf_messages);
        if (!is_static) dynamic_tf_times.push_back(m.getTime());
        for (const auto & transform : tf->transforms)
          tf_buffer.setTransform(transform, "offline_bag", is_static);
      } else if (m.getTopic() == CAMERA_INFO_TOPIC) {
        const auto info = m.instantiate<sensor_msgs::CameraInfo>();
        if (info && info->K[0] > 0.0 && info->K[4] > 0.0) camera_infos.push_back(*info);
      } else if (m.getTopic() == IMAGE_TOPIC) {
        ++expected_images;
      }
    }
    std::sort(
      camera_infos.begin(), camera_infos.end(),
      [](const auto & a, const auto & b) { return a.header.stamp < b.header.stamp; });
    std::sort(dynamic_tf_times.begin(), dynamic_tf_times.end());
    dynamic_tf_times.erase(
      std::unique(dynamic_tf_times.begin(), dynamic_tf_times.end()), dynamic_tf_times.end());

    std::ofstream gimbal_csv(opt.gimbal_output);
    if (!gimbal_csv) throw std::runtime_error("cannot open " + opt.gimbal_output);
    gimbal_csv << "stamp_s,roll,pitch,yaw\n" << std::setprecision(12);
    std::size_t gimbal_samples = 0;
    for (const ros::Time & stamp : dynamic_tf_times) {
      try {
        const auto tf = tf_buffer.lookupTransform("odom", "pitch", stamp, ros::Duration(0));
        const Eigen::Isometry3d T = toIsometry(tf);
        const Eigen::Vector3d ypr = tools::eulers(T.rotation(), 2, 1, 0);
        gimbal_csv << stamp.toSec() << ',' << ypr[2] << ',' << ypr[1] << ',' << ypr[0] << '\n';
        ++gimbal_samples;
      } catch (const tf2::TransformException &) {
        // Incomplete chain samples are not silently replaced with another time.
      }
    }
    gimbal_csv.close();

    const YAML::Node yaml = YAML::LoadFile(opt.config);
    const auto fallback_k = yaml["camera_matrix"].as<std::vector<double>>();
    const auto fallback_d = yaml["distort_coeffs"].as<std::vector<double>>();
    std::array<double, 9> K{};
    std::array<double, 5> D{};
    for (int i = 0; i < 9; ++i) K[i] = fallback_k.at(i);
    for (int i = 0; i < 5; ++i) D[i] = fallback_d.at(i);
    uint32_t width = 0, height = 0;
    std::size_t camera_info_index = 0;

    std::ofstream csv(opt.output);
    if (!csv) throw std::runtime_error("cannot open " + opt.output);
    csv << std::setprecision(12);
    const cv::Mat lut = gammaLut(opt.gamma_y);
    rosbag::View image_view(bag, rosbag::TopicQuery(IMAGE_TOPIC));
    std::size_t frames = 0;
    std::size_t detected_frames = 0;
    std::size_t tf_frames = 0;
    std::size_t decode_failures = 0;
    std::size_t armor_count = 0;
    std::size_t red_count = 0;
    std::size_t blue_count = 0;
    double previous_stamp = 0.0;
    const auto start_wall = std::chrono::steady_clock::now();

    for (const rosbag::MessageInstance & m : image_view) {
      if (opt.max_frames > 0 && frames >= static_cast<std::size_t>(opt.max_frames)) break;
      const auto msg = m.instantiate<sensor_msgs::CompressedImage>();
      if (!msg) throw std::runtime_error("failed to instantiate a compressed image");
      const double stamp_s = msg->header.stamp.toSec();
      const double frame_dt = frames == 0 ? 0.0 : stamp_s - previous_stamp;
      previous_stamp = stamp_s;

      while (
        camera_info_index < camera_infos.size() &&
        camera_infos[camera_info_index].header.stamp <= msg->header.stamp) {
        const auto & info = camera_infos[camera_info_index++];
        for (int i = 0; i < 9; ++i) K[i] = info.K[i];
        D.fill(0.0);
        for (std::size_t i = 0; i < std::min<std::size_t>(5, info.D.size()); ++i) D[i] = info.D[i];
        width = info.width;
        height = info.height;
      }
      cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
        K[0], K[1], K[2], K[3], K[4], K[5], K[6], K[7], K[8]);
      cv::Mat distortion = (cv::Mat_<double>(1, 5) << D[0], D[1], D[2], D[3], D[4]);
      solver.setCameraModel(camera_matrix, distortion);

      Eigen::Isometry3d T_gimbal2world = Eigen::Isometry3d::Identity();
      Eigen::Isometry3d T_camera2gimbal = Eigen::Isometry3d::Identity();
      bool gimbal_ok = false;
      bool camera_ok = false;
      try {
        T_gimbal2world = toIsometry(
          tf_buffer.lookupTransform("odom", "pitch", msg->header.stamp, ros::Duration(0)));
        gimbal_ok = true;
      } catch (const tf2::TransformException &) {
      }
      const std::string optical_frame = msg->header.frame_id.empty()
        ? "camera_optical_frame" : msg->header.frame_id;
      try {
        T_camera2gimbal = toIsometry(
          tf_buffer.lookupTransform("pitch", optical_frame, msg->header.stamp, ros::Duration(0)));
        camera_ok = true;
      } catch (const tf2::TransformException &) {
        // Solver retains the config extrinsic for TF-less diagnostic bags.
        T_camera2gimbal.linear() = Eigen::Matrix3d::Identity();
        T_camera2gimbal.translation().setZero();
      }
      const bool has_tf = gimbal_ok && camera_ok;
      solver.setGimbalToWorld(T_gimbal2world);
      if (camera_ok) solver.setCameraToGimbal(T_camera2gimbal);

      cv::Mat image = decode(*msg);
      if (image.empty()) ++decode_failures;
      if (width == 0 && !image.empty()) {
        width = static_cast<uint32_t>(image.cols);
        height = static_cast<uint32_t>(image.rows);
      }
      if (opt.gamma && !image.empty()) cv::LUT(image, lut, image);
      auto armors = image.empty() ? std::list<auto_aim::Armor>() : yolo.detect(image, frames);
      for (auto & armor : armors) {
        if (armor.points.size() != 4) continue;
        try {
          solver.solve(armor);
          if (!has_tf) {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            armor.xyz_in_world.setConstant(nan);
            armor.ypr_in_world.setConstant(nan);
          }
        } catch (const std::exception & ex) {
          std::cerr << "PnP failure at frame " << frames << ": " << ex.what() << '\n';
          const double nan = std::numeric_limits<double>::quiet_NaN();
          armor.xyz_in_world.setConstant(nan);
          armor.ypr_in_world.setConstant(nan);
        }
      }

      const Eigen::Quaterniond q(T_gimbal2world.rotation());
      const Eigen::Vector3d & t = T_gimbal2world.translation();
      const Eigen::Matrix3d & R = T_camera2gimbal.rotation();
      const Eigen::Vector3d & tc = T_camera2gimbal.translation();
      csv << "F," << stamp_s << ',' << frame_dt
          << ',' << K[0] << ',' << K[4] << ',' << K[2] << ',' << K[5]
          << ',' << D[0] << ',' << D[1] << ',' << D[2] << ',' << D[3] << ',' << D[4]
          << ',' << (has_tf ? 1 : 0)
          << ',' << t.x() << ',' << t.y() << ',' << t.z()
          << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z();
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) csv << ',' << R(r, c);
      csv << ',' << tc.x() << ',' << tc.y() << ',' << tc.z()
          << ',' << armors.size() << ',' << width << ',' << height << '\n';
      for (const auto & armor : armors) {
        csv << "A," << enumValue(auto_aim::COLORS, armor.color)
            << ',' << enumValue(auto_aim::ARMOR_NAMES, armor.name)
            << ',' << enumValue(auto_aim::ARMOR_TYPES, armor.type)
            << ',' << static_cast<int>(armor.priority) << ',' << armor.confidence;
        for (int i = 0; i < 4; ++i)
          csv << ',' << armor.points[i].x << ',' << armor.points[i].y;
        csv << ',' << armor.xyz_in_world.x() << ',' << armor.xyz_in_world.y()
            << ',' << armor.xyz_in_world.z()
            << ',' << armor.ypr_in_world[0] << ',' << armor.ypr_in_world[1]
            << ',' << armor.ypr_in_world[2] << '\n';
      }

      ++frames;
      armor_count += armors.size();
      if (!armors.empty()) ++detected_frames;
      if (has_tf) ++tf_frames;
      for (const auto & armor : armors) {
        if (armor.color == auto_aim::Color::red) ++red_count;
        if (armor.color == auto_aim::Color::blue) ++blue_count;
      }
      if (frames % 250 == 0 || frames == expected_images) {
        const double elapsed = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - start_wall).count();
        std::cerr << "[bag_extract] " << frames << '/' << expected_images
                  << " frames, detected=" << detected_frames
                  << ", elapsed=" << elapsed << "s\n";
      }
    }
    csv.close();
    bag.close();

    if (frames != expected_images && opt.max_frames < 0)
      throw std::runtime_error("zero-drop check failed: output frames != bag image messages");
    std::cout << std::fixed << std::setprecision(6)
              << "EXTRACT_SUMMARY bag=" << opt.bag
              << " messages=" << total_messages
              << " images_expected=" << expected_images
              << " frames_written=" << frames
              << " decode_failures=" << decode_failures
              << " detected_frames=" << detected_frames
              << " detection_rate_pct=" << (frames ? 100.0 * detected_frames / frames : 0.0)
              << " armors=" << armor_count << " red=" << red_count << " blue=" << blue_count
              << " tf_frames=" << tf_frames
              << " tf_rate_pct=" << (frames ? 100.0 * tf_frames / frames : 0.0)
              << " gamma=" << (opt.gamma ? opt.gamma_y : 1.0)
              << " dynamic_tf_msgs=" << dynamic_tf_messages
              << " static_tf_msgs=" << static_tf_messages
              << " gimbal_samples=" << gimbal_samples
              << " output=" << opt.output << " gimbal_output=" << opt.gimbal_output << '\n';
    return 0;
  } catch (const std::exception & ex) {
    std::cerr << "[bag_extract] ERROR: " << ex.what() << '\n';
    return 1;
  }
}
