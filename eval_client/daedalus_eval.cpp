#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <list>
#include <numeric>
#include <optional>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/opencv.hpp>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/math_tools.hpp"

namespace
{

constexpr uint32_t IMAGE_WIDTH = 1440;
constexpr uint32_t IMAGE_HEIGHT = 1080;
constexpr uint32_t IMAGE_CHANNELS = 3;
constexpr size_t IMAGE_SIZE = static_cast<size_t>(IMAGE_WIDTH) * IMAGE_HEIGHT * IMAGE_CHANNELS;
constexpr size_t IMAGE_POOL_SIZE = IMAGE_SIZE * 3;
constexpr uint32_t SHM_MAGIC = 0x54414C05;
constexpr uint32_t SHM_VERSION = 2;
constexpr uint8_t FLAG_NEW = 0x80;
constexpr uint8_t INDEX_MASK = 0x03;
constexpr size_t GROUND_TRUTH_MAX_TARGETS = 16;
constexpr size_t GROUND_TRUTH_MAX_RUNES = 4;
constexpr uint8_t FIRE_GATE_GIMBAL_BIT = 1u << 6;

// Cross-commit compatibility helpers (allows compiling daedalus_eval against historical sp_vision_25 commits)
template <typename T, typename = void>
struct HasHitProb : std::false_type {};
template <typename T>
struct HasHitProb<T, std::void_t<decltype(std::declval<const T &>().hit_prob)>> : std::true_type {};

template <typename T>
double get_plan_hit_prob(const T & plan)
{
  if constexpr (HasHitProb<T>::value) {
    return static_cast<double>(plan.hit_prob);
  } else {
    return 1.0;
  }
}

struct GimbalFbInit
{
  double yaw;
  double pitch;
  template <typename T>
  operator std::optional<T>() const
  {
    return T{yaw, pitch, 0.0, 0.0, false};
  }
};

template <typename PlannerT>
auto call_planner_plan_impl(
  PlannerT & planner, std::optional<auto_aim::Target> opt_target, double bullet_speed,
  const Eigen::Vector3d & pos, const Eigen::Vector3d & vel,
  std::optional<std::chrono::steady_clock::time_point> now_override,
  double gimbal_yaw, double gimbal_pitch, int)
  -> decltype(planner.plan(
    std::move(opt_target), bullet_speed, pos, vel, now_override,
    GimbalFbInit{gimbal_yaw, gimbal_pitch}))
{
  return planner.plan(
    std::move(opt_target), bullet_speed, pos, vel, now_override,
    GimbalFbInit{gimbal_yaw, gimbal_pitch});
}

template <typename PlannerT>
auto call_planner_plan_impl(
  PlannerT & planner, std::optional<auto_aim::Target> opt_target, double bullet_speed,
  const Eigen::Vector3d & pos, const Eigen::Vector3d & vel,
  std::optional<std::chrono::steady_clock::time_point> now_override,
  double /*gimbal_yaw*/, double /*gimbal_pitch*/, long)
  -> decltype(planner.plan(std::move(opt_target), bullet_speed, pos, vel, now_override))
{
  return planner.plan(std::move(opt_target), bullet_speed, pos, vel, now_override);
}

template <typename PlannerT>
auto call_planner_plan(
  PlannerT & planner, std::optional<auto_aim::Target> opt_target, double bullet_speed,
  const Eigen::Vector3d & pos, const Eigen::Vector3d & vel,
  std::optional<std::chrono::steady_clock::time_point> now_override,
  double gimbal_yaw, double gimbal_pitch)
{
  return call_planner_plan_impl(
    planner, std::move(opt_target), bullet_speed, pos, vel, now_override, gimbal_yaw, gimbal_pitch, 0);
}

static_assert(sizeof(std::atomic<uint8_t>) == 1, "atomic<uint8_t> must be 1 byte");

struct alignas(32) ImageMeta
{
  uint64_t seq;
  uint64_t timestamp_ns;
  uint32_t width;
  uint32_t height;
  uint8_t buffer_id;
  uint8_t format;
  uint8_t _pad[6];
};
static_assert(sizeof(ImageMeta) == 32);

struct alignas(64) PoseMeta
{
  uint64_t frame_seq;
  float position[3];
  float quaternion[4];
  uint64_t timestamp_ns;
  uint8_t _pad[16];
};
static_assert(sizeof(PoseMeta) == 64);

struct alignas(32) GimbalCmd
{
  uint64_t timestamp_ns;
  float yaw_deg;
  float pitch_deg;
  float distance_m;
  uint8_t fire_advice;
  uint8_t _pad[11];
};
static_assert(sizeof(GimbalCmd) == 32);

struct alignas(64) CameraInfo
{
  uint64_t timestamp_ns;
  double fx;
  double fy;
  double cx;
  double cy;
  double distortion[5];
  uint32_t width;
  uint32_t height;
  uint8_t _pad[24];
};
static_assert(sizeof(CameraInfo) == 128);

struct alignas(64) ChassisObservation
{
  uint64_t frame_seq;
  uint64_t timestamp_ns;
  float dt_s;
  float v_body[2];
  float wz_radps;
  float wheel_linear_mps[4];
  float wheel_angular_radps[4];
  float a_body[2];
  float alpha_z_radps2;
  float rpy_rad[3];
  float gyro_xyz_radps[3];
  float accel_xyz_mps2[3];
  uint8_t _pad[16];
};
static_assert(sizeof(ChassisObservation) == 128);

struct alignas(64) ImageTripleBuffer
{
  std::atomic<uint8_t> state;
  uint8_t write_idx;
  uint8_t read_idx;
  uint8_t _pad1[61];
  ImageMeta slots[3];
};
static_assert(sizeof(ImageTripleBuffer) == 192);

struct alignas(64) PoseTripleBuffer
{
  std::atomic<uint8_t> state;
  uint8_t write_idx;
  uint8_t read_idx;
  uint8_t _pad1[61];
  PoseMeta slots[3];
};
static_assert(sizeof(PoseTripleBuffer) == 256);

struct alignas(64) GimbalTripleBuffer
{
  std::atomic<uint8_t> state;
  uint8_t write_idx;
  uint8_t read_idx;
  uint8_t _pad1[61];
  GimbalCmd slots[3];
};
static_assert(sizeof(GimbalTripleBuffer) == 192);

struct alignas(64) ShmHeader
{
  uint32_t magic;
  uint32_t version;
  uint64_t created_ns;
  uint64_t heartbeat_ns;
  uint32_t image_width;
  uint32_t image_height;
  uint8_t _pad[32];
};
static_assert(sizeof(ShmHeader) == 64);

struct alignas(32) GroundTruthTarget
{
  uint64_t frame_seq;
  uint64_t timestamp_ns;
  uint8_t team;
  uint8_t armor_label;
  uint8_t is_outpost;
  uint8_t _pad1;
  float position[3];
  float vyaw;
  float yaw;
  uint8_t _pad[24];
};
static_assert(sizeof(GroundTruthTarget) == 64);

struct alignas(64) GroundTruthRune
{
  uint64_t frame_seq;
  uint64_t timestamp_ns;
  uint8_t team;
  uint8_t rune_mode;
  uint8_t mechanism_state;
  uint8_t _pad1;
  float r_center_odom[3];
  float radius;
  float current_angle;
  float v_roll;
  int32_t direction;
  float sin_amplitude;
  float sin_omega;
  float sin_phase;
  float sin_offset;
  float relative_time;
  int32_t blade_id;
  uint8_t target_activations[5];
  uint8_t _pad[20];
};
static_assert(sizeof(GroundTruthRune) == 128);

struct alignas(64) GroundTruthBatch
{
  uint64_t frame_seq;
  uint64_t timestamp_ns;
  uint32_t target_count;
  uint32_t rune_count;
  GroundTruthTarget targets[GROUND_TRUTH_MAX_TARGETS];
  GroundTruthRune runes[GROUND_TRUTH_MAX_RUNES];
  uint8_t _pad[64];
};
static_assert(sizeof(GroundTruthBatch) == 1664);

struct alignas(64) RuntimeState
{
  uint64_t timestamp_ns;
  uint8_t following;
  uint8_t _pad[55];
};
static_assert(sizeof(RuntimeState) == 64);

struct ShmMetaRegion
{
  ShmHeader header;
  ImageTripleBuffer image;
  PoseTripleBuffer poses[5];
  GimbalTripleBuffer gimbal_cmd;
  CameraInfo camera_info;
  ChassisObservation chassis_observation;
  GroundTruthBatch ground_truth;
  RuntimeState runtime_state;
};
static_assert(sizeof(ShmMetaRegion) == 3712);
static_assert(offsetof(ShmMetaRegion, camera_info) == 1728);
static_assert(offsetof(ShmMetaRegion, chassis_observation) == 1856);
static_assert(offsetof(ShmMetaRegion, ground_truth) == 1984);
static_assert(offsetof(ShmMetaRegion, runtime_state) == 3648);

template <typename TB, typename Slot>
std::optional<Slot> tb_borrow(TB & tb)
{
  uint8_t expected = tb.state.load(std::memory_order_acquire);
  if ((expected & FLAG_NEW) == 0) return std::nullopt;
  uint8_t ready_idx = expected & INDEX_MASK;
  uint8_t desired = tb.read_idx;
  if (tb.state.compare_exchange_weak(
        expected, desired, std::memory_order_acq_rel, std::memory_order_acquire)) {
    tb.read_idx = ready_idx;
    return tb.slots[ready_idx];
  }
  if ((expected & FLAG_NEW) == 0) return std::nullopt;
  ready_idx = expected & INDEX_MASK;
  desired = tb.read_idx;
  if (tb.state.compare_exchange_weak(
        expected, desired, std::memory_order_acq_rel, std::memory_order_relaxed)) {
    tb.read_idx = ready_idx;
    return tb.slots[ready_idx];
  }
  return std::nullopt;
}

void publish_gimbal_cmd(GimbalTripleBuffer & tb, const GimbalCmd & cmd)
{
  tb.slots[tb.write_idx] = cmd;
  const uint8_t old = tb.state.exchange(tb.write_idx | FLAG_NEW, std::memory_order_acq_rel);
  tb.write_idx = old & INDEX_MASK;
}

struct MappedShm
{
  int meta_fd{-1};
  int pool_fd{-1};
  ShmMetaRegion * meta{nullptr};
  uint8_t * pool{nullptr};

  ~MappedShm()
  {
    if (meta && meta != MAP_FAILED) munmap(meta, sizeof(ShmMetaRegion));
    if (pool && pool != MAP_FAILED) munmap(pool, IMAGE_POOL_SIZE);
    if (meta_fd >= 0) close(meta_fd);
    if (pool_fd >= 0) close(pool_fd);
  }
};

std::string get_shm_dir()
{
  const char * env = std::getenv("TALOS_SHM_DIR");
  if (env && *env) return std::string(env);
  return "/home/nesc/track_ws/.talos_shm";
}

bool map_talos_shm(MappedShm & shm, int timeout_sec)
{
  const std::string dir = get_shm_dir();
  const std::string meta_path = dir + "/talos_ipc_meta";
  const std::string pool_path = dir + "/talos_ipc_image_pool";
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(timeout_sec);

  while (std::chrono::steady_clock::now() < deadline) {
    struct stat st_meta{}, st_pool{};
    if (
      stat(meta_path.c_str(), &st_meta) == 0 && stat(pool_path.c_str(), &st_pool) == 0 &&
      st_meta.st_size >= static_cast<off_t>(sizeof(ShmMetaRegion)) &&
      st_pool.st_size >= static_cast<off_t>(IMAGE_POOL_SIZE)) {
      int mfd = open(meta_path.c_str(), O_RDWR);
      int pfd = open(pool_path.c_str(), O_RDONLY);
      if (mfd >= 0 && pfd >= 0) {
        void * mp = mmap(nullptr, sizeof(ShmMetaRegion), PROT_READ | PROT_WRITE, MAP_SHARED, mfd, 0);
        void * pp = mmap(nullptr, IMAGE_POOL_SIZE, PROT_READ, MAP_SHARED, pfd, 0);
        if (mp != MAP_FAILED && pp != MAP_FAILED) {
          auto * hdr = reinterpret_cast<ShmMetaRegion *>(mp);
          if (hdr->header.magic == SHM_MAGIC && hdr->header.version == SHM_VERSION) {
            shm.meta_fd = mfd;
            shm.pool_fd = pfd;
            shm.meta = hdr;
            shm.pool = reinterpret_cast<uint8_t *>(pp);
            return true;
          }
        }
        if (mp != MAP_FAILED) munmap(mp, sizeof(ShmMetaRegion));
        if (pp != MAP_FAILED) munmap(pp, IMAGE_POOL_SIZE);
      }
      if (mfd >= 0) close(mfd);
      if (pfd >= 0) close(pfd);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return false;
}

uint64_t now_unix_ns()
{
  return static_cast<uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch())
      .count());
}

struct SplitMix64
{
  uint64_t state;
  explicit SplitMix64(uint64_t seed) : state(seed ^ 0x9E3779B97F4A7C15ULL) {}
  uint64_t next_u64()
  {
    state += 0x9E3779B97F4A7C15ULL;
    uint64_t z = state;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
  }
  double next_uniform()
  {
    return static_cast<double>(next_u64() >> 11) / static_cast<double>(1ULL << 53);
  }
  double next_normal(double mean, double std_dev)
  {
    if (std_dev <= 0.0) return mean;
    const double u1 = std::clamp(next_uniform(), 1e-12, 1.0 - 1e-12);
    const double u2 = next_uniform();
    const double z0 = std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * M_PI * u2);
    return mean + std_dev * z0;
  }
};

struct CameraNoiseParams
{
  bool enabled{false};
  uint64_t seed{42};
  double gain_std{0.0};
  double bias_std{0.0};
  double pixel_noise_std{0.0};
  double exposure_s{0.002};
  double blur_scale{1.0};
  double dropout_prob{0.0};

  static double env_double(const char * name, double fallback)
  {
    const char * v = std::getenv(name);
    if (!v || !*v) return fallback;
    try {
      return std::stod(v);
    } catch (...) {
      return fallback;
    }
  }

  static CameraNoiseParams from_env()
  {
    CameraNoiseParams p;
    const char * prof = std::getenv("DAEDALUS_NOISE_PROFILE");
    std::string profile = prof ? std::string(prof) : "off";
    std::transform(profile.begin(), profile.end(), profile.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
    const char * seed_env = std::getenv("DAEDALUS_NOISE_SEED");
    if (seed_env && *seed_env) {
      try {
        p.seed = std::stoull(seed_env);
      } catch (...) {
      }
    }
    double scale = 0.0;
    if (profile == "realistic" || profile == "real" || profile == "on" || profile == "1") {
      p.enabled = true;
      scale = 1.0;
    } else if (profile == "harsh" || profile == "hard" || profile == "extreme") {
      p.enabled = true;
      scale = 1.5;
    }
    if (!p.enabled) return p;

    p.gain_std = env_double("DAEDALUS_IMG_GAIN_STD", 0.025 * scale);
    p.bias_std = env_double("DAEDALUS_IMG_BIAS_STD", 2.0 * scale);
    p.pixel_noise_std = env_double("DAEDALUS_IMG_NOISE_STD", 3.5 * scale);
    p.exposure_s = env_double("DAEDALUS_IMG_EXPOSURE_S", 0.002);
    p.blur_scale = env_double("DAEDALUS_IMG_BLUR_SCALE", 1.0 * scale);
    p.dropout_prob = env_double("DAEDALUS_IMG_DROPOUT_PROB", (scale > 1.2) ? 0.006 : 0.002);
    return p;
  }
};

void apply_fast_directional_motion_blur(cv::Mat & img, double dx_px, double dy_px)
{
  const double len = std::hypot(dx_px, dy_px);
  if (len < 1.5) return;
  const int taps = std::clamp(static_cast<int>(std::round(len)) | 1, 3, 7);
  const double step_x = dx_px / std::max(1, taps - 1);
  const double step_y = dy_px / std::max(1, taps - 1);

  int ox[7], oy[7];
  const int half = taps / 2;
  int max_ax = 0, max_ay = 0;
  for (int i = 0; i < taps; ++i) {
    const int k = i - half;
    ox[i] = static_cast<int>(std::llround(k * step_x));
    oy[i] = static_cast<int>(std::llround(k * step_y));
    max_ax = std::max(max_ax, std::abs(ox[i]));
    max_ay = std::max(max_ay, std::abs(oy[i]));
  }
  if (max_ax == 0 && max_ay == 0) return;

  // Reuse static buffer (zero per-frame heap allocation) and accumulate integer-shifted rows directly
  static thread_local cv::Mat src_copy;
  img.copyTo(src_copy);

  const int rows = img.rows;
  const int cols = img.cols;
  const int cols3 = cols * 3;
  const int step = static_cast<int>(src_copy.step);
  const uint8_t * src_base = src_copy.data;
  uint8_t * dst_base = img.data;
  // Fixed-point reciprocal for exact integer division by taps (3, 5, or 7)
  const uint32_t inv_taps = (65536u + static_cast<uint32_t>(taps) / 2u) / static_cast<uint32_t>(taps);

  for (int y = 0; y < rows; ++y) {
    const uint8_t * row_ptrs[7];
    for (int i = 0; i < taps; ++i) {
      const int sy = std::clamp(y + oy[i], 0, rows - 1);
      row_ptrs[i] = src_base + sy * step;
    }
    uint8_t * dst = dst_base + y * step;
    // Fast interior span without per-pixel x clamping
    const int x_lo = max_ax;
    const int x_hi = cols - max_ax;
    for (int x = 0; x < std::min(x_lo, cols); ++x) {
      uint32_t s0 = 0, s1 = 0, s2 = 0;
      for (int i = 0; i < taps; ++i) {
        const int sx3 = std::clamp(x + ox[i], 0, cols - 1) * 3;
        s0 += row_ptrs[i][sx3];
        s1 += row_ptrs[i][sx3 + 1];
        s2 += row_ptrs[i][sx3 + 2];
      }
      dst[x * 3] = static_cast<uint8_t>((s0 * inv_taps) >> 16);
      dst[x * 3 + 1] = static_cast<uint8_t>((s1 * inv_taps) >> 16);
      dst[x * 3 + 2] = static_cast<uint8_t>((s2 * inv_taps) >> 16);
    }
    if (x_hi > x_lo) {
      const uint8_t * p[7];
      for (int i = 0; i < taps; ++i) {
        p[i] = row_ptrs[i] + (x_lo + ox[i]) * 3;
      }
      uint8_t * d = dst + x_lo * 3;
      const int n_bytes = (x_hi - x_lo) * 3;
      if (taps == 3) {
        for (int b = 0; b < n_bytes; ++b) {
          d[b] = static_cast<uint8_t>(((uint32_t(p[0][b]) + p[1][b] + p[2][b]) * inv_taps) >> 16);
        }
      } else if (taps == 5) {
        for (int b = 0; b < n_bytes; ++b) {
          d[b] = static_cast<uint8_t>(
            ((uint32_t(p[0][b]) + p[1][b] + p[2][b] + p[3][b] + p[4][b]) * inv_taps) >> 16);
        }
      } else {
        for (int b = 0; b < n_bytes; ++b) {
          d[b] = static_cast<uint8_t>(
            ((uint32_t(p[0][b]) + p[1][b] + p[2][b] + p[3][b] + p[4][b] + p[5][b] + p[6][b]) *
             inv_taps) >>
            16);
        }
      }
    }
    for (int x = std::max(x_lo, x_hi); x < cols; ++x) {
      uint32_t s0 = 0, s1 = 0, s2 = 0;
      for (int i = 0; i < taps; ++i) {
        const int sx3 = std::clamp(x + ox[i], 0, cols - 1) * 3;
        s0 += row_ptrs[i][sx3];
        s1 += row_ptrs[i][sx3 + 1];
        s2 += row_ptrs[i][sx3 + 2];
      }
      dst[x * 3] = static_cast<uint8_t>((s0 * inv_taps) >> 16);
      dst[x * 3 + 1] = static_cast<uint8_t>((s1 * inv_taps) >> 16);
      dst[x * 3 + 2] = static_cast<uint8_t>((s2 * inv_taps) >> 16);
    }
    (void)cols3;
  }
}

struct NoisePool
{
  std::vector<int8_t> table;
  static constexpr size_t POOL_LEN = IMAGE_SIZE * 4;

  void init(uint64_t seed, double std_dev)
  {
    if (std_dev <= 0.0) return;
    table.resize(POOL_LEN);
    SplitMix64 rng(seed ^ 0xA5A55A5A12345678ULL);
    for (size_t i = 0; i < POOL_LEN; ++i) {
      const double v = std::clamp(rng.next_normal(0.0, std_dev), -127.0, 127.0);
      table[i] = static_cast<int8_t>(std::llround(v));
    }
  }
};

void inject_camera_noise(
  cv::Mat & bgr_img, uint64_t frame_seq, const CameraNoiseParams & params,
  const NoisePool & pool, double approx_px_dx, double approx_px_dy)
{
  if (!params.enabled) return;
  const uint64_t frame_seed = params.seed ^ (frame_seq * 0xD6E8FEB86659FD93ULL);
  SplitMix64 rng(frame_seed);

  // 1. Directional shutter motion blur during exposure
  apply_fast_directional_motion_blur(
    bgr_img, approx_px_dx * params.blur_scale, approx_px_dy * params.blur_scale);

  // 2. Occasional transient defocus/underexposure degradation frame
  const bool degraded = rng.next_uniform() < params.dropout_prob;
  double gain = std::clamp(rng.next_normal(1.0, params.gain_std), 0.75, 1.25);
  double bias = std::clamp(rng.next_normal(0.0, params.bias_std), -18.0, 18.0);
  if (degraded) {
    cv::GaussianBlur(bgr_img, bgr_img, cv::Size(5, 5), 1.35);
    gain *= 0.78;
    bias -= 6.0;
  }

  // 3. Fused single-pass gain/bias LUT + sensor readout Gaussian noise
  uint8_t lut[256];
  for (int i = 0; i < 256; ++i) {
    const int v = static_cast<int>(std::llround(i * gain + bias));
    lut[i] = static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
  }
  uint8_t * px = bgr_img.data;
  if (!pool.table.empty()) {
    const size_t max_off = pool.table.size() - IMAGE_SIZE;
    const size_t offset = static_cast<size_t>(rng.next_u64() % (max_off + 1));
    const int8_t * nptr = pool.table.data() + offset;
    for (size_t i = 0; i < IMAGE_SIZE; ++i) {
      const int v = static_cast<int>(lut[px[i]]) + static_cast<int>(nptr[i]);
      px[i] = static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
    }
  } else {
    for (size_t i = 0; i < IMAGE_SIZE; ++i) {
      px[i] = lut[px[i]];
    }
  }
}

struct TargetSnapshot
{
  double t_sec;
  auto_aim::Target target;
  double pred_yaw_cmd{0.0};
  bool has_plan{false};
};

struct StopWindow
{
  double t_start;
  std::vector<std::pair<double, double>> speed_samples;  // (dt_from_stop, speed_ekf)
};

}  // namespace

int main(int argc, char ** argv)
{
  std::string config_path =
    "/home/nesc/track_ws/daedalus_sim/eval_client/configs/daedalus_eval.yaml";
  std::string scenario = "baseline_static";
  double duration_sec = 20.0;
  double warmup_sec = 3.0;
  double bullet_speed = 25.0;
  double drain_sec = 0.45;
  int gt_assist = 0;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--config" && i + 1 < argc) {
      config_path = argv[++i];
    } else if (arg == "--scenario" && i + 1 < argc) {
      scenario = argv[++i];
    } else if (arg == "--duration" && i + 1 < argc) {
      duration_sec = std::stod(argv[++i]);
    } else if (arg == "--warmup" && i + 1 < argc) {
      warmup_sec = std::stod(argv[++i]);
    } else if (arg == "--gt-assist" && i + 1 < argc) {
      gt_assist = std::stoi(argv[++i]);
    } else if (arg == "--bullet-speed" && i + 1 < argc) {
      bullet_speed = std::stod(argv[++i]);
    }
  }

  const CameraNoiseParams cam_noise = CameraNoiseParams::from_env();
  NoisePool noise_pool;
  if (cam_noise.enabled) {
    noise_pool.init(cam_noise.seed, cam_noise.pixel_noise_std);
  }
  std::cout << "[DaedalusEval] Connecting to Talos SHM in " << get_shm_dir()
            << " (scenario=" << scenario << ", duration=" << duration_sec
            << "s, warmup=" << warmup_sec << "s, cam_noise=" << (cam_noise.enabled ? "ON" : "OFF")
            << ", seed=" << cam_noise.seed << ")..." << std::endl;

  MappedShm shm;
  if (!map_talos_shm(shm, 45)) {
    std::cerr << "[DaedalusEval] ERROR: Timed out waiting for Talos SHM!" << std::endl;
    return 1;
  }
  std::cout << "[DaedalusEval] Connected to Talos SHM. CameraInfo: "
            << shm.meta->camera_info.width << "x" << shm.meta->camera_info.height
            << " fx=" << shm.meta->camera_info.fx << " fy=" << shm.meta->camera_info.fy
            << " cx=" << shm.meta->camera_info.cx << " cy=" << shm.meta->camera_info.cy
            << std::endl;

  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  const auto & ci = shm.meta->camera_info;
  if (ci.fx > 1.0 && ci.fy > 1.0) {
    cv::Mat K = (cv::Mat_<double>(3, 3) << ci.fx, 0.0, ci.cx, 0.0, ci.fy, ci.cy, 0.0, 0.0, 1.0);
    cv::Mat D = (cv::Mat_<double>(1, 5) << ci.distortion[0], ci.distortion[1], ci.distortion[2],
                 ci.distortion[3], ci.distortion[4]);
    solver.setCameraModel(K, D);
  }

  Eigen::Matrix3d R_cam2gimbal;
  R_cam2gimbal << 0.0, 0.0, 1.0,
                 -1.0, 0.0, 0.0,
                  0.0,-1.0, 0.0;

  PoseMeta last_poses[4]{};
  bool have_poses[4]{false, false, false, false};

  const char * lockstep_init_env = std::getenv("DAEDALUS_LOCKSTEP");
  const bool lockstep_init =
    lockstep_init_env &&
    (std::strcmp(lockstep_init_env, "1") == 0 || std::strcmp(lockstep_init_env, "true") == 0);
  if (!lockstep_init) {
    for (int p = 0; p < 4; ++p) {
      if (auto pm = tb_borrow<PoseTripleBuffer, PoseMeta>(shm.meta->poses[p])) {
        last_poses[p] = *pm;
        have_poses[p] = true;
      }
    }
    tb_borrow<ImageTripleBuffer, ImageMeta>(shm.meta->image);
  }

  cv::Mat rgb_img(IMAGE_HEIGHT, IMAGE_WIDTH, CV_8UC3);
  cv::Mat bgr_img(IMAGE_HEIGHT, IMAGE_WIDTH, CV_8UC3);

  uint64_t t0_ns = 0;
  std::chrono::steady_clock::time_point prev_stamp{};
  bool has_prev_stamp = false;
  auto last_frame_wall = std::chrono::steady_clock::now();

  int total_frames = 0;
  int detected_frames = 0;
  int tracked_frames = 0;
  int eval_frames = 0;
  int eval_detected = 0;
  int eval_tracked = 0;
  int eval_control = 0;
  int eval_fire_cmd = 0;
  int eval_gimbal_blocked = 0;
  double eval_detect_ms_sum = 0.0;
  int gt_sync_mismatches = 0;
  int tracker_reset_count = 0;
  bool prev_eval_had_target = false;
  bool seen_any_eval_target = false;
  bool draining = false;

  bool warmup_captured = false;
  uint32_t warmup_launch = 0;
  uint32_t warmup_accurate = 0;
  uint32_t latest_launch = 0;
  uint32_t latest_accurate = 0;
  float last_valid_yaw_deg = 0.0f;
  float last_valid_pitch_deg = -2.5f;

  // Previous pose for motion blur estimation
  bool has_prev_gimbal_rot = false;
  Eigen::Matrix3d prev_R_gimbal2world = Eigen::Matrix3d::Identity();
  double prev_sim_t = 0.0;

  // Center & 2D velocity metrics
  double pos_err_sq_sum = 0.0;
  double vel_err_sq_sum = 0.0;
  int vel_eval_count = 0;
  double steady_vel_sq_sum = 0.0;
  int steady_vel_count = 0;
  Eigen::Vector2d prev_gt_vel(0.0, 0.0);
  bool has_prev_gt_vel = false;
  double last_vel_change_t = -10.0;

  // 2D sudden-stop & reversal metrics
  std::vector<StopWindow> stop_windows;
  bool in_stop_window = false;
  double stop_window_start_t = -1.0;
  double stop_overshoot_sq_sum = 0.0;
  double stop_overshoot_peak_mm = 0.0;
  int stop_overshoot_count = 0;
  double stop_aim_err_sq_sum = 0.0;
  double stop_aim_err_peak_deg = 0.0;
  int stop_aim_err_count = 0;
  bool in_reverse_window = false;
  double reverse_start_t = -1.0;
  std::vector<std::pair<double, double>> reverse_vel_errs;
  std::vector<double> reverse_settle_times_ms;

  // Variable-spin metrics
  double vyaw_sq_sum = 0.0;
  int vyaw_count = 0;
  std::deque<TargetSnapshot> pred_history;
  std::vector<double> phase_errs_deg;
  double aim_lat_err_sum_m = 0.0;
  int aim_lat_count = 0;
  std::deque<std::pair<double, double>> aim_cmd_history;

  // Real-world gimbal command smoothness & safety metrics
  bool has_prev_cmd_eval = false;
  double prev_cmd_yaw = 0.0;
  double prev_cmd_pitch = 0.0;
  double prev_cmd_yaw_vel = 0.0;
  double prev_cmd_dyaw_sign = 0.0;
  double cmd_yaw_step_sq_sum = 0.0;
  double cmd_pitch_step_sq_sum = 0.0;
  double cmd_yaw_step_peak_deg = 0.0;
  double cmd_pitch_step_peak_deg = 0.0;
  std::vector<double> cmd_yaw_steps_deg;
  double cmd_yaw_vel_sq_sum = 0.0;
  double cmd_yaw_vel_jitter_sq_sum = 0.0;
  double cmd_yaw_acc_sq_sum = 0.0;
  double cmd_yaw_acc_peak = 0.0;
  int cmd_yaw_acc_sat_count = 0;
  int cmd_yaw_acc_over50_count = 0;
  int cmd_step_count = 0;
  int cmd_acc_count = 0;
  int cmd_sign_flip_count = 0;
  double max_off_gt_aim_deg = 0.0;

  double pnp_err_sum_m = 0.0;
  int pnp_samples = 0;
  double z_diff_sum = 0.0;
  double z_diff_sq_sum = 0.0;
  double vz_err_sq_sum = 0.0;
  int gate_fail_count[7] = {0};
  int gate_only_fail_count[7] = {0};
  double eval_hit_prob_sum = 0.0;
  double eval_center_blend_sum = 0.0;
  double eval_start_sim_t = warmup_sec;
  double eval_end_sim_t = warmup_sec;

  const char * lockstep_wall_env = std::getenv("DAEDALUS_LOCKSTEP");
  const bool lockstep_wall =
    lockstep_wall_env &&
    (std::strcmp(lockstep_wall_env, "1") == 0 || std::strcmp(lockstep_wall_env, "true") == 0);
  const char * fixed_dt_env = std::getenv("DAEDALUS_FIXED_DT_MS");
  const double fixed_dt_ms =
    (fixed_dt_env && *fixed_dt_env) ? std::clamp(std::atof(fixed_dt_env), 1.0, 50.0) : 16.667;
  const double rate_scale = std::max(1.0, 16.667 / fixed_dt_ms);
  const double total_wall_limit =
    lockstep_wall ? ((duration_sec + warmup_sec + drain_sec) * 6.0 * rate_scale + 45.0)
                  : (duration_sec + warmup_sec + drain_sec + 15.0);
  const auto loop_start_wall = std::chrono::steady_clock::now();

  while (true) {
    const auto now_wall = std::chrono::steady_clock::now();
    const double wall_elapsed =
      std::chrono::duration<double>(now_wall - loop_start_wall).count();
    if (wall_elapsed > total_wall_limit) {
      std::cerr << "[DaedalusEval] Wall timeout reached." << std::endl;
      break;
    }

    auto img_opt = tb_borrow<ImageTripleBuffer, ImageMeta>(shm.meta->image);
    if (!img_opt) {
      if (std::chrono::duration<double>(now_wall - last_frame_wall).count() > 0.25) {
        for (int p = 0; p < 4; ++p) {
          if (auto pm = tb_borrow<PoseTripleBuffer, PoseMeta>(shm.meta->poses[p])) {
            last_poses[p] = *pm;
            have_poses[p] = true;
          }
        }
      }
      std::this_thread::sleep_for(std::chrono::microseconds(500));
      continue;
    }

    last_frame_wall = now_wall;
    const ImageMeta img_meta = *img_opt;
    // Read GroundTruth & RuntimeState BEFORE consuming poses[0..3] so producer cannot overwrite them
    // until all 4 poses are borrowed by us (synchronized_frame_consumed() barrier).
    const RuntimeState rt_state = shm.meta->runtime_state;
    const GroundTruthBatch gt_batch = shm.meta->ground_truth;

    for (int p = 0; p < 4; ++p) {
      if (auto pm = tb_borrow<PoseTripleBuffer, PoseMeta>(shm.meta->poses[p])) {
        last_poses[p] = *pm;
        have_poses[p] = true;
      }
    }

    if (!have_poses[0] || !have_poses[1] || !have_poses[2] || !have_poses[3]) {
      continue;
    }

    if (img_meta.buffer_id < 3) {
      std::memcpy(
        rgb_img.data, shm.pool + static_cast<size_t>(img_meta.buffer_id) * IMAGE_SIZE, IMAGE_SIZE);
      cv::cvtColor(rgb_img, bgr_img, cv::COLOR_RGB2BGR);
    } else {
      continue;
    }

    if (t0_ns == 0) t0_ns = img_meta.timestamp_ns;
    const double sim_t = static_cast<double>(img_meta.timestamp_ns - t0_ns) * 1e-9;

    std::memcpy(&latest_launch, &rt_state._pad[0], sizeof(uint32_t));
    std::memcpy(&latest_accurate, &rt_state._pad[4], sizeof(uint32_t));

    // Read synchronized GroundTruth for Blue Three infantry
    bool has_gt = false;
    GroundTruthTarget gt_target{};
    for (uint32_t i = 0; i < std::min<uint32_t>(gt_batch.target_count, GROUND_TRUTH_MAX_TARGETS); ++i) {
      if (gt_batch.targets[i].team == 1 && gt_batch.targets[i].armor_label == 3) {
        gt_target = gt_batch.targets[i];
        has_gt = true;
        break;
      }
    }
    float gt_vel[3] = {0.0f, 0.0f, 0.0f};
    if (has_gt) {
      std::memcpy(gt_vel, &gt_target._pad[0], sizeof(gt_vel));
      if (gt_batch.frame_seq != img_meta.seq && sim_t >= warmup_sec && !draining) {
        gt_sync_mismatches++;
      }
    }

    // Update Solver poses
    const PoseMeta & gimbal_pose = last_poses[0];
    const PoseMeta & odom_pose = last_poses[1];
    const PoseMeta & muzzle_pose = last_poses[2];
    const PoseMeta & cam_pose = last_poses[3];

    const Eigen::Vector3d t_gimbal2world(
      odom_pose.position[0], odom_pose.position[1], odom_pose.position[2]);
    const Eigen::Quaterniond q_gimbal2world =
      Eigen::Quaterniond(
        gimbal_pose.quaternion[0], gimbal_pose.quaternion[1], gimbal_pose.quaternion[2],
        gimbal_pose.quaternion[3])
        .normalized();
    const Eigen::Vector3d t_camera2gimbal(
      cam_pose.position[0], cam_pose.position[1], cam_pose.position[2]);
    const Eigen::Vector3d t_muzzle2gimbal(
      muzzle_pose.position[0], muzzle_pose.position[1], muzzle_pose.position[2]);
    const Eigen::Vector3d t_muzzle2world = t_gimbal2world + q_gimbal2world * t_muzzle2gimbal;

    solver.setCameraToGimbal(R_cam2gimbal, t_camera2gimbal);
    solver.setGimbalToWorld(q_gimbal2world, t_gimbal2world);

    // Estimate shutter pixel motion for physical motion blur
    double approx_px_dx = 0.0;
    double approx_px_dy = 0.0;
    const Eigen::Matrix3d R_g2w = q_gimbal2world.toRotationMatrix();
    const double frame_dt = has_prev_gimbal_rot ? std::max(1e-3, sim_t - prev_sim_t) : 0.025;
    if (has_prev_gimbal_rot && cam_noise.enabled && frame_dt < 0.2) {
      const Eigen::Matrix3d dR = prev_R_gimbal2world.transpose() * R_g2w;
      const Eigen::Vector3d d_euler = tools::eulers(dR, 2, 1, 0);
      const double fx = (ci.fx > 1.0) ? ci.fx : 1303.68;
      const double fy = (ci.fy > 1.0) ? ci.fy : 1303.68;
      // Camera X is -gimbal Y, camera Y is -gimbal Z; apparent pixel shift is opposite to camera rot
      approx_px_dx += fx * (d_euler[0] / frame_dt) * cam_noise.exposure_s;
      approx_px_dy += fy * (-d_euler[1] / frame_dt) * cam_noise.exposure_s;
      if (has_gt) {
        const Eigen::Vector3d rel_world(
          gt_target.position[0] - t_gimbal2world.x(),
          gt_target.position[1] - t_gimbal2world.y(),
          gt_target.position[2] - t_gimbal2world.z());
        const double dist = std::max(1.0, rel_world.norm());
        const Eigen::Vector3d v_cam =
          R_cam2gimbal.transpose() * R_g2w.transpose() * Eigen::Vector3d(gt_vel[0], gt_vel[1], gt_vel[2]);
        approx_px_dx += fx * (v_cam.x() / dist) * cam_noise.exposure_s;
        approx_px_dy += fy * (v_cam.y() / dist) * cam_noise.exposure_s;
      }
    }
    prev_R_gimbal2world = R_g2w;
    prev_sim_t = sim_t;
    has_prev_gimbal_rot = true;

    inject_camera_noise(bgr_img, img_meta.seq, cam_noise, noise_pool, approx_px_dx, approx_px_dy);

    // Accurate monotonic capture timestamp in steady_clock (deterministic in DAEDALUS_LOCKSTEP=1)
    static const bool lockstep = []() {
      const char * e = std::getenv("DAEDALUS_LOCKSTEP");
      return e && (std::strcmp(e, "1") == 0 || std::strcmp(e, "true") == 0);
    }();
    static const double infer_delay_ms = []() {
      const char * e = std::getenv("DAEDALUS_INFER_DELAY_MS");
      return e ? std::clamp(std::atof(e), 0.0, 100.0) : 12.0;
    }();
    static const auto lockstep_t0 = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point frame_stamp;
    if (lockstep) {
      frame_stamp =
        lockstep_t0 + std::chrono::microseconds(static_cast<int64_t>(std::llround(sim_t * 1e6)));
    } else {
      const int64_t age_ns =
        static_cast<int64_t>(now_unix_ns()) - static_cast<int64_t>(img_meta.timestamp_ns);
      frame_stamp = std::chrono::steady_clock::now() -
                    std::chrono::nanoseconds(std::max<int64_t>(0, age_ns));
    }
    if (has_prev_stamp && frame_stamp <= prev_stamp) {
      frame_stamp = prev_stamp + std::chrono::microseconds(100);
    }
    prev_stamp = frame_stamp;
    has_prev_stamp = true;

    const auto detect_t0 = std::chrono::steady_clock::now();
    std::list<auto_aim::Armor> armors;
    if (gt_assist && has_gt) {
      const Eigen::Vector3d center_xyz(
        gt_target.position[0], gt_target.position[1], gt_target.position[2]);
      const double center_azim =
        std::atan2(center_xyz.y() - t_gimbal2world.y(), center_xyz.x() - t_gimbal2world.x());
      for (int id = 0; id < 4; ++id) {
        const double angle = tools::limit_rad(gt_target.yaw + id * CV_PI / 2.0);
        if (std::abs(tools::limit_rad(angle - center_azim)) > 62.0 / 57.3) continue;
        const double r = 0.255;
        const Eigen::Vector3d armor_xyz(
          center_xyz.x() - r * std::cos(angle), center_xyz.y() - r * std::sin(angle),
          center_xyz.z());
        auto pts = solver.reproject_armor(
          armor_xyz, angle, auto_aim::ArmorType::small, auto_aim::ArmorName::three);
        const cv::Rect box = cv::boundingRect(pts);
        armors.emplace_back(
          auto_aim::Color::blue, auto_aim::ArmorName::three, auto_aim::ArmorType::small, 0.99f, box,
          pts);
      }
    } else {
      armors = yolo.detect(bgr_img, total_frames);
    }
    const double detect_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - detect_t0).count();

    total_frames++;
    if (!armors.empty()) detected_frames++;

    if (total_frames == 20) {
      cv::imwrite("/home/nesc/track_ws/daedalus_sim/eval_client/diag_frame.png", bgr_img);
    }

    auto targets = tracker.track(armors, frame_stamp, true);
    if (!targets.empty()) tracked_frames++;

    std::optional<auto_aim::Target> opt_target =
      targets.empty() ? std::nullopt : std::optional<auto_aim::Target>(targets.front());
    const Eigen::Vector3d gimbal_ypr = tools::eulers(R_g2w, 2, 1, 0);
    const std::optional<std::chrono::steady_clock::time_point> now_override =
      lockstep ? std::optional<std::chrono::steady_clock::time_point>(
                   frame_stamp + std::chrono::microseconds(
                                   static_cast<int64_t>(std::llround(infer_delay_ms * 1e3))))
               : std::nullopt;
    const auto plan = call_planner_plan(
      planner, opt_target, bullet_speed, t_muzzle2world, Eigen::Vector3d::Zero(), now_override,
      gimbal_ypr[0], gimbal_ypr[1]);

    const bool in_warmup = (sim_t < warmup_sec);
    if (!in_warmup && !draining && sim_t >= warmup_sec + duration_sec) {
      draining = true;
      eval_end_sim_t = sim_t;
    }

    static const uint64_t max_eval_shots = []() -> uint64_t {
      const char * e = std::getenv("DAEDALUS_MAX_EVAL_SHOTS");
      return (e && *e) ? static_cast<uint64_t>(std::max(0, std::atoi(e))) : 0ULL;
    }();
    static bool shot_cap_reached = false;
    static uint64_t last_seen_launch = 0;
    static int inflight_fire_tokens = 0;
    static double last_fire_token_t = -1e9;
    if (!in_warmup && warmup_captured && max_eval_shots > 0) {
      if (latest_launch > last_seen_launch) {
        const uint64_t delta = latest_launch - last_seen_launch;
        inflight_fire_tokens =
          static_cast<int>(std::max<int64_t>(0, static_cast<int64_t>(inflight_fire_tokens) - static_cast<int64_t>(delta)));
        last_seen_launch = latest_launch;
      } else if (inflight_fire_tokens > 0 && (sim_t - last_fire_token_t) > 0.25) {
        // Expire stale token if simulator ignored a fire_advice due to cooldown
        inflight_fire_tokens = 0;
      }
      const uint64_t fired_so_far =
        (latest_launch >= warmup_launch) ? (latest_launch - warmup_launch) : 0ULL;
      if (fired_so_far >= max_eval_shots) {
        shot_cap_reached = true;
      }
    }

    GimbalCmd cmd{};
    cmd.timestamp_ns = img_meta.timestamp_ns;
    std::memset(cmd._pad, 0, sizeof(cmd._pad));
    if (plan.control && !targets.empty()) {
      const Eigen::VectorXd x = targets.front().ekf_x();
      const double dist = (Eigen::Vector3d(x[0], x[2], x[4]) - t_muzzle2world).norm();
      cmd.yaw_deg = static_cast<float>(plan.yaw * 180.0 / M_PI);
      cmd.pitch_deg = static_cast<float>(plan.pitch * 180.0 / M_PI);
      cmd.distance_m = static_cast<float>(dist);
      bool allow_fire = (!in_warmup && !draining && plan.fire && !shot_cap_reached);
      if (allow_fire && max_eval_shots > 0 && warmup_captured) {
        const uint64_t fired_so_far =
          (latest_launch >= warmup_launch) ? (latest_launch - warmup_launch) : 0ULL;
        if (fired_so_far + static_cast<uint64_t>(inflight_fire_tokens) >= max_eval_shots) {
          allow_fire = false;
        } else {
          // Count at most one pending shot per ~0.08s cooldown window
          if (inflight_fire_tokens == 0 || (sim_t - last_fire_token_t) >= 0.08) {
            inflight_fire_tokens++;
            last_fire_token_t = sim_t;
          }
        }
      }
      cmd.fire_advice = allow_fire ? 1 : 0;
      if (allow_fire && has_gt) {
        static const bool dbg_shots = []() {
          const char * e = std::getenv("DAEDALUS_DEBUG_SHOTS");
          return e && (std::strcmp(e, "1") == 0);
        }();
        static int dbg_n = 0;
        if (dbg_shots && dbg_n < 40) {
          const Eigen::Vector3d gt_rel(
            gt_target.position[0] - t_muzzle2world.x(),
            gt_target.position[1] - t_muzzle2world.y(),
            gt_target.position[2] - t_muzzle2world.z());
          const double gt_p_deg = -std::atan2(gt_rel.z(), std::max(0.2, gt_rel.head<2>().norm())) * 57.29578;
          std::fprintf(
            stderr,
            "[SHOT %02d] t=%.2f gt_z=%.3f est_z=%.3f gt_vz=%.2f est_vz=%.2f cmd_p=%.2f fb_p=%.2f gt_p=%.2f hp=%.2f\n",
            dbg_n++, sim_t, gt_target.position[2], x[4], gt_vel[2], x[5],
            cmd.pitch_deg, gimbal_ypr[1] * 57.29578, gt_p_deg,
            get_plan_hit_prob(plan));
        }
      }
      cmd._pad[0] = 0x01;
      const float ff_yaw = plan.yaw_vel;
      const float ff_pitch = plan.pitch_vel;
      std::memcpy(&cmd._pad[3], &ff_yaw, sizeof(float));
      std::memcpy(&cmd._pad[7], &ff_pitch, sizeof(float));
      last_valid_yaw_deg = cmd.yaw_deg;
      last_valid_pitch_deg = cmd.pitch_deg;
    } else {
      cmd.yaw_deg = last_valid_yaw_deg;
      cmd.pitch_deg = last_valid_pitch_deg;
      cmd.distance_m = 3.5f;
      cmd.fire_advice = 0;
    }
    publish_gimbal_cmd(shm.meta->gimbal_cmd, cmd);

    if (in_warmup) {
      if (has_gt) {
        prev_gt_vel = Eigen::Vector2d(gt_vel[0], gt_vel[1]);
        has_prev_gt_vel = true;
      }
      continue;
    }

    if (!warmup_captured) {
      warmup_captured = true;
      eval_start_sim_t = sim_t;
      warmup_launch = latest_launch;
      warmup_accurate = latest_accurate;
    }

    if (draining) {
      if (sim_t >= warmup_sec + duration_sec + drain_sec) {
        break;
      }
      continue;
    }

    eval_frames++;
    eval_detect_ms_sum += detect_ms;
    if (!armors.empty()) eval_detected++;
    if (!targets.empty()) eval_tracked++;
    if (plan.control) {
      eval_control++;
      eval_hit_prob_sum += get_plan_hit_prob(plan);
      eval_center_blend_sum += static_cast<double>(plan.center_blend);
      const uint8_t m = plan.fire_gate_mask;
      for (int b = 0; b < 7; ++b) {
        const uint8_t bit = static_cast<uint8_t>(1u << b);
        if ((m & bit) == 0u) {
          gate_fail_count[b]++;
          if ((m | bit) == 0x7Fu) {
            gate_only_fail_count[b]++;
          }
        }
      }
    }
    if (plan.fire) eval_fire_cmd++;
    if (
      plan.control && ((plan.fire_gate_mask & 0x3Fu) == 0x3Fu) &&
      ((plan.fire_gate_mask & FIRE_GATE_GIMBAL_BIT) == 0u)) {
      eval_gimbal_blocked++;
    }

    if (plan.control) {
      const double cy = static_cast<double>(plan.yaw);
      const double cp = static_cast<double>(plan.pitch);
      const double cyv = static_cast<double>(plan.yaw_vel);
      const double cya = static_cast<double>(plan.yaw_acc);
      cmd_yaw_vel_sq_sum += cyv * cyv;
      cmd_yaw_acc_sq_sum += cya * cya;
      cmd_yaw_acc_peak = std::max(cmd_yaw_acc_peak, std::abs(cya));
      if (std::abs(cya) >= 45.0) cmd_yaw_acc_sat_count++;
      if (std::abs(cya) > 50.5) cmd_yaw_acc_over50_count++;
      cmd_acc_count++;

      if (has_prev_cmd_eval) {
        const double dyaw_rad = tools::limit_rad(cy - prev_cmd_yaw);
        const double dyaw_deg = std::abs(dyaw_rad) * 57.2957795;
        const double dpitch_deg = std::abs(cp - prev_cmd_pitch) * 57.2957795;
        const double dyv_dt = std::abs(cyv - prev_cmd_yaw_vel) / std::max(1e-3, frame_dt);
        cmd_yaw_step_sq_sum += dyaw_deg * dyaw_deg;
        cmd_pitch_step_sq_sum += dpitch_deg * dpitch_deg;
        cmd_yaw_step_peak_deg = std::max(cmd_yaw_step_peak_deg, dyaw_deg);
        cmd_pitch_step_peak_deg = std::max(cmd_pitch_step_peak_deg, dpitch_deg);
        cmd_yaw_steps_deg.push_back(dyaw_deg);
        cmd_yaw_vel_jitter_sq_sum += dyv_dt * dyv_dt;
        cmd_step_count++;

        if (dyaw_deg > 0.05) {
          const double cur_sign = (dyaw_rad > 0.0) ? 1.0 : -1.0;
          if (prev_cmd_dyaw_sign != 0.0 && cur_sign != prev_cmd_dyaw_sign) {
            cmd_sign_flip_count++;
          }
          prev_cmd_dyaw_sign = cur_sign;
        }
      }
      prev_cmd_yaw = cy;
      prev_cmd_pitch = cp;
      prev_cmd_yaw_vel = cyv;
      has_prev_cmd_eval = true;

      if (has_gt) {
        const Eigen::Vector3d gt_rel(
          gt_target.position[0] - t_muzzle2world.x(),
          gt_target.position[1] - t_muzzle2world.y(),
          gt_target.position[2] - t_muzzle2world.z());
        const double gt_yaw = std::atan2(gt_rel.y(), gt_rel.x());
        const double gt_pitch = -std::atan2(gt_rel.z(), std::max(0.2, gt_rel.head<2>().norm()));
        const double off_gt_deg = std::hypot(
          tools::limit_rad(cy - gt_yaw), cp - gt_pitch) * 57.2957795;
        max_off_gt_aim_deg = std::max(max_off_gt_aim_deg, off_gt_deg);
      }
    } else {
      has_prev_cmd_eval = false;
      prev_cmd_dyaw_sign = 0.0;
    }

    const bool has_target_now = !targets.empty();
    if (seen_any_eval_target && prev_eval_had_target && !has_target_now) {
      tracker_reset_count++;
    }
    if (has_target_now) seen_any_eval_target = true;
    prev_eval_had_target = has_target_now;

    if (has_gt && has_target_now) {
      const auto & est = targets.front();
      const Eigen::VectorXd x = est.ekf_x();

      if (!armors.empty()) {
        auto a0 = armors.front();
        solver.solve(a0);
        const Eigen::Vector3d gt_center(
          gt_target.position[0], gt_target.position[1], gt_target.position[2]);
        const double radial_err = std::abs((a0.xyz_in_world - gt_center).head<2>().norm() - x[8]);
        pnp_err_sum_m += radial_err;
        pnp_samples++;
      }

      const double dx = x[0] - gt_target.position[0];
      const double dy = x[2] - gt_target.position[1];
      const double dz = x[4] - gt_target.position[2];
      const double dvz = x[5] - gt_vel[2];
      pos_err_sq_sum += dx * dx + dy * dy;
      z_diff_sum += dz;
      z_diff_sq_sum += dz * dz;
      vz_err_sq_sum += dvz * dvz;

      const Eigen::Vector2d est_vel(x[1], x[3]);
      const Eigen::Vector2d cur_gt_vel(gt_vel[0], gt_vel[1]);
      const Eigen::Vector2d dv = est_vel - cur_gt_vel;
      vel_err_sq_sum += dv.squaredNorm();
      vel_eval_count++;

      const double cur_speed = cur_gt_vel.norm();
      const double est_speed = est_vel.norm();
      const double prev_speed = has_prev_gt_vel ? prev_gt_vel.norm() : cur_speed;
      const double gt_accel =
        has_prev_gt_vel ? std::abs(cur_speed - prev_speed) / std::max(1e-3, frame_dt) : 0.0;
      if (gt_accel > 5.0) {
        last_vel_change_t = sim_t;
      }

      // 2D sudden-stop & reversal detection
      if (has_prev_gt_vel) {
        if (!in_stop_window && prev_speed >= 0.40 && cur_speed < 0.25) {
          in_stop_window = true;
          stop_window_start_t = sim_t;
          stop_windows.push_back(StopWindow{sim_t, {}});
          in_reverse_window = false;
        } else if (cur_speed >= 1.2 && prev_speed < 1.2) {
          in_stop_window = false;
          in_reverse_window = true;
          reverse_start_t = sim_t;
          reverse_vel_errs.clear();
        } else if (
          prev_speed > 0.8 && cur_speed > 0.8 && prev_gt_vel.dot(cur_gt_vel) < 0.0 &&
          !in_reverse_window) {
          in_stop_window = false;
          in_reverse_window = true;
          reverse_start_t = sim_t;
          reverse_vel_errs.clear();
        }
      }

      if (cur_speed > 1.8 && gt_accel < 2.5 && (sim_t - last_vel_change_t) > 0.15) {
        steady_vel_sq_sum += dv.squaredNorm();
        steady_vel_count++;
      }

      if (in_stop_window && cur_speed < 0.25) {
        const double since_stop = sim_t - stop_window_start_t;
        if (!stop_windows.empty()) {
          stop_windows.back().speed_samples.emplace_back(since_stop, est_speed);
        }
        if (since_stop <= 0.30) {
          const double fly_t =
            std::hypot(gt_target.position[0] - t_muzzle2world.x(),
                       gt_target.position[1] - t_muzzle2world.y()) /
            bullet_speed;
          const double pred_x = x[0] + x[1] * fly_t;
          const double pred_y = x[2] + x[3] * fly_t;
          const double overshoot_mm =
            std::hypot(pred_x - gt_target.position[0], pred_y - gt_target.position[1]) * 1e3;
          stop_overshoot_sq_sum += overshoot_mm * overshoot_mm;
          stop_overshoot_peak_mm = std::max(stop_overshoot_peak_mm, overshoot_mm);
          stop_overshoot_count++;

          if (plan.control) {
            const double pred_center_yaw =
              std::atan2(pred_y - t_muzzle2world.y(), pred_x - t_muzzle2world.x());
            const double true_center_yaw = std::atan2(
              gt_target.position[1] - t_muzzle2world.y(),
              gt_target.position[0] - t_muzzle2world.x());
            const double aim_err_deg =
              std::abs(tools::limit_rad(pred_center_yaw - true_center_yaw)) * 57.3;
            stop_aim_err_sq_sum += aim_err_deg * aim_err_deg;
            stop_aim_err_peak_deg = std::max(stop_aim_err_peak_deg, aim_err_deg);
            stop_aim_err_count++;
          }
        }
      } else if (in_stop_window) {
        in_stop_window = false;
      }

      if (in_reverse_window && cur_speed > 1.0) {
        const double since_rev = sim_t - reverse_start_t;
        reverse_vel_errs.emplace_back(since_rev, dv.norm());
        if (since_rev > 0.70) {
          double rev_settle = reverse_vel_errs.back().first * 1e3;
          for (size_t idx = 0; idx < reverse_vel_errs.size(); ++idx) {
            bool ok = true;
            for (size_t j = idx; j < reverse_vel_errs.size(); ++j) {
              if (reverse_vel_errs[j].second > 0.45) {
                ok = false;
                break;
              }
            }
            if (ok) {
              rev_settle = reverse_vel_errs[idx].first * 1e3;
              break;
            }
          }
          reverse_settle_times_ms.push_back(rev_settle);
          in_reverse_window = false;
        }
      }

      prev_gt_vel = cur_gt_vel;
      has_prev_gt_vel = true;

      // Variable-spin metrics
      const double dw = x[7] - gt_target.vyaw;
      vyaw_sq_sum += dw * dw;
      vyaw_count++;

      pred_history.push_back(TargetSnapshot{sim_t, est, plan.target_yaw, plan.control});
      while (!pred_history.empty() && (sim_t - pred_history.front().t_sec) >= 0.140) {
        auto snap = pred_history.front();
        pred_history.pop_front();
        const double dt_pred = sim_t - snap.t_sec;
        if (dt_pred <= 0.170) {
          snap.target.predict(dt_pred);
          const double pred_theta = snap.target.ekf_x()[6];
          double min_phase_err = 1e9;
          for (int q = 0; q < 4; ++q) {
            const double diff =
              std::abs(tools::limit_rad(pred_theta - (gt_target.yaw + q * CV_PI / 2.0))) * 57.3;
            min_phase_err = std::min(min_phase_err, diff);
          }
          phase_errs_deg.push_back(min_phase_err);
        }
      }

      if (plan.control) {
        aim_cmd_history.emplace_back(sim_t, plan.target_yaw);
        const double fly_t =
          std::hypot(gt_target.position[0] - t_muzzle2world.x(),
                     gt_target.position[1] - t_muzzle2world.y()) /
          bullet_speed;
        while (aim_cmd_history.size() > 1 &&
               (sim_t - aim_cmd_history[1].first) >= fly_t) {
          aim_cmd_history.pop_front();
        }
        if (!aim_cmd_history.empty() &&
            std::abs((sim_t - aim_cmd_history.front().first) - fly_t) < 0.03) {
          const double shot_yaw = aim_cmd_history.front().second;
          const double r_true = 0.255;
          double best_lat_err = 1e9;
          const double center_rel_yaw = std::atan2(
            gt_target.position[1] - t_muzzle2world.y(),
            gt_target.position[0] - t_muzzle2world.x());
          for (int id = 0; id < 4; ++id) {
            const double angle = tools::limit_rad(gt_target.yaw + id * CV_PI / 2.0);
            if (std::abs(tools::limit_rad(angle - center_rel_yaw)) > 65.0 / 57.3) continue;
            const double ax = gt_target.position[0] - r_true * std::cos(angle) - t_muzzle2world.x();
            const double ay = gt_target.position[1] - r_true * std::sin(angle) - t_muzzle2world.y();
            const double d = std::hypot(ax, ay);
            const double err_rad = std::abs(tools::limit_rad(shot_yaw - std::atan2(ay, ax)));
            best_lat_err = std::min(best_lat_err, d * std::sin(err_rad));
          }
          if (best_lat_err < 1.0) {
            aim_lat_err_sum_m += best_lat_err;
            aim_lat_count++;
          }
        }
      }
    }
  }

  std::vector<double> stop_settle_ms_list;
  for (auto & sw : stop_windows) {
    if (sw.speed_samples.size() < 8) continue;
    double settle = sw.speed_samples.back().first * 1e3;
    for (size_t i = 0; i < sw.speed_samples.size(); ++i) {
      bool ok = true;
      for (size_t j = i; j < sw.speed_samples.size(); ++j) {
        if (sw.speed_samples[j].second > 0.40) {
          ok = false;
          break;
        }
      }
      if (ok) {
        settle = sw.speed_samples[i].first * 1e3;
        break;
      }
    }
    stop_settle_ms_list.push_back(settle);
  }

  const double mean_stop_settle_ms =
    stop_settle_ms_list.empty()
      ? std::numeric_limits<double>::quiet_NaN()
      : std::accumulate(stop_settle_ms_list.begin(), stop_settle_ms_list.end(), 0.0) /
          stop_settle_ms_list.size();
  const double mean_rev_settle_ms =
    reverse_settle_times_ms.empty()
      ? std::numeric_limits<double>::quiet_NaN()
      : std::accumulate(reverse_settle_times_ms.begin(), reverse_settle_times_ms.end(), 0.0) /
          reverse_settle_times_ms.size();

  double phase_rmse_deg = 0.0;
  double phase_p95_deg = 0.0;
  if (!phase_errs_deg.empty()) {
    double sq = 0.0;
    for (double e : phase_errs_deg) sq += e * e;
    phase_rmse_deg = std::sqrt(sq / phase_errs_deg.size());
    std::sort(phase_errs_deg.begin(), phase_errs_deg.end());
    phase_p95_deg = phase_errs_deg[static_cast<size_t>(0.95 * (phase_errs_deg.size() - 1))];
  }

  double cmd_yaw_step_p99_deg = 0.0;
  if (!cmd_yaw_steps_deg.empty()) {
    std::sort(cmd_yaw_steps_deg.begin(), cmd_yaw_steps_deg.end());
    cmd_yaw_step_p99_deg =
      cmd_yaw_steps_deg[static_cast<size_t>(0.99 * (cmd_yaw_steps_deg.size() - 1))];
  }

  const double eval_dur_actual = std::max(1e-3, eval_end_sim_t - eval_start_sim_t);
  const uint32_t eval_launch =
    (latest_launch >= warmup_launch) ? (latest_launch - warmup_launch) : latest_launch;
  const uint32_t eval_accurate =
    (latest_accurate >= warmup_accurate) ? (latest_accurate - warmup_accurate) : latest_accurate;
  const double eval_hit_rate =
    eval_launch > 0 ? 100.0 * static_cast<double>(eval_accurate) / eval_launch : 0.0;
  const double total_hit_rate =
    latest_launch > 0 ? 100.0 * static_cast<double>(latest_accurate) / latest_launch : 0.0;

  std::cout << std::fixed << std::setprecision(3);
  std::cout << "=== DAEDALUS CLOSED-LOOP EVAL REPORT ===" << std::endl;
  std::cout << "scenario=" << scenario
            << " eval_frames=" << eval_frames
            << " eval_fps=" << (eval_frames / eval_dur_actual)
            << " mean_detect_ms=" << (eval_frames > 0 ? eval_detect_ms_sum / eval_frames : 0.0)
            << " detect_rate=" << (eval_frames > 0 ? 100.0 * eval_detected / eval_frames : 0.0) << "%"
            << " track_rate=" << (eval_frames > 0 ? 100.0 * eval_tracked / eval_frames : 0.0) << "%"
            << " control_rate=" << (eval_frames > 0 ? 100.0 * eval_control / eval_frames : 0.0) << "%"
            << " fire_rate=" << (eval_frames > 0 ? 100.0 * eval_fire_cmd / eval_frames : 0.0) << "%"
            << " gimbal_gate_blocked=" << eval_gimbal_blocked
            << " tracker_reset_count=" << tracker_reset_count
            << " gt_sync_mismatches=" << gt_sync_mismatches
            << std::endl;
  const double z_demean_rmse_mm =
    (vel_eval_count > 0)
      ? std::sqrt(std::max(
          0.0, (z_diff_sq_sum / vel_eval_count) -
                 std::pow(z_diff_sum / vel_eval_count, 2))) *
          1e3
      : 0.0;
  const double vz_rmse_mps =
    (vel_eval_count > 0) ? std::sqrt(vz_err_sq_sum / vel_eval_count) : 0.0;
  std::cout << "pnp_mean_radius_diff_mm="
            << (pnp_samples > 0 ? (pnp_err_sum_m / pnp_samples) * 1e3 : 0.0)
            << " center_pos_rmse_mm="
            << (vel_eval_count > 0 ? std::sqrt(pos_err_sq_sum / vel_eval_count) * 1e3 : 0.0)
            << " vel_rmse_mps="
            << (vel_eval_count > 0 ? std::sqrt(vel_err_sq_sum / vel_eval_count) : 0.0)
            << " z_rmse_mm=" << z_demean_rmse_mm
            << " vz_rmse_mps=" << vz_rmse_mps
            << std::endl;
  std::cout << "physics_eval_shots=" << eval_launch
            << " physics_eval_hits=" << eval_accurate
            << " physics_eval_hit_rate=" << eval_hit_rate << "%"
            << " shots_per_sec=" << (static_cast<double>(eval_launch) / eval_dur_actual)
            << " hits_per_sec=" << (static_cast<double>(eval_accurate) / eval_dur_actual)
            << " (total=" << latest_accurate << "/" << latest_launch << " = " << total_hit_rate
            << "%)" << std::endl;
  std::cout << "sudden_stop_metrics: steady_vy_rmse="
            << (steady_vel_count > 0 ? std::sqrt(steady_vel_sq_sum / steady_vel_count) : 0.0)
            << " m/s, stop_events=" << stop_settle_ms_list.size() << "/" << stop_windows.size()
            << ", stop_settle_ms=" << mean_stop_settle_ms
            << ", stop_overshoot_rms_mm="
            << (stop_overshoot_count > 0 ? std::sqrt(stop_overshoot_sq_sum / stop_overshoot_count) : 0.0)
            << ", stop_overshoot_peak_mm=" << stop_overshoot_peak_mm
            << ", stop_center_aim_rms_deg="
            << (stop_aim_err_count > 0 ? std::sqrt(stop_aim_err_sq_sum / stop_aim_err_count) : 0.0)
            << ", stop_center_aim_peak_deg=" << stop_aim_err_peak_deg
            << ", reverse_settle_ms=" << mean_rev_settle_ms << std::endl;
  std::cout << "variable_spin_metrics: vyaw_rmse="
            << (vyaw_count > 0 ? std::sqrt(vyaw_sq_sum / vyaw_count) : 0.0)
            << " rad/s, pred_140ms_phase_rmse_deg=" << phase_rmse_deg
            << ", pred_140ms_phase_p95_deg=" << phase_p95_deg
            << ", mean_aim_lat_err_mm="
            << (aim_lat_count > 0 ? (aim_lat_err_sum_m / aim_lat_count) * 1e3 : 0.0)
            << std::endl;
  std::cout << "gimbal_stability_metrics: yaw_step_rms_deg="
            << (cmd_step_count > 0 ? std::sqrt(cmd_yaw_step_sq_sum / cmd_step_count) : 0.0)
            << ", yaw_step_p99_deg=" << cmd_yaw_step_p99_deg
            << ", yaw_step_peak_deg=" << cmd_yaw_step_peak_deg
            << ", pitch_step_rms_deg="
            << (cmd_step_count > 0 ? std::sqrt(cmd_pitch_step_sq_sum / cmd_step_count) : 0.0)
            << ", pitch_step_peak_deg=" << cmd_pitch_step_peak_deg
            << ", yaw_vel_rms="
            << (cmd_acc_count > 0 ? std::sqrt(cmd_yaw_vel_sq_sum / cmd_acc_count) : 0.0)
            << ", yaw_vel_jitter="
            << (cmd_step_count > 0 ? std::sqrt(cmd_yaw_vel_jitter_sq_sum / cmd_step_count) : 0.0)
            << ", yaw_acc_rms="
            << (cmd_acc_count > 0 ? std::sqrt(cmd_yaw_acc_sq_sum / cmd_acc_count) : 0.0)
            << ", yaw_acc_peak=" << cmd_yaw_acc_peak
            << ", yaw_acc_sat_pct="
            << (cmd_acc_count > 0 ? 100.0 * cmd_yaw_acc_sat_count / cmd_acc_count : 0.0)
            << "%, yaw_acc_over50=" << cmd_yaw_acc_over50_count
            << ", sign_flip_hz=" << (static_cast<double>(cmd_sign_flip_count) / eval_dur_actual)
            << ", max_off_gt_deg=" << max_off_gt_aim_deg << std::endl;
  {
    const double denom = std::max(1, eval_control);
    std::cout << "fire_gate_breakdown: "
              << "snap=" << (100.0 * gate_fail_count[0] / denom) << "%(" << gate_only_fail_count[0] << ") "
              << "angle=" << (100.0 * gate_fail_count[1] / denom) << "%(" << gate_only_fail_count[1] << ") "
              << "brake=" << (100.0 * gate_fail_count[2] / denom) << "%(" << gate_only_fail_count[2] << ") "
              << "occl=" << (100.0 * gate_fail_count[3] / denom) << "%(" << gate_only_fail_count[3] << ") "
              << "track=" << (100.0 * gate_fail_count[4] / denom) << "%(" << gate_only_fail_count[4] << ") "
              << "armor_hit=" << (100.0 * gate_fail_count[5] / denom) << "%(" << gate_only_fail_count[5] << ") "
              << "gimbal=" << (100.0 * gate_fail_count[6] / denom) << "%(" << gate_only_fail_count[6] << ") "
              << "mean_hit_prob=" << (eval_hit_prob_sum / denom)
              << " mean_center_blend=" << (eval_center_blend_sum / denom)
              << std::endl;
  }

  GimbalCmd stop_cmd{};
  stop_cmd.timestamp_ns = now_unix_ns();
  stop_cmd.distance_m = -1.0f;
  publish_gimbal_cmd(shm.meta->gimbal_cmd, stop_cmd);

  return 0;
}
