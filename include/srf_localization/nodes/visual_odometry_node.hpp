#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_localization {

// 카메라 하나의 영상만으로 (또는 IMU 와 같이) 하는 odometry: keyframe 의 특징점을 따라가며 (KLT) 자세와 점의 깊이를 sliding window 로 같이 푼다.
// 영상만으로는 크기를 모른다: 이동과 점은 "처음 장면의 가운데 깊이 = 1" 인 단위이고 미터가 아니다 (scale_known() == false).
// IMU 를 쓰면 (imu_fusion) 사전적분을 같은 최적화에 넣어 미터로 낸다. 크기를 찾기 전에는 scale_known() == false 다. 노드 없는 순수 계산.
class VisualOdometry {
 public:
  struct Options {
    bool imu_fusion = false;
    double gyro_noise_density = 0.000244;   // rad/s/√Hz
    double gyro_random_walk = 0.000019393;  // rad/s²/√Hz
    double accel_noise_density = 0.001862;  // m/s²/√Hz
    double accel_random_walk = 0.003;       // m/s³/√Hz
    double camera_height = 0.0;             // 시작할 때 바닥에서 카메라까지 (m). 0 = 모른다. IMU 없이 크기를 정할 때만
    int max_features = 200;
    int window = 10;                        // keyframe 수
    double keyframe_parallax = 20.0;        // px: 회전을 뺀 시차가 이만큼이면 새 keyframe
  };
  struct Camera {  // 왜곡은 plumb_bob (k1 k2 t1 t2 k3)
    int width = 0, height = 0;
    double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
    std::array<double, 5> distortion{};
  };
  struct Pose {  // parent_from_child
    std::array<double, 9> rotation{1, 0, 0, 0, 1, 0, 0, 0, 1};
    std::array<double, 3> translation{};
  };
  enum class State { starting, tracking, lost };  // starting: 움직임이 모자라 아직 시작하지 못했다
  struct Stats {
    int tracked = 0;           // 이번 장에서 찾아 자세에 맞은 점
    int keyframes = 0;         // 지금까지
    int lost = 0;              // 잃어버린 횟수
    int relocalized = 0;       // 그 가운데 본 곳을 알아보고 이어 간 횟수
    int restarts = 0;          // 못 찾아 새로 시작한 횟수: 앞과 크기 · 자리가 이어지지 않는다
    int scale_breaks = 0;      // 깊이를 아는 점이 모자란 채 이어 간 keyframe (제자리 돌기): 그 앞뒤의 크기가 다를 수 있다
    double scale_sigma = 0.0;  // IMU 로 찾은 크기의 상대 σ (0 = 아직)
    double residual = 0.0;     // IMU 와 영상이 어긋난 정도: 창 비용의 평균 (장마다, IMU 를 쓸 때). 시각 차이 · 묶은 각도가 틀리면 커진다 — 같은 녹화의 설정끼리만 견준다
    bool imu_missing = false;  // 이번 장까지의 IMU 가 끊겼다
    bool gravity_missing = false;  // 가속도에 중력이 없다 (IMU 를 쓸 수 없다)
  };

  explicit VisualOdometry(Options options);
  ~VisualOdometry();
  VisualOdometry(const VisualOdometry&) = delete;
  VisualOdometry& operator=(const VisualOdometry&) = delete;

  void set_camera(const Camera& camera);
  // base_from_camera: 카메라 (광학 좌표) 가 달린 자리. base_from_imu: imu_fusion 일 때
  void set_mount(const Pose& base_from_camera, const Pose& base_from_imu);
  // 가속도는 중력이 든 값 (sensor_msgs/Imu: 가만히 있으면 위로 9.81). 시각은 영상과 같은 시계, 늘어나는 차례로
  void add_imu(double stamp, const std::array<double, 3>& gyro, const std::array<double, 3>& accel);
  // gray: 0 – 255. 자세를 얻었으면 true
  bool add_image(double stamp, const std::uint8_t* gray, int width, int height, int stride);
  void reset();  // 처음부터 (자리도 원점으로)

  [[nodiscard]] State state() const;
  [[nodiscard]] bool scale_known() const;
  [[nodiscard]] const Pose& pose() const;                      // odom_from_base. odom 은 시작할 때의 base (IMU 를 쓰면 위쪽이 중력에 맞는다)
  [[nodiscard]] const std::array<double, 6>& velocity() const;  // base 좌표 [vx vy vz wx wy wz]
  [[nodiscard]] const Stats& stats() const;
  struct Point {
    std::array<float, 3> at;  // odom 좌표
    std::uint8_t gray;
  };
  [[nodiscard]] std::vector<Point> points() const;  // 깊이를 아는 특징점 지도

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// image + camera_info (+ imu) → odom · tf (odom → base_frame) · points (특징점 지도) · 진단. isaac_ros_visual_slam 의 enable_imu_fusion 과 같은 두 가지다.
//   enable_imu_fusion false: 크기를 모른다. odom · tf · points 의 길이는 미터가 아니고, odom 의 자리 공분산은 kUnknownScaleVariance 다.
//   camera_height > 0: 바닥을 찾은 뒤에만 미터로 낸다.
//   enable_imu_fusion true: 크기를 찾은 뒤에만 odom · tf · points 를 낸다. 시작할 때와 다시 시작한 뒤에는 걸음 (빨라졌다 느려졌다) 이 있어야 찾는다.
// 카메라 · IMU 가 달린 자리는 tf_static (영상과 IMU 의 frame_id → base_frame) 에서 읽는다. 잃어버린 동안에는 아무것도 내지 않는다.
class VisualOdometryNode final : public srf_engine::Node {
 public:
  static constexpr double kUnknownScaleVariance = 1e6;

  explicit VisualOdometryNode(srf_engine::Context& context, std::string name = "visual_odometry", std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~VisualOdometryNode() override;

  [[nodiscard]] const VisualOdometry& odometry() const { return *odometry_; }
  [[nodiscard]] std::uint64_t frames() const { return frames_; }  // 푼 영상 수
  [[nodiscard]] double last_milliseconds() const { return last_milliseconds_; }
  [[nodiscard]] double mean_milliseconds() const { return frames_ > 0 ? milliseconds_ / static_cast<double>(frames_) : 0.0; }

 private:
  struct Waiting {
    double stamp;
    int width, height;
    std::vector<std::uint8_t> gray;
  };
  void on_image(const srf_engine::msgs::Image& image);
  void on_camera_info(const srf_engine::msgs::CameraInfo& info);
  void on_imu(const srf_engine::msgs::Imu& imu);
  void start_over(double from, double to);
  void drain();
  void process(const Waiting& image);
  [[nodiscard]] bool wanted() const;
  [[nodiscard]] std::optional<VisualOdometry::Pose> mount(const std::string& frame);
  void publish_points(double stamp);
  void publish_diagnostics();

  srf_engine::Parameter<std::string> image_topic_, camera_info_topic_, imu_topic_, points_topic_;
  srf_engine::Parameter<std::string> odom_frame_, base_frame_;
  srf_engine::Parameter<bool> enable_imu_fusion_, imu_gravity_removed_, publish_tf_;
  srf_engine::Parameter<double> imu_time_offset_, points_period_;

  std::unique_ptr<VisualOdometry> odometry_;
  bool camera_ready_ = false, mounted_ = false;
  std::string camera_frame_, imu_frame_, camera_problem_;
  VisualOdometry::Camera camera_;
  std::deque<Waiting> waiting_;
  double last_imu_ = -1.0, last_stamp_ = -1.0, last_points_ = -1.0;  // 메시지의 시각
  double last_imu_at_ = -1.0, last_image_ = -1.0;                       // 받은 시각
  bool expects_meters_ = false;  // IMU 나 카메라 높이로 크기를 정한다: 알기 전에는 내지 않는다
  std::uint64_t frames_ = 0, images_ = 0;
  double milliseconds_ = 0.0, last_milliseconds_ = 0.0;
  bool announced_scale_ = false;
  VisualOdometry::State announced_ = VisualOdometry::State::starting;
  srf_tf::Buffer buffer_;
  srf_tf::TransformListener listener_;
  srf_tf::TransformBroadcaster broadcaster_;
  srf_engine::Subscription<srf_engine::msgs::Image> image_subscription_;
  srf_engine::Subscription<srf_engine::msgs::CameraInfo> camera_info_subscription_;
  srf_engine::Subscription<srf_engine::msgs::Imu> imu_subscription_;
  srf_engine::Timer diagnostics_timer_;
};

}  // namespace srf_localization
