#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter.hpp"
#include "srf_engine/topic.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_localization {

// 점 구름만으로 하는 odometry (KISS-ICP 꼴): 지난 프레임들로 쌓은 국소 지도 (odom 좌표 복셀) 에
// 새 프레임을 point-to-plane ICP (6 자유도, Gauss-Newton + Geman-McClure 가중) 로 맞춘다. 노드 없는 순수 계산.
class IcpOdometry {
 public:
  // 다음 장 첫 추정: constant_velocity = 지난 속도 그대로 (KISS-ICP), wheel = 바퀴 odom 상대 이동 + (앞뒤, 돌기) 만 푸는 Kinematic-ICP
  enum class MotionModel { constant_velocity, wheel };
  struct Options {
    double voxel_size = 0.05;       // 국소 지도 복셀 (m). 프레임은 그 반 크기로 넣고 1.5 배로 맞춘다
    double min_range = 0.2;         // 센서에서 이보다 가까운 점은 버린다 (m)
    double max_range = 8.0;          // 이보다 먼 점은 버린다 (m). 먼 벽이 앞뒤 · 돌기를 잡아 준다 (잡음은 시선 평균으로 줄인다)
    double local_map_radius = 10.0;  // 지금 자리에서 이보다 먼 복셀은 지운다 (m). max_range 보다 커야 한다
    int max_iterations = 30;
    double convergence = 1e-4;      // 한 번 고친 양 (|δ|, m · rad) 이 이보다 작으면 멈춘다
    unsigned threads = 0;           // 0 = 코어 수
    double depth_noise = 0.005;     // 깊이 잡음 σ 를 1 m 에서 (m): 거리 z 에서 depth_noise·z² (RealSense D435 꼴). 0 이면 거리와 무관
    double depth_filter_angle = 0.02;  // 같은 시선 (이 각도 칸, rad) 의 점을 먼저 평균낸다 (깊이 잡음 줄이기). 0 = 끔
    bool ground_segmentation = false;  // LeGO-LOAM (Shan & Englot 2018): 바닥 점으로 z · roll · pitch, 나머지로 x · y · yaw 를 두 단계로
    bool flat_floor = false;  // 바닥 단계를 지도 바닥 대신 첫 장의 평평한 바닥 (odom z = 상수) 에 맞춘다 — 중력 기준 (실내 평바닥 가정)
    bool hold_tilt = true;    // 바닥이 안 보인 장: true = z · roll · pitch 를 앞 값 그대로 (LeGO-LOAM · 바퀴 로봇), false = 벽으로 6 자유도 (손에 든 카메라)
    MotionModel motion_model = MotionModel::constant_velocity;
    bool continuous_time = false;  // CT-ICP (Dellenbach et al. 2022): 점마다 시각 (add_frame 의 times) 이 오면 한 장의 시작 · 끝 자세를 같이 풀어 왜곡을 푼다
    std::string device = "auto";  // 짝 찾기를 어디서: auto | cuda | gpu | mps (OpenCL GPU, 그 순서로 찾아 내려간다) | cpu
    bool adaptive_weight = false;  // GenZ-ICP (Lee et al. 2025): 짝마다 평면성으로 점대면 / 점대점을 나누고 평면 짝 비율로 섞는다
    // 안 보이는 방향은 예측을 따른다 (Zhang 2016 의 풀이 다시 맞추기를 확률로 — Hatleskog & Alexis 2024): 헤시안에서 법선 · 점 잡음의 몫을 빼고
    // 남은 정보와 등속 예측을 가중해 풀며, 정보가 약한 방향의 고침은 속도에 조금만 넣는다 (α–β 추적기).
    // ground_segmentation · hold_tilt 와 같이, continuous_time · 바퀴 모델 없이 (그 밖에서는 재 보지 않았다)
    bool solution_remapping = false;
    // Colored ICP (Park et al. 2017): 점 색 (add_frame 의 colors) 의 밝기 차도 맞춘다 — 맨벽 · 복도처럼 모양이 없는 쪽을 벽 · 바닥 무늬가 잡는다.
    // 밝기 (0 – 1) 의 σ, 0 = 끔. continuous_time · 바퀴 모델에서는 안 쓴다
    double color_noise = 0.0;
    // 시작할 때 바닥이 안 보였던 손에 든 카메라: 돌다가 바닥을 연달아 같은 자리에서 보면 그때 odom 을 중력에 맞게 세우고 (높이 · roll · pitch,
    // 처음 센서 자리의 x · y 와 처음 yaw 는 그대로), 그 뒤로는 바닥이 보일 때마다 기울기 · 높이의 밀림을 천천히 고친다. 6 자유도에서만 (ground_segmentation · continuous_time · 바퀴 모델 없이)
    bool level_to_floor = false;
    // 건물의 면으로 기울기를 붙든다: 이번 장의 큰 평면이 수평 (바닥 · 천장 · 책상) 이나 수직 (벽) 에 8° 안이면 그 법선의 기울기 (roll · pitch) 오차를 ICP 와 같이 푼다.
    // 위쪽은 level_to_floor 가 바닥에서 안다 — 같이 켠다. 바닥이 안 보이는 동안 기울기가 밀려 높이가 무너지는 것을 막는다. 비탈 · 기운 벽이 많은 곳에서는 끈다
    bool level_to_planes = false;
    // 최근 장 (열쇠 장) 의 결 있는 점을 이번 장 그림에 비춰 밝기 차를 ICP 와 같이 푼다 (Steinbrücker 2011 · ElasticFusion 의 E = E_icp + w·E_rgb):
    // 맨벽 앞에서 모양이 못 잡는 옆 자리 · 벽 법선 둘레 회전을 영상이 잡는다. color_noise 를 켠 6 자유도에서만 (ground_segmentation · continuous_time · 바퀴 모델 없이)
    bool photometric = false;
    // 자이로 (add_imu) 가 장 사이의 회전을 준다: 첫 추정이자 공분산만큼의 prior 로 ICP 와 같이 푼다. bias · 붙은 각도 · 시각 차도 같이 추정한다.
    // 이동은 재지 않는다 — 안 보이는 쪽의 이동은 지금처럼 속도를 잇는다. 자이로가 없는 장은 끈 것과 같다. 6 자유도에서만
    bool imu_fusion = false;
    double gyro_noise_density = 0.000244;   // rad/s/√Hz
    double gyro_random_walk = 0.000019393;  // rad/s²/√Hz
    // 처음에 자이로의 영점 (bias) 을 얼마나 모르나 (σ, rad/s). 기본은 가만히 든 동안 배운다. 영점을 스스로 빼는 기기 (아이폰) 는 0.0001 로 묶는다:
    // 손 떨림을 영점으로 잘못 배우지 않는다. 대신 진짜 영점이 크면 망친다 (0.01 rad/s 에서 yaw 24 – 30°)
    double gyro_bias_sigma = 0.02;
    // 짝 거르기 (KinectFusion 식 17, Rusinkiewicz & Levoy 2001 §3.4). 이번 장의 면과 지도의 면이 이 각도 (rad) 넘게 다르면 그 짝을 버린다. 0 = 끔. 고운 단계만
    double max_normal_angle = 0.0;
    bool reject_depth_edges = false;  // 앞뒤 물체의 깊이가 갈라지는 가장자리의 점은 맞추기에 안 쓴다 (지도에는 넣는다)
    // photometric: 열쇠 장의 점이 가야 할 화소에 더 가까운 것이 보이면 (앞 물체에 가렸다) 밝기 짝에서 뺀다
    bool photometric_depth_check = false;
    // 최근에 빈 자리로 본 곳에 나타난 점 (걸어 들어온 사람) 은 맞추기에도 지도에도 안 쓴다. 깊이 카메라용 (화각 약 120 x 80 칸), continuous_time 없이
    bool reject_free_space_points = false;
    // 영속도 갱신 (ZUPT, Skog et al. 2010): IMU (자이로 · 가속도) 가 0.5 초 동안 잠잠하면 센서가 멈춘 것이다 — 그 장은 맞추지 않고 자세를 그대로 둔다.
    // 앞에서 얼굴 · 사람이 움직여도 odom 이 끌려가지 않는다. imu_fusion 과 같이, 가속도는 중력이 든 값으로.
    // 떨림 없이 고르게 미끄러지는 것 (레일 · 매끈한 바닥의 로봇) 은 IMU 로는 멈춘 것과 같다: 거기서는 끈다
    bool zero_velocity_update = false;
  };
  // parent_from_child: 회전 (행 우선 3x3) + 이동
  struct Pose {
    std::array<double, 9> rotation{1, 0, 0, 0, 1, 0, 0, 0, 1};
    std::array<double, 3> translation{};
  };

  explicit IcpOdometry(Options options);
  ~IcpOdometry();
  IcpOdometry(const IcpOdometry&) = delete;
  IcpOdometry& operator=(const IcpOdometry&) = delete;

  // points: 센서 좌표의 점, base_from_sensor: 센서가 붙은 자리, stamp: 초.
  // wheel_motion: 지난 장에서 이번 장까지 바퀴 odom 이 잰 base 상대 이동 (motion_model = wheel 일 때 첫 장 다음부터 꼭, 없으면 false).
  // 맞추기에 성공하면 true. 실패하면 예측 자세를 그대로 쓰고 false. 시각이 안 늘면 버리고 false
  // colors: 점마다 색 (rgb). color_noise 가 0 보다 클 때만 쓴다
  // times: 점마다 구름 시각 (stamp = 장 시작) 에서 지난 초 (라이다 드라이버의 "t" · "time"). continuous_time 일 때만 쓴다. pose() 는 장 시작 자세
  bool add_frame(const std::vector<std::array<float, 3>>& points, const Pose& base_from_sensor, double stamp, const Pose* wheel_motion = nullptr,
                 const std::vector<float>* times = nullptr, const std::vector<std::array<std::uint8_t, 3>>* colors = nullptr);
  // imu_fusion: 자이로가 붙은 각도 (base_from_imu, 이동은 안 쓴다) 와 표본 (rad/s, imu 축). 시각은 구름과 같은 시계로, 늘어나는 차례로
  void set_imu_mount(const Pose& base_from_imu);
  // accel: m/s², 중력이 든 값 (REP 145). zero_velocity_update 만 쓴다 — 없으면 (0) 멈췄다고 보지 않는다
  void add_imu(double stamp, const std::array<double, 3>& gyro, const std::array<double, 3>& accel = {});
  [[nodiscard]] bool imu_covers(double stamp) const;        // 이 시각의 장을 자이로로 풀 만큼 표본이 왔다
  struct GyroState {
    std::array<double, 3> bias{};   // rad/s
    std::array<double, 9> mount{};  // base_from_imu
    double late = 0.0;              // s: 표본의 시각이 이만큼 늦다
    bool used = false;              // 마지막 장의 회전을 자이로가 줬다
    bool still = false;             // 가만히 들고 있다고 봤다 (bias 를 배운다)
    double bias_sigma = 0.0;        // rad/s
    bool resting = false;           // zero_velocity_update: 마지막 장은 멈춰 있어 자세를 그대로 뒀다
  };
  [[nodiscard]] GyroState gyro() const;
  [[nodiscard]] const Pose& pose() const;                   // odom_from_base
  // level_to_floor: 마지막 장에서 odom 을 세웠으면 그 변환 (새 odom_from_옛 odom), 아니면 nullptr. 세우기 전에 쌓은 지도는 기울어 있다
  [[nodiscard]] const Pose* leveled() const;
  [[nodiscard]] const std::array<double, 6>& velocity() const;  // base 좌표 [vx, vy, vz, wx, wy, wz] (m/s, rad/s)
  [[nodiscard]] std::size_t map_size() const;               // 국소 지도의 점 수
  [[nodiscard]] int correspondences() const;                // 마지막 프레임에서 짝을 찾은 점 수
  // 마지막 프레임 자세 공분산 (odom 축, [x y z roll pitch yaw] 행 우선 6x6): 헤시안 역행렬 × 잔차².
  // 안 보이는 방향 (복도의 앞뒤 등: 헤시안 고유값이 가장 큰 것의 kDegenerateRatio 배 미만) 은 lost_variance 로 키운다
  [[nodiscard]] const std::array<double, 36>& covariance() const;
  [[nodiscard]] bool degenerate() const;
  [[nodiscard]] const std::string& device() const;          // 고른 장치와 까닭 (예: "cuda (NVIDIA GeForce …)", "cpu (OpenCL 없이 빌드됨)")                    // 마지막 프레임에 안 보이는 방향이 있었다

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// rtabmap_odom icp_odometry / KISS-ICP 흉내: 깊이 카메라 점 구름만으로 odom -> base_frame 을 계속 낸다 (IMU · 바퀴 없음, 손에 든 카메라).
// footprint_frame 을 주면 (REP 120) odom → footprint 는 x · y · yaw 만 (바닥에 내린 자리), 높이 · roll · pitch 는 footprint → base_frame 으로 낸다.
// level_to_floor 로 odom 을 세운 장에는 <이름>/leveled (PoseStamped, 새 odom_from_옛 odom) 를 odom 보다 먼저 한 번 낸다 — 그때까지 쌓은 지도는 기울어 있으니 다시 시작한다.
// enable_imu_fusion: 카메라에 묶은 폰 · IMU 의 자이로 (imu_topic) 가 장 사이의 회전을 준다. 붙은 각도는 tf (base_frame → IMU 의 frame_id) 에서.
//   처음 2 초쯤 가만히 들고 있어야 자이로의 bias 를 배우고 쓰기 시작한다. IMU 가 안 오거나 tf 가 없으면 끈 것과 같이 돈다.
// enable_zero_velocity_update: IMU 가 잠잠한 동안 odom 을 그대로 둔다 (enable_imu_fusion 과 같이).
// 지도 기반 보정 (map -> odom) 은 그 위에서 srf-cartographer 가 한다. 자세는 3D 그대로 낸다 (cartographer 가 2D 로 눌러 쓴다).
class IcpOdometryNode final : public srf_engine::Node {
 public:
  explicit IcpOdometryNode(srf_engine::Context& context, std::string name = "icp_odometry",
                           std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~IcpOdometryNode() override;

  [[nodiscard]] const IcpOdometry::Pose& pose() const { return odometry_->pose(); }
  [[nodiscard]] IcpOdometry::GyroState gyro() const { return odometry_->gyro(); }
  [[nodiscard]] bool gyro_used() const { return gyro_used_; }  // 마지막 장이 자이로로 돌았다 (가만히 들고 bias 를 배우는 때도). 다른 스레드에서 읽어도 된다
  [[nodiscard]] const char* gyro_note() const { return gyro_note_; }  // 마지막 장이 자이로를 썼나, 안 썼으면 까닭. 다른 스레드에서 읽어도 된다
  [[nodiscard]] std::uint64_t frames() const { return frames_; }
  [[nodiscard]] std::uint64_t failures() const { return failures_; }  // ICP 가 실패해 예측을 쓴 프레임 수

 private:
  void on_points(const srf_engine::msgs::PointCloud2& cloud);
  void on_imu(const srf_engine::msgs::Imu& imu);
  void take_imu();  // 쌓인 IMU 를 필터에 넣는다
  void drain();  // 그 시각까지의 IMU 가 온 구름부터 차례로 푼다
  void process(const srf_engine::msgs::PointCloud2& cloud);

  srf_engine::Parameter<std::string> points_topic_;
  srf_engine::Parameter<std::string> odom_frame_;
  srf_engine::Parameter<std::string> base_frame_;
  srf_engine::Parameter<std::string> footprint_frame_;
  srf_engine::Parameter<double> start_height_;
  srf_engine::Parameter<bool> publish_tf_;
  srf_engine::Parameter<double> voxel_size_;
  srf_engine::Parameter<double> min_range_;
  srf_engine::Parameter<double> max_range_;
  srf_engine::Parameter<double> local_map_radius_;
  srf_engine::Parameter<std::int64_t> max_iterations_;
  srf_engine::Parameter<double> convergence_criterion_;
  srf_engine::Parameter<std::int64_t> threads_;
  srf_engine::Parameter<double> depth_noise_;
  srf_engine::Parameter<double> depth_filter_angle_;
  srf_engine::Parameter<bool> ground_segmentation_;
  srf_engine::Parameter<bool> flat_floor_;
  srf_engine::Parameter<bool> hold_tilt_;
  srf_engine::Parameter<bool> adaptive_weight_;
  srf_engine::Parameter<bool> solution_remapping_;
  srf_engine::Parameter<bool> level_to_floor_;
  srf_engine::Parameter<bool> level_to_planes_;
  srf_engine::Parameter<bool> photometric_;
  srf_engine::Parameter<double> max_normal_angle_;
  srf_engine::Parameter<bool> reject_depth_edges_, photometric_depth_check_, reject_free_space_points_;
  srf_engine::Parameter<double> color_noise_;
  srf_engine::Parameter<std::string> motion_model_;
  srf_engine::Parameter<std::string> wheel_odom_topic_;
  srf_engine::Parameter<bool> continuous_time_;
  srf_engine::Parameter<std::string> device_;
  srf_engine::Parameter<bool> enable_imu_fusion_;
  srf_engine::Parameter<std::string> imu_topic_;
  srf_engine::Parameter<double> imu_time_offset_;
  srf_engine::Parameter<bool> enable_zero_velocity_update_;
  srf_engine::Parameter<double> gyro_noise_density_;
  srf_engine::Parameter<double> gyro_random_walk_;
  srf_engine::Parameter<double> gyro_bias_sigma_;

  std::unique_ptr<IcpOdometry> odometry_;
  std::uint64_t frames_ = 0;
  std::uint64_t failures_ = 0;
  std::uint64_t degenerate_ = 0;
  double stamp_ = 0.0;
  srf_tf::Buffer buffer_;
  srf_tf::TransformListener listener_;
  srf_tf::TransformBroadcaster broadcaster_;
  srf_engine::Subscription<srf_engine::msgs::PointCloud2> subscription_;
  srf_engine::Subscription<srf_engine::msgs::Odometry> wheel_subscription_;
  struct ImuBox {
    std::mutex mutex;
    std::deque<srf_engine::msgs::Imu> samples;
  };
  const std::shared_ptr<ImuBox> imu_box_ = std::make_shared<ImuBox>();
  srf_engine::Subscription<srf_engine::msgs::Imu> imu_subscription_, imu_wake_;
  std::deque<srf_engine::msgs::PointCloud2> waiting_;  // enable_imu_fusion: IMU 를 기다리는 구름
  std::string imu_frame_;
  double last_imu_ = -1.0;  // 구름의 시계로
  bool imu_mounted_ = false;
  std::atomic<bool> gyro_used_{false};
  std::atomic<const char*> gyro_note_{"아직 구름을 안 풀었다"};
  IcpOdometry::Pose wheel_pose_;  // 가장 최근 바퀴 odom (odom_from_base)
  IcpOdometry::Pose wheel_last_;  // 지난 장에 쓴 바퀴 odom
  bool wheel_received_ = false;
};

}  // namespace srf_localization
