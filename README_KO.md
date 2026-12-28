[English](README.md) · 한국어

# srf-localization — 로봇이 어디에 있는가: 바퀴 · 점구름 · 영상 odometry와 EKF

**얼마나 왔는지 안다.** 로봇의 odometry를 C++로 만들었다. 바퀴, 깊이 카메라, 보통 카메라 하나 가운데 있는 것으로 재고, EKF가 자이로를 더한다. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-localization).

```mermaid
flowchart LR
    J["바퀴 각도"] --> W["diff_drive_odometry"]
    P["깊이 점구름"] --> I["icp_odometry"]
    C["영상,<br/>렌즈 값"] --> V["visual_odometry"]
    W -- "odom" --> E["ekf"]
    M["IMU"] --> E
    E --> F["odometry/filtered,<br/>odom → base"]
    I --> O["odom,<br/>odom → base"]
    V --> O
```

| 바퀴가 있으면 | 바퀴가 없으면 | 틀린 만큼 적는다 |
|---|---|---|
| 바퀴 각도가 위치가 된다. EKF가 IMU의 자이로를 더해, 바퀴가 미끄러질 때 방향이 덜 틀어진다. | 손에 든 깊이 카메라로도 된다. `icp_odometry`가 점구름을 지난 몇 초의 것에 맞춘다. 카메라 하나로도 되고, IMU는 있어도 없어도 된다. | 무엇을 쟀고 무엇이 실패했는지, 로봇 컴퓨터에서 아직 안 해 본 것은 무엇인지 [잰 값](#잰-값)에 있다. |

## 해 보기: 바퀴가 나를 어디로 데려갔나

두 바퀴가 2초 동안 돈다. 오른쪽이 조금 빠르다. 로봇은 왼쪽으로 돌며 앞으로 간다:

```text
x 0.40 m, y 0.14 m, turned 39 deg
```

```cpp
#include <cstdio>
#include <thread>
#include "srf_localization/nodes/diff_drive_odometry_node.hpp"

int main() {
  srf_engine::Context context;
  // wheels: radius 0.033 m, 0.288 m apart
  srf_localization::DiffDriveOdometryNode odometry(context);
  srf_engine::Node encoders(context, "encoders");
  for (int i = 0; i <= 100; ++i) {  // two seconds, the right wheel a little faster
    const double t = 0.02 * i;
    encoders.publish("joint_states", srf_engine::msgs::JointState{
        {t}, {"wheel_left_joint", "wheel_right_joint"}, {5.0 * t, 8.0 * t}});
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  std::printf("x %.2f m, y %.2f m, turned %.0f deg\n",
              odometry.x(), odometry.y(), odometry.yaw() * 57.2958);
}
```

여기서는 바퀴 값을 지어냈다. 로봇에서는 드라이버가 `joint_states`를 publish한다. [빌드](#빌드)대로 빌드한다.

## 무엇이 들어 있나

> **요약**: **diff_drive_odometry**는 `joint_states`의 바퀴 각도를 적분해 `odom` frame 기준 로봇 pose를 구하고 `odom`(과 `odom → base_footprint` TF)을 publish한다. **icp_odometry**는 같은 일을 깊이 점구름만으로 한다(손에 든 카메라, 바퀴 · IMU 없음 — rtabmap_odom `icp_odometry` / KISS-ICP 와 같은 역할). **visual_odometry**는 카메라 하나의 영상만으로, 또는 IMU 와 같이 한다(isaac_ros_visual_slam / VINS-Mono 와 같은 역할). **ekf**는 바퀴 odometry와 IMU를 확장 칼만 필터(EKF)로 융합해 `odometry/filtered`(와 TF)를 publish한다. ROS 2의 diff_drive odometry, robot_localization의 ekf_node와 같은 역할이다. 지도 기반 보정(`map → odom`)은 [srf-cartographer](https://github.com/dooboostore-robotics/srf-cartographer)가 맡는다.

[srf 패밀리](https://github.com/dooboostore-robotics/srf/blob/main/README_KO.md#srf-패밀리)의 일부다: 정적 라이브러리 하나 `srf_localization`(CMake target `srf_localization::srf_localization`)이며 [srf-engine](https://github.com/dooboostore-robotics/srf-engine)과 [srf-tf](https://github.com/dooboostore-robotics/srf-tf) 위에 만들었다. srf-engine에서 분리되어 나왔다(이전에는 `srf_engine::nodes::DiffDriveOdometry` / `Ekf`). node 이름, parameter, topic, TF는 바뀌지 않았다.

| 헤더 | 내용 |
|---|---|
| `srf_localization/nodes/diff_drive_odometry_node.hpp` | `DiffDriveOdometryNode`, `ODOM_TOPIC_NAME` — [문서](docs/diff_drive_odometry_KO.md) |
| `srf_localization/nodes/ekf_node.hpp` | `EkfNode`, `FILTERED_TOPIC_NAME` — [문서](docs/ekf_KO.md) |
| `srf_localization/nodes/icp_odometry_node.hpp` | `IcpOdometryNode` (node), `IcpOdometry` (알고리즘, node 없음) — [아래](#icp_odometry--점구름만으로-하는-odometry) |
| `srf_localization/nodes/visual_odometry_node.hpp` | `VisualOdometryNode` (node), `VisualOdometry` (알고리즘, node 없음) — [아래](#visual_odometry--카메라-하나로-하는-odometry-imu-는-있어도-없어도) |

## 흐름

로봇 하나에 `odom` 을 내는 것은 하나만 고른다. `icp_odometry` 와 `visual_odometry` 도 IMU 를 받을 수 있고, `ekf` 가 없으면 `diff_drive_odometry` 가 TF 도 낸다. 안의 짜임: [docs/architecture.md](docs/architecture_KO.md) (영어). 속도 · 정확도: [잰 값](#잰-값).

**3D (드론처럼 높이가 있는 로봇)**: `ekf` 에 `two_d_mode: false` 를 주면 (opt-in, 기본 `true` = 지상 로봇, 예전과 같다) odom 의 `z`, `vy`, `vz` (config 자리 2, 7, 8) 도 추정해 `odometry/filtered` 와 TF 에 낸다. 바퀴 odometry 는 2D 그대로 (바퀴로는 높이를 알 수 없다). 지도 기반 `map → odom` 은 srf-cartographer — 여기 `icp_odometry` 는 그것이 고칠 바탕인 `odom → base` 를 끊임없이 낼 뿐이다.

```cpp
#include "srf_localization/nodes/diff_drive_odometry_node.hpp"
#include "srf_localization/nodes/ekf_node.hpp"

auto odometry = std::make_unique<srf_localization::DiffDriveOdometryNode>(context, "diff_drive_odometry",
    std::map<std::string, srf_engine::ParamValue>{{"wheel_radius", 0.033}, {"wheel_separation", 0.16}, {"publish_tf", false}});
auto ekf = std::make_unique<srf_localization::EkfNode>(context);  // odom + imu → odometry/filtered, odom → base_footprint
```

## icp_odometry — 점구름만으로 하는 odometry

바퀴 엔코더도 IMU 도 없는 로봇 (손에 든 카메라) 용: 깊이 점구름을 매 프레임 지난 몇 초의 국소 지도에 맞춰 `odom → base_link` 를 ROS 방식대로 낸다. 그 위에서 srf-cartographer 가 `map → odom` 을 계속 고치므로 odom 이 천천히 흘러도 지도 위 자세는 맞게 남는다.

- **알고리즘** (KISS-ICP 꼴): 시선 깊이 거르기 (같은 `depth_filter_angle` 시선 칸의 점을 거리 중앙값 근처로 먼저 평균낸 뒤 거리로 자른다 — 깊이 잡음은 시선을 따라서만 `depth_noise·z²` 로 커져, 3D 복셀로 평균내면 바닥 · 벽 법선이 카메라 쪽으로 기울어 앞으로 간 만큼을 덜 잰다) → 복셀 줄이기 (`voxel_size/2` 로 줄인 프레임은 지도에 넣고 `1.5·voxel_size` 로 줄인 것을 맞춘다) → 일정 속도 예측 → point-to-plane ICP (6 자유도 Gauss-Newton, Geman-McClure 가중, 최근 결과가 예측에서 벗어난 정도로 정하는 KISS-ICP 적응 문턱). 빨리 돌 때 (~5 Hz 에서 프레임당 10° 넘게) 를 위해 제자리 yaw 후보 (±24°) 를 굵은 지도 (복셀 ×4) 에서 먼저 견주고, 거친 단계 (굵은 지도 → 넓은 이웃) 를 고운 단계 앞에 돌리고, 예측 쪽으로 약하게 당겨 안 보이는 방향 (벽 하나 · 복도) 은 튀지 않고 예측을 따른다. 회전은 odom 원점이 아니라 지금 자세 자리를 중심으로 선형화한다 (원점에서 멀면 회전이 옆걸음으로 바뀌던 문제). 잔차는 원본 · 지도 점의 깊이 잡음 (`depth_noise·z²` 를 법선에 비친 만큼) 으로 가중한다. 법선은 국소 지도 이웃의 역분산 PCA, 꽉 찬 복셀은 가장 흔들린 점을 바꾼다. 국소 지도는 `odom` 좌표 복셀 해시 (복셀당 20 점까지), `local_map_radius` 밖 복셀은 지운다.
- **실패**: 짝이 30 개보다 적거나 평균 잔차가 예상 모델 오차보다 크면 그 프레임은 예측을 쓰고 (공분산 1.0), 실패한 장마다 속도를 반으로 줄이고 (손에 든 카메라가 계속 돌지 않게) 가끔 경고를 남긴다. 발행은 멈추지 않는다.
- **공분산**: 자세 공분산 = 헤시안 역 × 잔차² 를 고유 방향마다 (회전은 평균 거리를 팔로 곱해 단위를 맞춘다). 고유값이 가장 큰 것의 1e-3 배 미만인 방향 (복도 앞뒤, 맨벽) 은 1.0 으로 키우고 `degenerate()` 를 세운다 (가끔 경고). 그 방향은 예측을 따른다.
  잡음을 뺀 풀이 다시 맞추기 (`solution_remapping`, 기본 끔 — `ground_segmentation` · `hold_tilt` 와 같이, `continuous_time` · 바퀴 모델 없이. 다른 짝은 노드가 거절한다): 위의 고유값 기준은 맨벽을 놓친다 — 잡음 섞인 법선만으로도 벽을 따라가는 방향의 고유값이 가장 큰 것의 1e-2 배쯤 나온다. 그래서 헤시안에 든 잡음의 기댓값 Σ (복셀 PCA 의 법선 분산 λ3 / (N·λ2), 시선 방향 점 잡음 — Hatleskog & Alexis 2024) 를 같이 쌓고, Σ 로 희게 한 공간에서 방향마다 정보 / 잡음 비에서 2 를 빼고 0 아래는 0 으로 한다 (잰 값: 맨벽 방향 1.1 – 2.6, 진짜 모양 4 이상). 남은 정보와 등속 예측 (손의 가속 2 m/s², 5 rad/s²) 을 가중해 푼다. 속도에는 고침의 β/α 만 넣는다 (α–β 추적기, Kalata 1984) — 약한 방향의 흔들림이 속도가 되어 자리를 끌고 가지 않는다. 정보가 없는 방향은 마지막으로 잰 속도를 지킨다: 거기서 걷기 시작하거나 멈추는 것은 색 없이는 모른다.
- **색** (`color_noise`, 기본 끔 — Colored ICP, Park et al., ICCV 2017): 구름의 `rgb` 밝기도 맞춘다. 복셀마다 밝기 평면 (면 안 기울기 d) 을 맞추고, 잔차 (light + d·(p − middle) − C(p)) / |d| 를 d 방향의 point-to-plane 잔차처럼 쓴다 (σ = `color_noise`/|d|). 3σ 넘는 기울기만 쓰고, 장마다 달라지는 밝기 전체 (자동 노출) 는 소거하고, 바닥 점도 쓰고, 굵은 지도로 더 멀리서 끌어온다. 무늬가 있는 복도 · 맨벽은 이것이 잰다. 무늬도 없는 벽은 여전히 못 잰다. `rgb` 0 은 검정이 아니라 색이 없다는 뜻이다 (색 화각 밖의 깊이 점, realsense-srf `pointcloud.allow_no_texture_points`): 모양만 쓰고, 밝기는 색 있는 점끼리만 평균낸다.
- **늦게 본 바닥으로 세우기** (`level_to_floor`, 기본 끔 — 6 자유도에서만: `ground_segmentation` · `continuous_time` · 바퀴 모델과 같이 켜면 노드가 거절한다. 한 층 실내용): 시작할 때 바닥이 안 보이면 odom 은 장착 TF 가 말하는 대로 (예: 수평 · 1.3 m) 시작한다. 0.1 s 마다 이번 장의 점과 굵은 지도의 면 법선으로 바닥 평면을 찾는다 — 센서 아래 0.9 – 2.2 m, 4 m 안에서 보이는 점의 10 % 이상, 좁은 쪽 퍼짐 0.25 m 이상, 60° 넘게 숙이거나 옆으로 25° 넘게 기울지 않았고, 이번 장 · 쌓인 지도에 그 아래가 2 % 이하. 연달아 여섯 번 (2° · 5 cm 안) 같으면 odom 을 한 번 세운다: 높이 · roll · pitch 는 바닥으로, 처음 센서 자리의 x · y 와 처음 yaw 는 그대로. ICP 의 지도 · 자세 · 속도는 처음 좌표에 그대로 두고 내보내는 자세에만 변환을 곱하므로 맞추기가 끊기지 않는다. 그 장에 `<이름>/leveled` (PoseStamped, 새 odom_from_옛 odom) 를 odom 보다 먼저 낸다 — 그때까지 쌓은 지도는 기울어 있으니 받는 쪽이 새로 시작한다. 그 뒤로는 바닥이 보일 때마다 기울기 · 높이의 밀림을 천천히 (시정수 2 s) 고친다. 지금까지 아는 위쪽에서 45° 넘게 기운 면도 바닥이 아니다 (숙이고 시작한 카메라가 고개를 들면 앞의 벽이 바닥 자리에 온다). 0.9 m 아래를 안 보는 까닭: 선 자세에서 책상 면 (0.72 m) 이 0.64 – 0.88 m 아래로 보인다 (실물 녹화). 앉거나 쪼그려 카메라가 0.9 m 보다 낮으면 세우지 않는다.
- **건물의 면으로 기울기 붙들기** (`level_to_planes`, 기본 끔 — 위쪽을 아는 `level_to_floor` 와 같이 켠다): 장마다 큰 평면을 찾아 수평 (바닥 · 천장 · 책상) 이나 수직 (벽) 에 8° 안이면 그 법선의 기울기 오차 (roll · pitch 만, 높이는 아니다) 를 ICP 최소제곱에 더한다. 세기는 같은 점들을 지도에 맞출 때와 같다. `level_to_floor` 만으로는 내보내는 자세만 고쳐, 바닥이 안 보이는 동안 ICP 의 지도는 휜 채로 남는다. 기운 벽 · 비탈이 있는 곳에서는 끈다.
- **영상 맞추기** (`photometric`, 기본 끔 — `color_noise` 를 켠 6 자유도에서만: `ground_segmentation` · `continuous_time` · 바퀴 모델과 같이 켜면 노드가 거절한다): 최근 열쇠 장 (0.15 m · 8° 움직이면 바꾼다) 의 결 있는 점을 이번 구름으로 그린 작은 밝기 그림에 비춰, 그 차이를 ICP 최소제곱에 더한다 (Steinbrücker et al. 2011, ElasticFusion 의 E = E_icp + w·E_rgb). 노출의 배율과 덧셈은 소거한다 (DSO) — 배율을 안 지우면 자동 노출을 움직임으로 안다. 전체 크기는 ICP 와 같게 묶어, 모양이 보는 것은 모양이, 못 보는 것 (맨벽 앞의 옆 자리 · 벽 법선 둘레 회전) 은 영상이 정한다. `rgb` 0 인 점 (색 화각 밖) 은 그리지 않는다. 알려진 한계: 제자리에서 빨리 돌면 (약 130°/s) 번진 영상이 자리를 몇 cm 옆으로 끈다.
- **자이로** (`enable_imu_fusion`, 기본 끔 — 6 자유도에서만: `ground_segmentation` · `solution_remapping` · `continuous_time` · 바퀴 모델과 같이 켜면 노드가 거절한다): 카메라에 단단히 묶은 폰 · IMU 가 장 사이의 회전을 준다. 자이로를 사전적분해 (Forster et al. 2017, `visual_odometry` 와 같은 코드) 그 공분산만큼의 prior 로 ICP 최소제곱에 넣고, ICP 의 정보에서는 예상 잡음을 뺀다 (FAST-LIO, Xu & Zhang 2021). 자이로의 bias · 붙은 각도 · 시각 차도 같이 추정하니 각도 5° · 시각 20 ms 쯤 틀려도 된다. bias 는 주로 가만히 있을 때 배운다: **시작할 때 2 – 5 초 가만히 든다**. 그 전에는 자이로 없이 돈다. 자이로는 이동을 재지 못한다: 맨벽을 따라가는 쪽은 속도를 잇다가 차츰 줄이고, 그 방향의 공분산이 자라며 `degenerate()` 가 켜진다. 가속도는 쓰지 않는다. IMU 가 끊긴 장은 끈 것과 같이 푼다. 구름이 푸는 것보다 빨리 와 밀려도 IMU 는 따로 받는다. 지금 쓰고 있는지, 안 쓰면 그 까닭은 `IcpOdometryNode::gyro_note()` 가 말한다.
- **영속도** (`enable_zero_velocity_update`, 기본 끔, `enable_imu_fusion` 과 같이): 자이로와 가속도계가 0.5 초 동안 잠잠하면, 앞에서 무엇이 움직이든 센서는 멈춘 것이다 (ZUPT, Skog et al. 2010). 그 장은 맞추지 않고 자세와 `level_to_floor` 의 바닥 보정을 그대로 둔다. 내려놓은 폰 · 카메라 앞에서 사람이 움직일 때 쓴다. 합성한 방에서 1 m 앞에 얼굴만 한 상자가 흔들릴 때, 서 있는 카메라가 끄면 4 cm 끌려가고 켜면 0 이었다. 손에 들면 떨림이 문턱을 넘어 붙들지 않는다. 떨림 없이 고르게 미끄러지는 것 (레일, 매끈한 바닥의 로봇) 은 IMU 로는 멈춘 것과 같다: 거기서는 끈다. 가속도에는 중력이 들어 있어야 한다 (REP 145).
- **발밑 프레임** (`footprint_frame`, 기본 "" = 끔 — REP 120): `base_link` 를 바닥 (odom z = 0) 에 내린 자리를 낸다. `odom → footprint_frame` 은 x · y · yaw 만, 높이 · roll · pitch 는 `footprint_frame → base_frame` (둘 다 매 장, 같은 시각), `odom` 토픽도 footprint 다. 끄고 바닥의 프레임을 `base_frame` 으로 주면 그 점이 카메라와 한 몸으로 돌아, 손에 든 카메라를 제자리에서 18° 숙이기만 해도 발밑이 0.35 m 움직였다 (실물 녹화. 켜면 0.03 m). `start_height` 는 시작할 때 `base_frame` 의 바닥 위 높이다. 바퀴 로봇처럼 `footprint → base_link` 가 고정 TF 로 이미 있으면 켜지 않는다 (부모가 겹친다).
- **바닥 두 단계** (`ground_segmentation`, 기본 끔 — LeGO-LOAM, Shan & Englot, IROS 2018): 점을 예측한 중력으로 세워 방위 × 고도 격자 (라이다의 열 × 링, 칸 = `depth_filter_angle`) 에 놓고, 수평선 아래에서 고도가 이웃한 두 점을 잇는 기울기가 10° 안이면 바닥. 1 단계는 바닥 점을 위를 보는 지도 칸에 point-to-plane 으로 맞춰 [z, roll, pitch] 만, 2 단계는 나머지 (벽 · 모서리) 로 [x, y, yaw] 만 푼다. 바닥 짝이 100 개보다 적은 장은 1 단계를 건너뛴다: `hold_tilt` = `true` 면 z · roll · pitch 를 앞 장 값 그대로 (LeGO-LOAM, 로봇 · 손이 안 기우는 시뮬), `false` 면 2 단계가 여섯을 다 푼다 (손에 든 카메라는 벽만 보는 동안에도 기운다). `flat_floor` 는 1 단계를 지도 대신 평평한 바닥 하나 (odom z = 첫 장 바닥 높이, 그보다 15 cm 넘게 뜬 수평면은 뺀다) 에 맞춘다 — 한 층 실내용 중력 기준.
- **적응 가중** (`adaptive_weight`, 기본 끔 — GenZ-ICP, Lee et al., RA-L 2025): 짝마다 지도 칸의 평면성 λ3 / (λ1 + λ2 + λ3) < 0.1 이면 point-to-plane, 아니면 point-to-point (3D 잔차, J = [I, −[p − t]×]), 두 정규방정식을 α = 평면 짝 / 전체 로 섞는다. 사무실 시뮬에서는 point-to-plane 만보다 나빠서 (벽이 거의 다 평면) 꺼 두었다.
- **바퀴 운동 모델** (`motion_model: wheel` + `wheel_odom_topic` — Kinematic-ICP, Guadagnino et al., ICRA 2025): 첫 추정 = 지난 자세 × 바퀴 odom 상대 이동, 로봇 좌표 앞으로 d 와 yaw θ 둘만 푼다 (외바퀴 호 (d·sinθ/θ, d·(1−cosθ)/θ, θ)). d 는 β = 1 / 바퀴 추정에서의 평균 잔차² 로 바퀴 쪽에 붙든다 (Ω = diag(β, 0), 정규방정식은 N 으로 나눔). 깊이 카메라처럼 잔차가 작으면 β 가 커서 앞뒤 거리는 바퀴를 따르고 yaw 는 ICP 가 고친다 (단위 시험: 바퀴 yaw 오차 3° → 0.3°, 복도에서 앞뒤는 바퀴 그대로).
- **연속 시간** (`continuous_time`, 기본 끔 — CT-ICP, Dellenbach et al., ICRA 2022): 점구름에 점마다 시각 (`t` · `time`, `header.stamp` = 장 시작에서 지난 초. Ouster UINT32 ns 도 읽는다) 이 있으면 장의 시작 · 끝 자세 (12 자유도) 를 같이 푼다. 점마다 그 시각으로 보간한 자세 (회전 slerp, 이동 선형), 야코비안 [(1−α)·J, α·J]. 장 사이: 이어짐 β·|t_begin − 지난 t_end|², 회전 이어짐 β·|log(R_begin 지난 R_endᵀ)|², 등속 β·|(t_end − t_begin) − 지난 (t_end − t_begin)|², β = 0.001 × 짝 수 (CT-ICP 기본값, 회전은 손에 든 설정값). 지도에는 왜곡을 푼 점을 넣고 `pose()` · `odom` 은 장 시작 자세. 시각 필드가 없으면 한 자세로 맞춘다 (경고). 라이다 설정은 명시적으로: `depth_filter_angle: 0`, `depth_noise: 0`, 더 큰 `voxel_size` (줄 사이가 넓다). `ground_segmentation` 도 켜면 LeGO-LOAM 1 단계가 CT 뒤에 돈다: 바닥은 왜곡을 푼 점 (솎기 전) 에서 고르고, [z, roll, pitch] 보정 D 를 두 자세에 똑같이 (D·T_begin, D·T_end — 장 안 움직임 = 왜곡 풀기는 그대로). 2 단계는 CT 그대로. 벤치 라이다 녹화에서 CT 만보다 낫지 않았으니 (정확도 참고) 재 보기 전에는 라이다에서 끈다.
- **3D**: 손의 움직임 그대로 6 자유도를 추적해 낸다. 2D 로 누르는 것은 cartographer 가 한다.
- **스레드**: 짝 찾기 + 쌓기를 늘 떠 있는 일꾼들이 인덱스 구간으로 나눠 돈다 (`accumulate()`).
- **GPU** (`device`, 기본 `auto`): 가장 가까운 지도 점 찾기 (3×3×3 · 5×5×5 복셀 훑기, 라이다 · RealSense 프로파일에서 정합 시간의 65–85 %) 를 OpenCL 커널로, 점 하나에 work-item 하나. 장치는 cuda → gpu → mps 순서의 첫 장치 (srf-engine `select_opencl_device`). 찾기는 float 로, float 거리로는 cpu 처럼 못 가르는 점 (오차 한도 안에 맞수 · gate 경계 · 복셀 경계에 붙은 점 — 점의 ~1–2 %) 은 못 가름으로 돌려주고 cpu 가 그 점만 double 로 다시 찾는다. 그래서 짝은 늘 cpu 와 같다. 잔차 · 가중 · JᵀWJ 합은 cpu 가 같은 double 코드로 내니 자세가 `device: cpu` 와 비트까지 같다. (예전에는 float 짝을 그대로 써서, 깨지기 쉬운 장에서 드물게 갈린 짝 하나가 라이다 odom 을 갈라 놓았다 — 사무실 라이다 CT 밀림 0.6 % → 2.6 %.) 두 지도 (고운 · 굵은) 는 GPU 에 그대로 두고 (열린 주소 해시 + 칸마다 고정 20 점 자리) 장마다 `update_map` 이 바꾼 · 지운 칸만 흩뿌려 쓴다. 단위 시험과 300 장 재생 (RealSense + 바닥 나누기, 라이다 CT 복셀 0.05 · 0.1): cpu 와 GPU 자세 차가 모든 장에서 정확히 0. 바뀐 칸만 올리기 대 장마다 전부 다시 올리기: 지도 반지름 4–5 m (칸이 지워지고 다시 들어온다) 로 400 장 자세가 같다. 고른 장치와 까닭은 시작할 때 로그 (`ICP odom: 짝 찾기 장치 cuda (…)`). srf-engine 이 OpenCL 을 찾았을 때만 빌드 (`SRF_ENGINE_HAS_OPENCL`), 아니면 · GPU 가 없으면 · 커널 빌드가 안 되면 cpu.
- **정확도** (2026-12-23 까지 잰 값, rgbd-slam 시뮬, 손에 든 RealSense, seed 42, 녹화한 점구름을 재생해 odom 과 진실 비교): 120 m / 300 s 에서 끝 오차 0.4–1.3 %, 최악 ≤ 1.8 m (~9 Hz · ~4.5 Hz). 기본 설정은 기울기가 14° 까지 · z 가 ~0.7 m 까지 흐르고, `ground_segmentation` 을 켜면 비슷한 끝 오차로 기울기 ≤ 3.4°, z ≤ 0.4 m. ~3 Hz 에서는 아직 돌 때 깨진다. 손에 든 3D 라이다 (Mid-360 꼴, 50–65 m): 끝 오차 0.2–0.4 %, `continuous_time` 이 큰 실패 하나를 없앤다 (복셀 0.2, 1.2 m/s: 13 % → 0.6 %) · 복셀 0.1 최악 오차를 줄인다 (0.75 → 0.31 m). 대신 기울기가 더 흔들리고 (10° 까지) 한 자세로도 잘 맞는 곳에선 나을 게 없다. CT 에 `ground_segmentation` 을 더하면: 시뮬 lidar2 z 오차 최대 1.57 → 0.08 m · 기울기 최대 9.9 → 3.7° (끝 오차는 같다), lidar1 은 그대로. 벤치 녹화 (사무실 · 코워킹 손에 든 라이다, cartographer 와 함께) 에서 odom z 최대 0.21 → 0.07 m (사무실) 이지만 사무실 odom 밀림 0.56 → 6.1 % (코워킹은 둘 다 0.05 %) — 모두 보면 낫지 않다.
- **비용** (24 코어 노트북, Release, CPU): 단위 시험에서 424x240 점구름 (~92k 점) 한 장에 평균 14 – 18 ms, 최악 18 – 37 ms. 다른 일이 도는 동안 잰 것이고 (load average 14 – 16, 2026-12-24), 부하가 25 로 오르면 평균 30 – 37 ms. 실물 D435 녹화 셋 (2026-12-23) 을 30 fps 박자로 (칸 4 cm, 6 자유도, 색, 일꾼 12, load 5–9): 중앙 10–15 ms, 95 % 19–22 ms. 이웃 칸은 가까운 것부터 보고, 이미 찾은 점보다 가까울 수 없는 칸은 안 연다 (27 · 125 칸을 다 본 것과 짝이 같다).
  CPU 대 GPU (2026-12-23 까지 잰 값, RTX 5060 Laptop, 시뮬 300 장 재생, 장당 ms, 두 쪽 자세가 같다. 한가할 때 = load average 1.5–4, "4 코어" = `taskset` 으로 4 코어에 묶고 일꾼은 기본 24, 부하 3–11):

  | 점구름 | cpu 한가 | GPU 한가 | cpu 4 코어 | GPU 4 코어 |
  |---|---|---|---|---|
  | RealSense, `ground_segmentation` | 25.6 | 24.2 | 16.8 | 13.5 |
  | 라이다 CT, 복셀 0.05 | 53.8 | 65.8 | 116.7 | 47.8 |
  | 라이다 CT, 복셀 0.1 | 25.4 | 42.6 | 45.2 | 20.4 |
  | 라이다 CT, 복셀 0.2 | 10.3 | 15.1 | 14.4 | 9.6 |

  한가한 24 코어에서는 cpu 가 같거나 빠르다 (커널 앞뒤 cpu 일 — 점 옮기기 · 못 가른 점 다시 찾기 · 합 — 은 어느 쪽이든 모든 일꾼이 한다). cpu 가 묶이거나 바쁘면 GPU 가 1.2–2.4 배 빠르고, cpu 로는 못 따라가는 라이다 10 Hz (< 100 ms) 를 따라간다 (복셀 0.05: cpu 117 ms). 바쁘거나 작은 cpu 면 `device: auto`, 한가한 다코어면 `cpu`.

| 방향 | 이름 | 타입 | 설명 |
|---|---|---|---|
| 입력 | `points_topic` (기본 `camera/depth/color/points`) | `sensor_msgs/PointCloud2` | 카메라 좌표 깊이 점구름 (x · y · z FLOAT32), `QOS_SENSOR_DATA` |
| 입력 | `tf_static` / `tf` | `tf2_msgs/TFMessage` | `base_frame → 점구름 frame` (robot_state_publisher). 없으면 그 프레임은 경고와 함께 버린다 |
| 입력 | `wheel_odom_topic` (`motion_model: wheel` 일 때만) | `nav_msgs/Odometry` | 바퀴 odom. 점구름 사이 상대 이동이 첫 추정. 첫 메시지 전 점구름은 버린다 |
| 입력 | `imu_topic` (`enable_imu_fusion` 일 때만) | `sensor_msgs/Imu` | 자이로. 구름이 이것을 기다린다, 많아야 구름 5 장이나 0.3 초 |
| 출력 | `odom` | `nav_msgs/Odometry` | `frame_id` = `odom_frame`, `child_frame_id` = `base_frame` (`footprint_frame` 을 정하면 그것), twist 는 자식 frame 기준 |
| 출력 | `tf` | `tf2_msgs/TFMessage` | `odom_frame → base_frame` (`publish_tf` 일 때). `footprint_frame` 을 정하면 `odom_frame → footprint_frame → base_frame` |
| 출력 | `<이름>/leveled` (`level_to_floor` 일 때만) | `geometry_msgs/PoseStamped` | odom 을 세울 때 한 번: 옛 odom 에서 본 새 odom |

| 파라미터 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `points_topic` | string | `"camera/depth/color/points"` | 입력 점구름 토픽 (읽기 전용) |
| `odom_frame` | string | `"odom"` | 부모 frame |
| `base_frame` | string | `"base_link"` | 자식 frame |
| `footprint_frame` | string | `""` | 바닥에 내린 프레임 (예: `base_footprint`) — `odom → footprint` 는 x · y · yaw, 나머지는 `footprint → base_frame`. `""` = 끔 (읽기 전용) |
| `start_height` | double | `0.0` | 시작할 때 `base_frame` 의 바닥 위 높이 (m) (읽기 전용) |
| `publish_tf` | bool | `true` | `odom → base_frame` 를 낼지 (EKF 가 내면 `false`) |
| `voxel_size` | double | `0.05` | 국소 지도 복셀 (m), > 0 (읽기 전용) |
| `min_range` / `max_range` | double | `0.2` / `8.0` | 센서에서 이보다 가깝거나 먼 점은 버린다 (m) (읽기 전용). 먼 벽이 앞뒤 · 돌기를 잰다 |
| `local_map_radius` | double | `10.0` | 지금 자세에서 이보다 먼 지도 복셀은 지운다 (m) (읽기 전용) |
| `max_iterations` | int | `30` | 단계마다 Gauss-Newton 반복 수 (읽기 전용) |
| `convergence_criterion` | double | `1e-4` | 한 번 고친 양 `\|δ\|` (m · rad) 이 이보다 작으면 멈춘다 (읽기 전용) |
| `threads` | int | `0` | 일꾼 스레드 수, `0` = 모든 코어 (읽기 전용) |
| `depth_noise` | double | `0.005` | 1 m 에서 깊이 잡음 σ (m), σ = `depth_noise·z²` (RealSense D435). `0` = 거리와 무관 (읽기 전용) |
| `depth_filter_angle` | double | `0.02` | 먼저 평균낼 시선 칸 (rad), `0` = 끔 (읽기 전용) |
| `ground_segmentation` | bool | `false` | LeGO-LOAM 두 단계: 바닥 → z · roll · pitch, 나머지 → x · y · yaw (읽기 전용) |
| `hold_tilt` | bool | `true` | 바닥이 안 보일 때 z · roll · pitch 를 앞 값 그대로 (`true`) 또는 벽으로 푼다 (`false`, 손에 듦) (읽기 전용) |
| `flat_floor` | bool | `false` | 1 단계를 지도 대신 평평한 바닥 하나 (첫 장 바닥 높이) 에. `ground_segmentation` 과 같이 (읽기 전용) |
| `adaptive_weight` | bool | `false` | GenZ-ICP: 평면성으로 point-to-plane / point-to-point 섞기 (읽기 전용) |
| `solution_remapping` | bool | `false` | 헤시안에서 예상 잡음을 빼고 남은 정보와 등속 예측을 가중, 속도는 α–β 추적기. `ground_segmentation` · `hold_tilt` 필요 (읽기 전용) |
| `level_to_floor` | bool | `false` | 돌다가 바닥이 보이면 odom 을 중력에 맞게 세우고 (`<이름>/leveled` 를 낸다), 그 뒤 기울기 · 높이 밀림을 천천히 고친다. 6 자유도에서만 (읽기 전용) |
| `level_to_planes` | bool | `false` | ICP 안에서 수평 · 수직인 면으로 roll · pitch 를 붙든다. `level_to_floor` 와 같이 켠다 (읽기 전용) |
| `photometric` | bool | `false` | 최근 열쇠 장의 밝기를 ICP 와 같이 맞춘다 (맨벽). `color_noise` 를 켠 6 자유도에서만 (읽기 전용) |
| `max_normal_angle` | double | `0.0` | 이번 장의 면과 지도의 면이 이 각도 (rad) 넘게 다른 짝은 버린다, `0` = 끔. 고운 단계만. `continuous_time` · 바퀴 모델과 같이 못 켠다 (읽기 전용) |
| `reject_depth_edges` | bool | `false` | 깊이가 다른 면으로 갈라지는 가장자리의 점은 맞추기에 안 쓴다 (지도에는 넣는다). `continuous_time` · 바퀴 모델과 같이 못 켠다 (읽기 전용) |
| `photometric_depth_check` | bool | `false` | 열쇠 점의 화소에 지금 더 가까운 것이 보이면 (가렸다) 밝기 맞추기에서 뺀다. `photometric` 과 같이 켠다 (읽기 전용) |
| `reject_free_space_points` | bool | `false` | 최근 장이 그 너머를 본 (비어 있던) 자리에 나타난 점, 곧 걸어 들어온 사람은 맞추기에도 지도에도 안 쓴다. 뒤가 안 보이던 곳 (8 m 밖 · 깊이 구멍) 에 나타난 것과 처음부터 있던 것은 못 거르고, 앞뒤를 먼 벽만 잡아 주는 곳에서는 못 막을 수 있다: 합성 복도에 서 있을 때 끌려간 거리가 끝 벽 4.5 m · 사람 1.7 m 까지 1.62 → 0.10 m, 끝 벽 6 m · 사람 1.3 m 까지는 2.01 → 1.97 m (끝 벽 5 m 부터 사람이 약 2.2 m 에 오면 끌려간다). 발치 30 cm 는 바로 뒤 바닥과 깊이가 비슷해 남고, 먼 벽은 이 점들을 이길 만큼 세게 못 잡기 때문이다. 깊이 카메라용, `continuous_time` 과 같이 못 켠다 (읽기 전용) |
| `enable_imu_fusion` | bool | `false` | 장 사이의 회전을 자이로 (`imu_topic`) 에서 받는다. `base_frame` → IMU 의 TF 가 있어야 한다. 6 자유도에서만 (읽기 전용) |
| `enable_zero_velocity_update` | bool | `false` | IMU 가 잠잠한 동안 (센서가 멈췄다) 자세를 그대로 둔다. `enable_imu_fusion` 과 중력이 든 가속도가 있어야 한다. 떨림 없이 미끄러지는 것에는 쓰지 않는다 (읽기 전용) |
| `imu_topic` | string | `"imu/data"` | `sensor_msgs/Imu`. `angular_velocity`, `enable_zero_velocity_update` 를 켜면 `linear_acceleration` 도 쓴다 (읽기 전용) |
| `imu_time_offset` | double | `0.0` | IMU 의 시각이 구름보다 늦은 만큼 (초) (읽기 전용) |
| `gyro_noise_density` · `gyro_random_walk` | double | `0.000244` · `0.000019393` | `visual_odometry` 와 같다 (읽기 전용) |
| `gyro_bias_sigma` | double | `0.02` | 처음에 자이로의 영점을 얼마나 모르나 (σ, rad/s). 기본은 가만히 든 동안 배운다. 영점을 스스로 빼는 아이폰은 `0.0001` 로 묶는다. **진짜 영점이 큰 기기에서 묶으면 망친다**: 0.01 rad/s 에서 yaw 가 24 – 30° 틀어졌다. 먼저 잰다: 책상에 30 초 놓고 `angular_velocity` 의 평균이 축마다 0.001 rad/s 아래일 때만 묶는다 (읽기 전용) |
| `color_noise` | double | `0.0` | 구름 `rgb` 로 Colored ICP: 밝기 σ (0 – 1), `0` = 끔, RealSense 는 `0.03`. `continuous_time` · 바퀴 모델에서는 안 쓴다 (읽기 전용) |
| `motion_model` | string | `"constant_velocity"` | `constant_velocity` (KISS-ICP) 또는 `wheel` (Kinematic-ICP) (읽기 전용) |
| `wheel_odom_topic` | string | `""` | 바퀴 `nav_msgs/Odometry` 토픽. `wheel` 이면 꼭 (읽기 전용) |
| `continuous_time` | bool | `false` | CT-ICP: 점마다 시각으로 장의 시작 · 끝 자세를 푼다. `ground_segmentation` 과 같이 켜면 바닥 단계가 그 뒤에 (읽기 전용) |
| `device` | string | `"auto"` | 짝 찾기를 어디서: `auto` · `cuda` · `gpu` · `mps` (OpenCL GPU, 고른 것부터 cuda → gpu → mps 순서로) 또는 `cpu`. 없으면 cpu (읽기 전용) |

```cpp
#include "srf_localization/nodes/icp_odometry_node.hpp"

auto icp = std::make_unique<srf_localization::IcpOdometryNode>(context);  // camera/depth/color/points → odom, odom → base_link
```

출처 (식만 빌렸고 코드는 베끼지 않았다): KISS-ICP — Vizzo et al., "KISS-ICP: In Defense of Point-to-Point ICP — Simple, Accurate, and Robust Registration If Done the Right Way", RA-L 2023; LeGO-LOAM — Shan & Englot, "LeGO-LOAM: Lightweight and Ground-Optimized Lidar Odometry and Mapping on Variable Terrain", IROS 2018, pp. 4758–4765; GenZ-ICP — Lee et al., "GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting", RA-L 2025; Kinematic-ICP — Guadagnino et al., "Kinematic-ICP: Enhancing LiDAR Odometry with Kinematic Constraints for Wheeled Mobile Robots Moving on Planar Surfaces", ICRA 2025 (arXiv:2410.10277); CT-ICP — Dellenbach et al., "CT-ICP: Real-time Elastic LiDAR Odometry with Loop Closure", ICRA 2022 (arXiv:2109.12979); Solution remapping — Zhang, Kaess & Singh, "On Degeneracy of Optimization-based State Estimation Problems", ICRA 2016; noise-aware degeneracy — Hatleskog & Alexis, "Probabilistic Degeneracy Detection for Point-to-Plane Error Minimization", RA-L 2024 (arXiv:2410.10784); Colored ICP — Park, Zhou & Koltun, "Colored Point Cloud Registration Revisited", ICCV 2017; photometric 항 — Steinbrücker, Sturm & Cremers, "Real-Time Visual Odometry from Dense RGB-D Images", ICCV Workshops 2011, Whelan et al., "ElasticFusion: Dense SLAM Without A Pose Graph", RSS 2015; 노출 배율 · 덧셈 — Engel, Koltun & Cremers, "Direct Sparse Odometry", IEEE T-PAMI 2018; α–β gains — Kalata, "The Tracking Index", IEEE T-AES 1984.

한계: 한 방향으로 모양도 무늬도 없는 곳 (밋밋한 복도, 평평한 벽 하나) 에선 그 방향을 잴 수 없다 — odom 은 그쪽으로 예측을 따라가며 흐르고, 되돌리는 것은 cartographer 의 지도 보정이다. 초기화 서비스는 없다 (node 를 새로 만든다).

## visual_odometry — 카메라 하나로 하는 odometry (IMU 는 있어도 없어도)

깊이도 바퀴도 없이: 카메라 하나의 영상과 그 `camera_info`, 그리고 있으면 IMU. 두 경우가 같은 앞단 · 같은 최적화를 쓰고 IMU 는 항만 더한다.

| `enable_imu_fusion` | 크기 | 나오는 것 |
|---|---|---|
| `false` (기본) | **모른다.** `odom` · `tf` · `points` 의 길이는 미터가 아니다 (처음 장면의 가운데 깊이가 1). `odom` 의 자리 분산이 `1e6` 이고 진단이 그렇게 말한다. `tf` 에는 그 말을 실을 수 없다: 미터가 필요한 곳에 물리지 않는다 | 옆으로 움직이기 시작하면 |
| `false` + `camera_height` | 미터. 줄자로 잰 높이에서: 바닥의 점은 바닥에 있어야 한다. 무늬 있는 바닥이 보여야 하고 맨벽 앞에서는 잃는다 (아래) | 바닥을 찾을 때까지 아무것도 내지 않는다 |
| `true` | 미터. IMU 에서 | 크기를 5 % (1 σ) 로 알 때까지 아무것도 내지 않는다: 5 – 10 초쯤 걸어야 한다. 가만히 있거나 고르게 미끄러지면 알 수 없다 |

- **앞단**: Shi–Tomasi 모서리를 KLT 로 따라간다. 틀은 앞 장이 아니라 마지막 *keyframe* 이라 작은 오차와 지나가는 사람이 쌓이지 않고, 비스듬한 바닥 · 벽은 affine 으로 맞춘다. 찾을 자리는 자이로, 없으면 흐린 작은 그림끼리의 정렬 (PTAM) 에서 온다.
- **시작**: 두 장을 방 (회전 + 방향) 과 평면 하나 (homography) 두 꼴로 풀고, 평면의 두 답은 셋째 장으로 가른다. 도는 중에는 시작하지 않는다.
- **뒷단**: keyframe 10 장 + 지금 장의 sliding window. 자세와 역깊이를 robust Levenberg–Marquardt 로 풀고, 나가는 keyframe 은 prior 로 접는다 (marginalization). IMU 가 있으면 사전적분 (Forster 등) · 속도 · 자이로와 가속도의 bias 가 같은 풀이에 들어간다. 크기 · 중력 · bias 는 먼저 영상의 길만으로 찾는다 (ORB-SLAM3 의 inertial-only).
- **잃어버림**: 서로 맞는 점이 0.5 초 (IMU 가 있으면 그것으로 이으며 3 초) 모자라면 잃어버렸다고 한다. 본 곳을 찾아 (BRIEF + 3D 점으로 자세) 거기서 잇고, 1 초 안에 못 찾으면 새로 시작한다: `restarts` 가 센다 — 크기도 자리도 앞과 이어지지 않는다. 잃어버린 동안에는 아무것도 내지 않는다.

| 방향 | 토픽 (파라미터) | 타입 | |
|---|---|---|---|
| 입력 | `camera/color/image_raw` (`image_topic`) | `sensor_msgs/Image` | `jpeg` · `rgb8` · `bgr8` |
| 입력 | `camera/color/camera_info` (`camera_info_topic`) | `sensor_msgs/CameraInfo` | `plumb_bob` 또는 왜곡 없음. 꼭 있어야 한다 |
| 입력 | `imu/data` (`imu_topic`) | `sensor_msgs/Imu` | `enable_imu_fusion` 일 때. 중력이 **든** 가속도 (REP 145) |
| 입력 | `tf_static` | `tf2_msgs/TFMessage` | `base_frame` → 카메라 · IMU frame (각 메시지의 `frame_id`) |
| 출력 | `odom` · `tf` | `nav_msgs/Odometry` | `odom_frame → base_frame`, 6 자유도. 스위치: `enable_odom` · `publish_tf` |
| 출력 | `points` (`points_topic`) | `sensor_msgs/PointCloud2` | `odom_frame` 의 특징점 지도, latched. 스위치: `enable_points` |
| 출력 | `diagnostics` | `diagnostic_msgs/DiagnosticArray` | `visual odometry`: 크기를 모르는 동안 WARN, 잃어버린 동안 ERROR. `mode` · `scale` · `scale_sigma` · `tracked` · `keyframes` · `lost` · `relocalized` · `restarts` · `scale_breaks` · `frame_ms` · `last_frame_ms` |

`odom` · `tf` · `points` 를 다 끄면 영상을 풀지도 않는다.

| Parameter | 기본값 | |
|---|---|---|
| `enable_imu_fusion` | `false` | isaac_ros_visual_slam 의 이름과 기본값 (읽기 전용) |
| `camera_height` | `0.0` | 시작할 때 바닥에서 카메라까지 (m), `0` = 모른다. 그 높이쯤 (±10 cm) 으로 들고 걷는다. IMU 를 쓰면 무시한다 (읽기 전용) |
| `imu_time_offset` | `0.0` | IMU 의 시각이 카메라보다 늦은 만큼 (초) (읽기 전용) |
| `imu_gravity_removed` | `false` | 폰의 앱이 중력을 뺀 가속도를 내면 (iOS 의 user acceleration) `true`: 같은 메시지의 자세로 되돌린다 (읽기 전용) |
| `gyro_noise_density` · `gyro_random_walk` · `accel_noise_density` · `accel_random_walk` | `0.000244` · `0.000019393` · `0.001862` · `0.003` | isaac_ros_visual_slam 과 같다 (읽기 전용) |
| `odom_frame` · `base_frame` | `"odom"` · `"base_link"` | `base_frame` 은 읽기 전용 |
| `publish_tf` · `points_period` · `diagnostics_period` | `true` · `1.0` · `1.0` | |
| `max_features` · `window` · `keyframe_parallax` | `200` · `10` · `20.0` | 점 (50 – 2000) · keyframe 수 (4 – 40) · 640 폭에서의 px (읽기 전용) |

```cpp
#include "srf_localization/nodes/visual_odometry_node.hpp"

auto vo = std::make_unique<srf_localization::VisualOdometryNode>(context, "visual_odometry", std::map<std::string, srf_engine::ParamValue>{{"enable_imu_fusion", true}});
```

**IMU 의 시각 차이와 묶은 각도가 되고 안 되고를 정한다.** 시뮬의 60 m 걸음 (2026-12-23, SE(3) 오차, 걸음 둘): 정확하면 0.05 m · 5 ms 틀리면 0.26 – 0.34 m · 10 ms 틀리면 0.5 – 0.7 m (크기 8 – 13 %) · 축마다 2° 틀리면 0.9 m · 3 cm 틀리면 0.08 m. 짐작하지 말고 잰다 (srf-examples 의 `rgbd_slam_phone_align`).

시뮬의 걸음 (srf-examples rgbd-slam: 손 떨림 · 노출 30 ms 의 흐림 · JPEG · BMI160 의 잡음을 넣은 폰 IMU 100 Hz, 시각 차이와 묶은 자리는 참값, 2026-12-23). 마지막 넷은 코드를 얼린 뒤에 녹화해 한 번만 열었다. 오차는 처음 낸 자세부터 센다:

| 걸음 | rgb + imu: SE(3) 오차 · 크기 | 걷기 시작부터 미터까지 | rgb + `camera_height`: SE(3) | rgb: 크기를 맞춘 오차 |
|---|---|---|---|---|
| 교실 31, 61 m | 0.084 m · 1.000 | 2 초 | 2.7 m | 2.8 m |
| 교실 32, 57 m | 0.051 m · 1.000 | 7 초 | 1.6 m | 5.1 m |
| 사무실 31, 25 m | 0.079 m · 1.005 | 8 초 | 못 냄 | 3.1 m |
| 코워킹 31, 20 m | 0.040 m · 1.004 | 18 초 | 3.4 m | 4.5 m |

- **IMU 가 있으면** 걸음 18 개가 다 됐다: 0.04 – 0.09 m, 하나는 0.18 m. 크기를 찾는 데 한 번은 40 초를 걸어야 했다 (흰 바닥 · 맨벽). 같은 걸음을 조금씩 달리 여덟 번 (걸음 둘): 16 번 다 됐고 최대 0.14 m. 제자리에서 1150° 도는 동안 yaw 는 0.8° 안, 자리는 0.3 – 0.6 m 밀렸다.
- **영상만으로는** 맨벽 앞에서 100° 를 도는 걸음에서 한 번도 목표 (길이의 2 %, 크기 1.3 배 안) 를 못 넘었다: 크기가 5 – 100 배 바뀐다. `camera_height` 를 주면 교실 걸음 열 가운데 둘 (0.3 · 0.5 m) 은 지켰지만 사무실에서는 안 된다.
- 640×360, 코어 하나: 한 장 13 ms, 95 % 가 26 ms 안.
- **실물의 색 영상 녹화로는 아직 돌려 보지 않았다.**

한계: 영상만으로는 제자리에서 돌거나 맨벽을 볼 때마다 크기를 잃고 (`scale_breaks` · `restarts` 가 센다), 화면 안에서 같이 걷는 사람을 따라간다. 롤링 셔터는 넣지 않았고 (D435 의 색 영상은 약 28 ms 에 걸쳐 읽힌다) 시각 차이를 스스로 찾지 않는다. loop closure 가 없다: 밀린 것은 srf-cartographer 같은 지도가 고칠 때까지 남는다.

참고 (식만, 코드는 베끼지 않았다): 영문 README 와 같다.

## 뷰어 플러그인

![지도 위의 시뮬레이션 로봇을 위에서 본 그림: 분홍 화살표는 바퀴만의 odom, 파란 화살표는 EKF 의 odometry/filtered](docs/images/odometry-arrows.png)

*시뮬레이션에서 5 m 쯤 달린 뒤의 웹 플러그인: 바퀴만 쓴 `odom` (분홍) 이 바퀴 + 자이로인 `odometry/filtered` (파랑) 에서 돌아가 있다.*

이 라이브러리의 뷰어 플러그인은 여기 `viz/`에 있고(srf-nav와 같은 방식), 저마다 srf-viz의 target(`srf_viz::web` · `srf_viz::qt` · `srf_viz::tui`)이 있는 곳에서만 빌드된다:

| 뷰어 | Target | 등록 |
|---|---|---|
| 웹 | `srf_localization::viz_web` | `srf_localization::viz::register_web_plugins(registry, {"odometry"})` (`srf_localization_web_plugins.hpp`) — `odom` · `odometry/filtered` 위치 화살표와 로봇이 지나온 길을 2D · 3D 화면에 그린다. 두 토픽을 중계한다 (`viz/web/front/index.ts` 를 `artifacts/viz/web/srf_localization.js` 로 지은 것, 패널 없음) |
| Qt | `srf_localization::viz_qt` | `srf_localization::viz::register_qt_plugins(registry, {"odometry"})` (`srf_localization_qt_plugins.hpp`) — 두 토픽의 위치 · 속도와 둘의 차이를 보이는 패널 |
| 터미널 | `srf_localization::viz_tui` | `registry.add("odometry", [] { return std::make_unique<srf_localization::viz::OdometryTuiPlugin>(); })` (`tui/odometry_plugin.hpp`) — 지도 위 화살표, 그리고 같은 숫자와 속도의 물결을 보이는 화면 |

## 잰 값

`icp_odometry`, 합성 장면 (단위 시험, 정해진 seed 로 한 번, 2026-12-24, CPU):

| 상황 | 설정 | 오차 |
|---|---|---|
| 손에 들고 방 걷기 2.5 m, 10 Hz | 기본 | 끝에서 0.2 cm |
| 같은 걸음, 5.5 Hz 에 깊이 잡음 | 기본 | 0.7 cm |
| 벽 · 바닥에 무늬가 있는 복도, 앞으로 2 m | `color_noise` 0 → 0.03 | **2 m** (전혀 못 잰다) → 0.6 cm |
| 맨벽 코앞, 옆으로 0.75 m | `photometric` 끔 → 켬 | **58 cm, 28°** → 0.6 cm, 0.7° |
| 맨벽을 지나며 돌기 | `enable_imu_fusion` 끔 → 켬 | **12 m** → 13 cm |
| 가만히 있는데 사람이 걸어 들어옴 | `reject_free_space_points` 끔 → 켬 | **162 cm** → 10 cm (다른 경우는 파라미터 표에) |

실물: 약 440 × 380 cm 미로에서 손에 든 D435 + 아이폰 녹화 일곱을 칸 크기 셋으로 재생 (2026-12-23). 미로에서 한 번도 5° · 30 cm 넘게 벗어나지 않으면 성공:

| `gyro_bias_sigma` | odometry 만 | srf-cartographer 가 loop 를 닫은 뒤 |
|---|---|---|
| `0.02` (기본) | 12 / 21 | 13 / 21 |
| `0.0001` (아이폰) | 12 / 21 | 18 / 21 (늘어난 다섯 중 셋은 문턱 가까이) |

구름 한 장의 시간은 [위](#icp_odometry--점구름만으로-하는-odometry)의 *비용*, `visual_odometry` 는 [그 절](#visual_odometry--카메라-하나로-하는-odometry-imu-는-있어도-없어도)의 걸음 표에 있다. 둘 다 로봇의 컴퓨터 (라즈베리파이) 에서는 아직 안 쟀다.

## 빌드

srf-engine 이 쓰는 것에 더해 libjpeg (`libjpeg-dev`, macOS 는 `brew install jpeg-turbo`) 이 필요하다. srf-engine과 srf-tf를 이 저장소 옆에 두세요(또는 `-DSRF_ENGINE_DIR=` / `-DSRF_TF_DIR=`를 넘기세요. 없으면 GitHub에서 한 번 받아온다):

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-tf.git
git clone https://github.com/dooboostore-robotics/srf-localization.git && cd srf-localization
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
ctest --test-dir build --output-on-failure      # srf_localization_tests
```

내 프로젝트에서는 srf-engine과 srf-tf 다음에 추가한다:

```cmake
add_subdirectory(../srf-localization srf_localization)
target_link_libraries(my_robot PRIVATE srf_localization::srf_localization)
```

## 라이선스

MIT — [LICENSE](LICENSE) 참고.
