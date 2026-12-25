[English](ekf.md) · 한국어

# ekf — odometry + IMU 합치기 (확장 칼만 필터, 2D 또는 3D)

> **요약**: robot_localization 의 `ekf_node` 를 옮긴 것이다. 기본은 2D (`two_d_mode`) 이고, `two_d_mode: false` 면 높이가 바뀌는 로봇을 위해 높이와 옆 · 위아래 속도도 추정한다. 상태 `[x, y, yaw, v, w]` (3D 면 `z`, `vy`, `vz` 도) 를 등속 모델로 예측하고, 바퀴 odometry 와 IMU 의 잰 값으로 고쳐 `odometry/filtered` 와 `odom → base_footprint` TF 를 낸다.

## 언제 쓰나

- 바퀴 odometry 만으로는 **돌 때 미끄러져** 방향이 밀릴 때. IMU 자이로 (각속도) 를 섞으면 회전이 훨씬 정확해진다.
- 센서 여럿을 공분산 (저마다 얼마나 믿을지) 에 따라 저절로 합치고 싶을 때.
- 터무니없는 잰 값을 마할라노비스 거리로 걸러 내고 싶을 때.

## 흐름도

```mermaid
flowchart LR
    O["odom0 토픽<br/>(nav_msgs/Odometry)"] --> Q[(잰 값 큐)]
    I["imu0 토픽<br/>(sensor_msgs/Imu)"] --> Q
    Q -- "frequency Hz 타이머" --> F[시각 차례로 → 예측 → 고치기]
    F --> P["odometry/filtered"]
    F --> T["tf: odom → base_footprint"]
```

```mermaid
sequenceDiagram
    participant S as 센서 콜백 (odom/imu)
    participant Q as 잰 값 큐
    participant T as 타이머 (1/frequency 초)
    S->>Q: 잰 값 넣기 (config 로 고른 것만)
    S->>Q: 잰 값 넣기
    T->>Q: 큐를 모두 비움
    T->>T: 시각 차례로 놓기
    loop 값마다
        T->>T: 0.25 초보다 오래됨: late++ 하고 건너뜀
        T->>T: predict(dt) — 등속 모델
        T->>T: correct(pose) / correct(twist) — 거리 검사를 통과하면
    end
    T-->>T: odometry/filtered + TF 내기
```

## 동작 원리

1. **쓸 값 고르기 (`*_config`)**: robot_localization 과 같은 **15 칸 bool 배열** 이다. 차례는
   `[x, y, z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az]`.
   2D 모드 (기본) 에서는 이 가운데 다섯만 본다: **x(0), y(1), yaw(5), vx(6), vyaw(11)**. 나머지는 켜도 무시한다. `two_d_mode: false` 면 `odom0` 의 **z(2), vy(7), vz(8)** 도 쓴다.
   - `odom0` 에서 쓸 수 있는 것: 위치 x, y, yaw / 속도 vx, vyaw.
   - `imu0` 에서 쓸 수 있는 것: 자세 yaw (IMU 가 자세를 줄 때만. `orientation_covariance[0] == -1` 은 자세가 없다는 뜻) / 각속도 vyaw.
2. **분산**: 잰 값의 분산은 메시지의 공분산에서 읽는다 (odom: pose `[0]`, `[7]`, `[35]` / twist `[0]`, `[35]` (3D 는 pose `[14]`, twist `[7]`, `[14]` 도). imu: `orientation_covariance[8]`, `angular_velocity_covariance[8]`). 0 은 계산이 깨지지 않게 `1e-9` 로 올린다.
3. **큐 + 타이머**: 센서 콜백은 잰 값을 큐에 넣기만 한다. `frequency` Hz 타이머가 큐를 비우고 **시각 차례로 놓아** 하나씩 처리한다. 첫 값의 시각이 시작점이다. 마지막으로 처리한 시각보다 0.25 초까지 오래된 값은 지금 필터 시각에 맞춰 적용하고 (예측은 안 한다), 그보다 오래된 것은 버리고 `late()` 에 센다. 5 초 넘게 오래된 값은 시계가 다시 시작했다는 뜻이다 (시뮬레이터 초기화, 되풀이되는 bag): 필터 시각을 그리로 되돌리고 지금 상태와 공분산으로 이어 간다.
4. **예측**: `x += v·cos(yaw)·dt`, `y += v·sin(yaw)·dt`, `yaw += w·dt` (v 와 w 는 그대로). 공분산은 `F·P·Fᵀ + Q·dt` (`Q` = `process_noise_covariance` 에서 쓰는 칸: 2D 는 다섯, 3D 는 여덟).
5. **고치기 + 거절**: 잰 값과 예측의 차이의 마할라노비스 거리 제곱이 `threshold²` 을 넘으면 그 값 묶음을 버리고 `rejected()` 에 센다. pose 묶음과 twist 묶음은 **따로** 본다. 기본 문턱은 무한대 (거절 없음) 다.
6. **IMU 자세를 상대값으로 (`imu0_relative`)**: 켜면 처음 받은 IMU yaw 를 0 으로 삼고 그 뒤로는 차이만 쓴다 (지자기 센서가 북쪽 기준의 절대 yaw 를 줄 때 odom 원점에 맞추려고).
7. **내기**: 타이머마다 (잰 값이 하나라도 온 뒤부터) 마지막으로 처리한 시각을 스탬프로 `odometry/filtered` 를 내고, `publish_tf=true` 면 TF 도 낸다. 새 값이 없어도 같은 스탬프로 다시 낸다.

## 인터페이스

### 토픽

| 방향 | 이름 | 타입 | QoS | 설명 |
|---|---|---|---|---|
| 입력 | `odom0` 파라미터의 값 (예: `odom`) | `nav_msgs/Odometry` | `QOS_DEFAULT` | 비어 있으면 구독하지 않는다 |
| 입력 | `imu0` 파라미터의 값 (예: `imu`) | `sensor_msgs/Imu` | `QOS_DEFAULT` | 비어 있으면 구독하지 않는다 |
| 출력 | `odometry/filtered` | `nav_msgs/Odometry` | `QOS_DEFAULT` | 필터의 결과. pose 공분산의 x/y/yaw 와 twist 공분산의 vx/vyaw 를 채운다 (`two_d_mode: false` 면 z, vy, vz 도) |
| 출력 | `tf` | `tf2_msgs/TFMessage` | `QOS_TF` | `odom_frame → base_link_frame` (`publish_tf=true`) |

### 파라미터

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `frequency` | double | `30.0` | > 0 | 처리하고 내는 속도 (Hz). 바꾸면 타이머를 다시 만든다 |
| `odom_frame` | string | `"odom"` | | 부모 프레임 |
| `base_link_frame` | string | `"base_footprint"` | | 자식 프레임 |
| `publish_tf` | bool | `true` | | TF 를 낼지 |
| `odom0` | string | `""` | | odometry 토픽 이름 (읽기 전용) |
| `odom0_config` | bool[15] | 모두 `false` | 값 15 개 | 쓸 값 고르기 |
| `odom0_pose_rejection_threshold` | double | `inf` | > 0 | pose 묶음 거절 (마할라노비스 거리) |
| `odom0_twist_rejection_threshold` | double | `inf` | > 0 | twist 묶음 거절 |
| `imu0` | string | `""` | | IMU 토픽 이름 (읽기 전용) |
| `imu0_config` | bool[15] | 모두 `false` | 값 15 개 | 쓸 값 고르기 |
| `imu0_relative` | bool | `false` | | 첫 yaw 를 0 으로 삼는다 |
| `imu0_pose_rejection_threshold` | double | `inf` | > 0 | |
| `imu0_twist_rejection_threshold` | double | `inf` | > 0 | |
| `process_noise_covariance` | double[15] | `[0.05, 0.05, 0.06, 0.03, 0.03, 0.06, 0.025, 0.025, 0.04, 0.01, 0.01, 0.02, 0.01, 0.01, 0.015]` | 값 15 개, ≥ 0 | 대각선만. 0, 1, 5, 6, 11 번 칸을 쓴다 (`two_d_mode: false` 면 2, 7, 8 도) |
| `initial_estimate_covariance` | double[15] | 모두 `1e-9` | 값 15 개, ≥ 0 | 시작할 때 공분산의 대각선 (읽기 전용) |
| `two_d_mode` | bool | `true` | | `false`: 높이가 바뀌는 로봇 (드론) 을 위한 3D. `z`, `vy`, `vz` 를 더하고 (config / noise 의 2, 7, 8 번, odom 의 pose 공분산 `[14]`, twist 공분산 `[7]`, `[14]`), `x,y += (vx·cos − vy·sin, vx·sin + vy·cos)·dt`, `z += vz·dt` 로 예측하며, `z` / `linear.y` / `linear.z` 와 그 공분산을 낸다. roll / pitch 는 없다. 읽기 전용 |

> 참고: `odom0` 과 `imu0` 의 기본값은 비어 있으므로 **아무것도 설정하지 않으면 입력이 없다**. 토픽 이름과 config 를 꼭 준다.

## 예제

```cpp
#include "srf_localization/nodes/diff_drive_odometry_node.hpp"
#include "srf_localization/nodes/ekf_node.hpp"

// 15 elements: x y z roll pitch yaw | vx vy vz vroll vpitch vyaw | ax ay az
std::vector<bool> odom_config(15, false);
odom_config[6] = true;    // vx
odom_config[11] = true;   // vyaw
std::vector<bool> imu_config(15, false);
imu_config[11] = true;    // vyaw (gyro)

nodes.push_back(std::make_unique<srf_localization::DiffDriveOdometryNode>(
    context, "diff_drive_odometry", std::map<std::string, srf_engine::ParamValue>{{"publish_tf", false}}));
nodes.push_back(std::make_unique<srf_localization::EkfNode>(
    context, "ekf_filter_node",
    std::map<std::string, srf_engine::ParamValue>{
        {"odom0", std::string("odom")},
        {"odom0_config", odom_config},
        {"imu0", std::string("imu")},
        {"imu0_config", imu_config},
        {"odom0_twist_rejection_threshold", 5.0},
    }));
```

필터를 바로 들여다볼 수도 있다: 상태는 `ekf.state()` (`[x, y, yaw, v, w]`), 거절한 수는 `rejected()`, 늦은 값의 수는 `late()`.

## ROS 2 와 다른 점

- 입력은 `odom0` 하나와 `imu0` 하나뿐이다 (`odom1`, `pose0`, `twist0` 등은 없다).
- 기본이 2D 다 (`two_d_mode` 의 기본값이 `true`. robot_localization 은 `false`). `two_d_mode: false` 면 높이와 옆 · 위아래 속도 (`z`, `vy`, `vz`) 가 더해지지만, roll / pitch 와 가속도 상태는 여전히 없다.
- 파라미터 이름과 15 칸 config 의 차례가 robot_localization 과 같아 설정을 옮기기 쉽다.
- 기본 노드 이름도 같다: `ekf_filter_node`.

## 주의와 한계

- 두 센서에서 같은 값을 켜면 (예: odom 의 yaw 위치와 IMU 의 yaw 위치) 두 절대값이 서로 다툴 수 있다. 보통은 **바퀴에서 속도 (vx, vyaw), IMU 에서 각속도 (vyaw)** 만 켠다.
- 큐는 타이머가 돌 때만 비우므로 출력이 최대 `1/frequency` 초 늦는다.
- 잰 값의 스탬프 (`header.stamp`) 가 0 이거나 서로 다른 시계의 것이면 차례가 뒤엉킨다. 시뮬레이션 시각과 진짜 시각을 섞지 않는다.
- `publish_tf=true` 인데 diff_drive_odometry 의 `publish_tf` 도 켜져 있으면 두 곳에서 같은 TF 를 낸다.

## 관련 문서

- [diff_drive_odometry](diff_drive_odometry_KO.md) — 바퀴 odometry
- [cartographer](https://github.com/dooboostore-robotics/srf-cartographer/blob/main/README_KO.md) — 지도로 `map → odom` 고치기
- [엔진 안내: TF](https://github.com/dooboostore-robotics/srf-tf/blob/main/README_KO.md#사용법)

## 소스 위치

- [`include/srf_localization/nodes/ekf_node.hpp`](../include/srf_localization/nodes/ekf_node.hpp)
- [`src/nodes/ekf_node.cpp`](../src/nodes/ekf_node.cpp)
