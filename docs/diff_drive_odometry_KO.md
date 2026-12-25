[English](diff_drive_odometry.md) · 한국어

# diff_drive_odometry — 바퀴 회전으로 자세 추정

> **요약**: `joint_states` 의 왼쪽 · 오른쪽 바퀴 각도를 쌓아 로봇이 `odom` 프레임 어디에 있는지 셈하고, `odom` 토픽과 `odom → base_footprint` TF 를 낸다.

## 언제 쓰나

- 두 바퀴 로봇 (왼쪽과 오른쪽 바퀴를 따로 돌려 방향을 바꾸는 로봇) 에서 **가장 기본이 되는 자세 추정** 이 필요할 때.
- [ekf](ekf_KO.md) 에 넣을 odometry 가 필요할 때 (EKF 가 IMU 와 합쳐 더 좋은 추정을 만든다).
- [cartographer](https://github.com/dooboostore-robotics/srf-cartographer/blob/main/README_KO.md), [navigator](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/navigator_KO.md), nav2 노드처럼 `odom → base_footprint` TF 가 있어야 하는 노드를 쓸 때.

## 흐름도

```mermaid
flowchart LR
    HW[하드웨어 / 시뮬레이터] -- "joint_states<br/>(바퀴 각도, rad)" --> O[diff_drive_odometry]
    O -- "odom<br/>(nav_msgs/Odometry)" --> E[ekf · 뷰어 · 녹화]
    O -- "tf: odom → base_footprint<br/>(publish_tf=true 일 때)" --> T[TF 버퍼를 쓰는 노드]
```

```mermaid
flowchart TD
    A[joint_states 받음] --> B{left_joint 와<br/>right_joint 가 다 있나?}
    B -- 아니오 --> X[무시<br/>다른 로봇/관절의 메시지]
    B -- 예 --> C{첫 메시지인가?}
    C -- 예 --> P[기준만 기억, 속도 0 으로 내기]
    C -- 아니오 --> D{"|Δ각도| > jump_threshold?"}
    D -- 예 --> J["튄 값으로 보고 버림<br/>jumps + 1, 경고 로그"]
    D -- 아니오 --> M{바퀴가 움직였나?}
    M -- 예 --> I[자세 쌓기 + 속도 계산]
    M -- 아니오 --> H{"마지막 변화에서 0.3 초 안인가?"}
    H -- 예 --> K[앞의 속도 유지]
    H -- 아니오 --> Z[속도 0]
    I & K & Z & J & P --> PUB[odom + TF 내기]
```

## 동작 원리

1. **바퀴 찾기**: `joint_states` 의 `name[]` 에서 `left_joint` 와 `right_joint` 이름을 찾아 `position[]` (rad) 을 읽는다. 하나라도 없으면 그 메시지를 무시한다 (팔 관절만 든 메시지가 같은 토픽으로 와도 안전하다).
2. **쌓기 (가운데 점)**: 앞 메시지에서 바뀐 각도 `dl` 과 `dr` 로,
   - 거리 `d = r·(dl + dr)/2`
   - 회전 `θ = r·(dr − dl)/separation`
   - `x += d·cos(yaw + θ/2)`, `y += d·sin(yaw + θ/2)`, `yaw += θ`
   (`r` = `wheel_radius`, `separation` = `wheel_separation`)
3. **속도**: 같은 각도가 잇달아 여러 번 올 수 있으므로 (엔코더가 메시지보다 느리게 바뀔 때), 앞 메시지부터가 아니라 **각도가 마지막으로 바뀐 때부터의 시간** 으로 나눈다. 각도가 안 바뀌어도 마지막으로 바뀐 뒤 **0.3 초** 동안은 앞의 속도를 유지한다 (속도가 0 과 값 사이를 깜빡이지 않게).
4. **튄 값 거르기**: 한 번에 `jump_threshold` (기본 1 rad) 보다 크게 바뀌면 엔코더가 초기화된 것 (예: 보드 재부팅) 으로 보고 **그 변화를 버린다**. `jumps()` 가 하나 늘고 경고 로그가 남는다.
5. **공분산**: `pose_covariance_diagonal` 과 `twist_covariance_diagonal` (값 6 개: x, y, z, roll, pitch, yaw) 이 6×6 행렬의 대각선에 들어간다. **멈춰 있으면** (선속도와 각속도가 모두 0) x, y, yaw 의 twist 공분산을 `1e-6` 으로 낮춰 EKF 에 "확실히 서 있다" 고 알린다.
6. **내기**: `joint_states` 마다 `odom` 을 내고, `publish_tf=true` 면 같은 값으로 `odom → base_frame` TF 를 낸다. 스탬프는 `joint_states.header.stamp` 그대로다.

## 인터페이스

### 토픽

| 방향 | 이름 | 타입 | QoS | 설명 |
|---|---|---|---|---|
| 입력 | `joint_states` | `sensor_msgs/JointState` | `QOS_DEFAULT` | 바퀴 각도 (rad) |
| 출력 | `odom` | `nav_msgs/Odometry` | `QOS_DEFAULT` | `header.frame_id` = `odom_frame`, `child_frame_id` = `base_frame` |
| 출력 | `tf` | `tf2_msgs/TFMessage` | `QOS_TF` | `odom_frame → base_frame` (`publish_tf=true` 일 때) |

### 파라미터

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `wheel_radius` | double | `0.033` | > 0 | 바퀴 반지름 (m) |
| `wheel_separation` | double | `0.288` | > 0 | 두 바퀴 사이 거리 (m) |
| `left_joint` | string | `"wheel_left_joint"` | | 왼쪽 바퀴 관절 이름 |
| `right_joint` | string | `"wheel_right_joint"` | | 오른쪽 바퀴 관절 이름 |
| `odom_frame` | string | `"odom"` | | 부모 프레임 |
| `base_frame` | string | `"base_footprint"` | | 자식 프레임 |
| `publish_tf` | bool | `true` | | TF 를 낼지 (EKF 가 TF 를 내면 `false`) |
| `jump_threshold` | double | `1.0` | > 0 | 한 번에 이보다 크게 바뀐 각도 (rad) 는 버린다 |
| `pose_covariance_diagonal` | double[6] | `[0.001, 0.001, 1e6, 1e6, 1e6, 0.01]` | 값 6 개, 모두 ≥ 0 | 자세 공분산의 대각선 |
| `twist_covariance_diagonal` | double[6] | `[0.001, 0.001, 1e6, 1e6, 1e6, 0.01]` | 값 6 개, 모두 ≥ 0 | 속도 공분산의 대각선 |

다른 노드와 마찬가지로 `log_level` 파라미터와 파라미터 서비스도 있다 ([엔진 안내](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/README_KO.md#파라미터)).

## 예제

```cpp
#include "srf_engine/app.hpp"
#include "srf_localization/nodes/diff_drive_odometry_node.hpp"

srf_engine::App app([](srf_engine::Context& context) {
  std::vector<std::unique_ptr<srf_engine::Node>> nodes;
  nodes.push_back(std::make_unique<srf_localization::DiffDriveOdometryNode>(
      context, "diff_drive_odometry",
      std::map<std::string, srf_engine::ParamValue>{
          {"wheel_radius", 0.05},
          {"wheel_separation", 0.30},
          {"publish_tf", false},  // ekf publishes odom → base_footprint
      }));
  return nodes;
});
```

지금 추정은 노드에서 바로 읽을 수도 있다: `odometry.x()`, `y()`, `yaw()`, `jumps()`.

## ROS 2 와 다른 점

- ROS 2 에서는 보통 `ros2_control` 의 `diff_drive_controller` 가 odometry 도 낸다. SRF 에도 [제어 쪽의 DiffDriveController](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md) 가 있지만, 이 노드는 혼자 서며 **`joint_states` 만 있으면 어디서나** 동작한다 (바퀴 각도만 내는 하드웨어 드라이버용).
- 엔코더 초기화 (튄 값) 거르기와 "멈춰 있으면 공분산 낮추기" 가 들어 있다.

## 주의와 한계

- 바퀴가 미끄러진 것은 알 수 없다. 오래 달리면 자세가 밀린다 → [ekf](ekf_KO.md) (IMU 각속도로 회전을 고친다) 와 [cartographer](https://github.com/dooboostore-robotics/srf-cartographer/blob/main/README_KO.md) (지도에 맞춰 `map → odom` 을 고친다) 를 함께 쓴다.
- `joint_states` 의 시각이 뒤로 가거나 되풀이되면 속도 계산이 틀릴 수 있다 (간격이 ≤ 0 이면 앞의 `dt` 를 쓴다).
- 자세는 노드 안에만 있고 초기화 서비스가 없다. 0 으로 되돌리려면 노드를 다시 만든다.
- `publish_tf` 와 EKF 의 TF 내기를 둘 다 켜면 두 곳에서 같은 `odom → base_footprint` 를 낸다. 하나만 켠다.

## 관련 문서

- [ekf](ekf_KO.md) — odometry + IMU 합치기
- [robot_state_publisher](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/robot_state_publisher_KO.md) — 바퀴 관절의 TF
- [엔진 안내: TF](https://github.com/dooboostore-robotics/srf-tf/blob/main/README_KO.md#사용법)

## 소스 위치

- [`include/srf_localization/nodes/diff_drive_odometry_node.hpp`](../include/srf_localization/nodes/diff_drive_odometry_node.hpp)
- [`src/nodes/diff_drive_odometry_node.cpp`](../src/nodes/diff_drive_odometry_node.cpp)
