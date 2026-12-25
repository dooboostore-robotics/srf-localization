[English](architecture.md) · 한국어

# 구조

> **요약**: 서로 부르지 않는 노드 넷이다: `diff_drive_odometry`, `icp_odometry`, `visual_odometry`, `ekf`. 토픽 (`odom`, `imu`, `tf`) 에서만 만난다. `icp_odometry` 와 `visual_odometry` 의 알고리즘은 노드가 아닌 클래스라 따로 쓸 수 있다. 파라미터와 토픽은 [README](../README_KO.md), [diff_drive_odometry](diff_drive_odometry_KO.md), [ekf](ekf_KO.md) 에 있다.

## 부분

```mermaid
flowchart LR
    subgraph IC["icp_odometry"]
        D["거르기,<br/>솎기"] --> S["시작 짐작"]
        S --> R["맞추고 풀기"]
        R --> LM["둘레 지도"]
        LM --> R
    end
    subgraph VI["visual_odometry"]
        K["모서리 점<br/>따라가기"] --> B["두 장면으로<br/>시작"]
        K --> WI["움직이는 창"]
        B --> WI
        WI --> PL["본 자리들"]
        PL --> K
    end
    P["points"] --> D
    G["imu/data"] --> S
    G --> WI
    C["image"] --> K
```

| 부분 | 코드 | 하는 일 |
|---|---|---|
| 바퀴 | `diff_drive_odometry_node.cpp` | 바퀴 각도를 더해 간다. 엔코더가 튄 값은 버린다 |
| EKF | `ekf_node.cpp` | 큐, 시각 차례로 놓기, 예측, 고치기 |
| ICP 노드 | `icp_odometry_node.cpp` (`IcpOdometryNode`) | 토픽, TF, 자이로 기다리기, footprint 프레임 |
| ICP | `icp_odometry_node.cpp` (`IcpOdometry`) | 깊이 거르기, 맞추기, 풀기, 둘레 지도, 공분산, 수평 맞추기 |
| GPU 의 ICP | `icp_odometry_opencl` | 가장 가까운 점을 찾는다. 나머지는 CPU 에서 한다 |
| 영상 노드 | `visual_odometry_node.cpp` | 토픽, TF, IMU 기다리기, 진단 |
| 영상 | `visual_odometry.cpp` | 상태, 크기 (scale), 자리 다시 찾기 |
| 모서리 점 | `visual_tracker` | 모서리 점을 찾아 따라간다 |
| 시작 | `visual_init` | 처음 두 장면. 크기와 중력은 IMU 에서 |
| 창 | `visual_window` | 마지막 키프레임들을 함께 푼다 |
| 자이로 계산 | `visual_imu.hpp` | 두 영상 사이의 IMU 샘플을 더한다. ICP 와 같이 쓴다 |

모두 `src/nodes/` 에 있다.

## 스레드

```mermaid
flowchart LR
    subgraph ST["icp_odometry 의 strand"]
        A["points 받기,<br/>풀기, 내기"]
    end
    subgraph RE["executor 의 아무 스레드"]
        M["imu 를<br/>상자에 넣기"]
    end
    subgraph PO["워커들"]
        W["점의 일부를<br/>맞추기"]
    end
    M -- "잠금 있는 상자" --> A
    A -- "나누기" --> W
    W -- "더하기" --> A
```

- 노드는 저마다 자기 strand 에서 일한다: 메시지나 타이머를 한 번에 하나씩.
- `icp_odometry` 는 맞추기에 쓸 워커를 `threads` 개 (기본은 모든 코어) 둔다. strand 도 같이 일하고, 워커를 기다린다.
- `icp_odometry` 의 IMU 는 strand 밖에서 받는다 (`CallbackGroup::Reentrant`): 점구름이 밀려도 IMU 가 막히지 않는다. 상자에는 마지막 20 000 샘플을 둔다.
- `visual_odometry` 는 자기 스레드가 없다: 영상은 strand 에서 푼다.
- `ekf` 의 콜백은 잰 값을 큐에 넣기만 하고, 일은 타이머 (`frequency`) 가 한다.

## 흐름

자이로를 켠 `icp_odometry` 의 점구름 하나:

```mermaid
sequenceDiagram
    participant C as 카메라
    participant I as IMU
    participant N as icp_odometry
    participant R as odom 을 받는 쪽
    C->>N: points
    I->>N: imu/data
    Note over N: IMU 가 점구름의 시각을 덮을 때까지 기다린다,<br/>최대 점구름 5 장 또는 0.3 초
    alt base_frame 에서 점구름까지 TF 가 없거나 스탬프가 옛것
        N->>N: 점구름을 버리고 경고
    else
        N->>N: 거르기, 짐작, 맞추기, 풀기
        opt 맞은 점이 너무 적거나 오차가 너무 큼
            N->>N: 짐작을 그대로, 분산 1, 속도는 절반
        end
        N->>N: 둘레 지도에 점구름 더하기
        opt 바닥이 처음 확실해질 때
            N->>R: leveled (앞 odom 에서 새 odom)
        end
        N->>R: odom, tf
    end
```

점구름 하나가 실패해도 `odom` 은 멈추지 않는다: 짐작한 자세를 큰 분산과 함께 낸다. 그 점구름도 둘레 지도에 넣는다. 안 넣으면 새로운 곳에서 다시는 이어 갈 수 없다.

## 상태

`visual_odometry` 는 자기 상태를 `diagnostics` 로 알린다:

```mermaid
stateDiagram-v2
    [*] --> starting
    starting --> tracking: 두 장면을 풀었음
    tracking --> lost: 점이 너무 적거나 영상이 끊김
    lost --> tracking: 자리를 다시 찾음
    lost --> starting: 1 초 동안 못 찾음
```

- `tracking` 이라고 꼭 미터 단위인 것은 아니다. `enable_imu_fusion` 이나 `camera_height` 를 쓰면 크기를 안 뒤에만 `odom` 을 낸다.
- `lost` → `tracking` 은 같은 `odom` 에서 이어진다. `lost` → `starting` 은 `restarts` 에 센다: 크기와 자리가 이어지지 않는다.
- "점이 너무 적다" 는 0.5 초, IMU 가 있으면 3 초 동안이다.
- 스탬프가 뒤로 가면 (녹화를 다시 틀면) 노드가 처음부터 다시 시작한다.

`icp_odometry` 에는 이런 상태가 없다. `level_to_floor` 를 쓰면 odom 의 수평을 한 번 맞춘다. 지금 자이로를 쓰는지, 안 쓰면 왜인지는 `gyro_note()` 가 알려 준다.

## 메시지

이 라이브러리는 메시지를 정의하지 않는다. [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 의 `nav_msgs`, `sensor_msgs`, `tf2_msgs`, `geometry_msgs`, `diagnostic_msgs` 를 쓴다.
