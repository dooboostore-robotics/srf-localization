# diff_drive_odometry — pose estimation from wheel rotation

> **Summary**: Integrates the left and right wheel angles from `joint_states` to compute where the robot is in the `odom` frame, and publishes the `odom` topic and the `odom → base_footprint` TF.

## When to use

- When you need the **most basic pose estimate** on a two-wheel differential-drive robot (one that turns by driving the left and right wheels separately).
- When you need odometry input for [ekf](ekf.md) (the EKF fuses it with the IMU for a better estimate).
- When using nodes that require the `odom → base_footprint` TF, such as [cartographer](https://github.com/dooboostore-robotics/srf-cartographer#readme), [navigator](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/navigator.md), and nav2 nodes.

## Flow diagram

```mermaid
flowchart LR
    HW[hardware / simulator] -- "joint_states<br/>(wheel angles, rad)" --> O[diff_drive_odometry]
    O -- "odom<br/>(nav_msgs/Odometry)" --> E[ekf · viewer · recording]
    O -- "tf: odom → base_footprint<br/>(when publish_tf=true)" --> T[nodes using the TF buffer]
```

```mermaid
flowchart TD
    A[joint_states received] --> B{both left_joint and<br/>right_joint present?}
    B -- no --> X[ignore<br/>message for another robot/joints]
    B -- yes --> C{first message?}
    C -- yes --> P[remember baseline only, publish zero velocity]
    C -- no --> D{"|Δangle| > jump_threshold?"}
    D -- yes --> J["treat as a jump and drop<br/>increment jumps, warning log"]
    D -- no --> M{did the wheels move?}
    M -- yes --> I[integrate pose + compute velocity]
    M -- no --> H{"within 0.3 s of the last change?"}
    H -- yes --> K[keep previous velocity]
    H -- no --> Z[velocity 0]
    I & K & Z & J & P --> PUB[publish odom + TF]
```

## How it works

1. **Find the wheels**: looks up the `left_joint` and `right_joint` names in `joint_states` `name[]` and reads `position[]` (rad). If either is missing, the message is ignored (safe even when messages containing only arm joints arrive on the same topic).
2. **Integration (midpoint)**: from the angle changes `dl` and `dr` since the previous message,
   - distance `d = r·(dl + dr)/2`
   - rotation `θ = r·(dr − dl)/separation`
   - `x += d·cos(yaw + θ/2)`, `y += d·sin(yaw + θ/2)`, `yaw += θ`
   (`r` = `wheel_radius`, `separation` = `wheel_separation`)
3. **Velocity**: to handle the same angle arriving several times in a row (when the encoder updates more slowly than messages), velocity is divided by the **interval since the angle last changed**, not since the previous message. Even if the angle hasn't changed, the previous velocity is kept for **0.3 s** after the last change (so velocity doesn't flicker between 0 and a value).
4. **Jump filtering**: a change larger than `jump_threshold` (default 1 rad) in one step is treated as an encoder reset (e.g. a board reboot) and **that change is dropped**. The `jumps()` counter increments and a warning is logged.
5. **Covariance**: `pose_covariance_diagonal` and `twist_covariance_diagonal` (6 values: x, y, z, roll, pitch, yaw) go on the diagonal of the 6×6 matrix. **When stationary** (both linear and angular velocity are 0), the twist covariance for x, y, and yaw is lowered to `1e-6` to tell the EKF "definitely standing still".
6. **Publish**: publishes `odom` on every `joint_states`, and with `publish_tf=true` publishes the `odom → base_frame` TF with the same values. The stamp is `joint_states.header.stamp` as is.

## Interface

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| In | `joint_states` | `sensor_msgs/JointState` | `QOS_DEFAULT` | Wheel angles (rad) |
| Out | `odom` | `nav_msgs/Odometry` | `QOS_DEFAULT` | `header.frame_id` = `odom_frame`, `child_frame_id` = `base_frame` |
| Out | `tf` | `tf2_msgs/TFMessage` | `QOS_TF` | `odom_frame → base_frame` (when `publish_tf=true`) |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `wheel_radius` | double | `0.033` | > 0 | Wheel radius (m) |
| `wheel_separation` | double | `0.288` | > 0 | Distance between the wheels (m) |
| `left_joint` | string | `"wheel_left_joint"` | | Left wheel joint name |
| `right_joint` | string | `"wheel_right_joint"` | | Right wheel joint name |
| `odom_frame` | string | `"odom"` | | Parent frame |
| `base_frame` | string | `"base_footprint"` | | Child frame |
| `publish_tf` | bool | `true` | | Whether to publish TF (`false` when the EKF publishes TF) |
| `jump_threshold` | double | `1.0` | > 0 | Single-step angle changes larger than this (rad) are dropped |
| `pose_covariance_diagonal` | double[6] | `[0.001, 0.001, 1e6, 1e6, 1e6, 0.01]` | 6 values, all ≥ 0 | Pose covariance diagonal |
| `twist_covariance_diagonal` | double[6] | `[0.001, 0.001, 1e6, 1e6, 1e6, 0.01]` | 6 values, all ≥ 0 | Twist covariance diagonal |

Like every node, it also has the `log_level` parameter and the parameter services ([engine guide](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/README.md#parameters)).

## Example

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

The current estimate can also be read directly from the node: `odometry.x()`, `y()`, `yaw()`, `jumps()`.

## Differences from ROS 2

- In ROS 2, `ros2_control`'s `diff_drive_controller` usually publishes odometry as well. SRF also has a [DiffDriveController on the control side](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/control/README.md), but this node is standalone and works **anywhere `joint_states` is available** (for hardware drivers that only publish wheel angles).
- Encoder reset (jump) filtering and "lower covariance when stationary" are built in.

## Caveats and limitations

- Wheel slip cannot be detected from the wheels alone; [wheel_slip](wheel_slip.md) compares them with the lidar. Over long runs the pose drifts → use it together with [ekf](ekf.md) (corrects rotation with IMU angular velocity) and [cartographer](https://github.com/dooboostore-robotics/srf-cartographer#readme) (corrects `map → odom` by matching against the map).
- If `joint_states` timestamps go backward or repeat, velocity computation can go wrong (when the interval is ≤ 0, the previous `dt` is used).
- The pose lives only inside the node, and there is no reset service. To reset to zero, recreate the node.
- If both `publish_tf` and the EKF's TF publishing are on, two sources publish the same `odom → base_footprint`. Turn on only one.

## Related docs

- [ekf](ekf.md) — odometry + IMU fusion
- [wheel_slip](wheel_slip.md) — tells when the wheels turn but the robot does not follow
- [robot_state_publisher](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/robot_state_publisher.md) — TF for the wheel joints
- [Engine guide: TF](https://github.com/dooboostore-robotics/srf-tf#usage)

## Source locations

- [`include/srf_localization/nodes/diff_drive_odometry_node.hpp`](../include/srf_localization/nodes/diff_drive_odometry_node.hpp)
- [`src/nodes/diff_drive_odometry_node.cpp`](../src/nodes/diff_drive_odometry_node.cpp)
