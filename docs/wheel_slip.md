# wheel_slip — the wheels turn, but does the robot move?

> **Summary**: Compares the motion reported by wheel odometry with the motion seen by the lidar, and publishes `wheel_slip` = `true` while the wheels run ahead of the body: something holding the robot back, a robot pushing against an obstacle, a wheel in the air or on a loose surface. It needs a differential-drive odometry and one 2D lidar; nothing else about the robot is assumed.

## When to use

- When a robot that is stuck should stop instead of grinding on. Wheel odometry alone looks perfectly normal in that case.
- When the application acts on `odom` distances ("turn 90°, drive 0.2 m") and has to know that the step did not happen.

The node only reports. Whether the robot stops, backs off or asks for help is the application's decision.

## Flow diagram

```mermaid
flowchart LR
    O[diff_drive_odometry] -- "odom" --> S[wheel_slip]
    L[lidar driver] -- "scan" --> S
    T["tf: base → lidar"] --> S
    S -- "wheel_slip<br/>(std_msgs/Bool)" --> A[application]
    S -- "diagnostics" --> D[diagnostic_aggregator]
```

## How it works

1. **Keyframes**: once the wheels report 10° or 0.10 m since the last keyframe, the current scan is matched with the keyframe scan. A robot that stands still costs nothing.
2. **Matching**: point-to-line ICP, starting from the wheel motion (`scan_matcher.hpp`). Matches with an RMS above 0.02 m or with less than 80 % of the points paired are not judged; after three such scans in a row the node starts from a new keyframe.
3. **Window**: wheel and lidar motion are summed from the newest keyframe backwards. Each sum between one and two windows long is checked, so a slip that just started is not averaged away by the good motion before it. The sum stops where the robot reversed.
4. **Decision**: slip = the lidar motion falls behind the wheel motion by more than the tolerance. With the defaults, 30° of wheel rotation must show at least 22.5° on the lidar, and 0.20 m must show at least 0.10 m. A body that moved *more* than the wheels was pushed and is not reported.

`wheel_slip` goes back to `false` when the window no longer shows a slip. Latch it in the application if one event should be enough to stop.

## Interface

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| In | `odom` | `nav_msgs/Odometry` | `QOS_DEFAULT` | Wheel-only odometry. Not `odometry/filtered`: an IMU hides rotation slip |
| In | `scan` | `sensor_msgs/LaserScan` | `QOS_SENSOR_DATA` | 2D lidar |
| In | `tf`, `tf_static` | `tf2_msgs/TFMessage` | `QOS_TF` | `child_frame_id` of `odom` → `frame_id` of `scan` |
| Out | `wheel_slip` | `std_msgs/Bool` | `QOS_LATCHED` | Published when the value changes |
| Out | `diagnostics` | `diagnostic_msgs/DiagnosticArray` | `QOS_DEFAULT` | `<node>: wheel slip`, OK or WARN with both motions; on change and every 5 s |

### Parameters

All of them are read once, when the node is created.

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `min_range` | double | `0.0` | ≥ 0 | Closer returns are ignored (m). 0 = the scan's `range_min`. **Set it** when the lidar sees parts of the robot itself (arm, mast, bumper): they move with the robot and look like a robot that does not move |
| `max_range` | double | `0.0` | ≥ 0 | Farther returns are ignored (m). 0 = the scan's `range_max` |
| `max_points` | int | `250` | ≥ 20 | Points per scan; the matching time grows with the square of this |
| `rotation_window` | double | `0.5236` | > 0 | Wheel rotation needed before judging (rad, 30°) |
| `rotation_tolerance` | double | `0.1047` | > 0 | Allowed difference (rad, 6°) … |
| `rotation_tolerance_ratio` | double | `0.25` | 0 – 1 | … or this share of the wheel rotation, whichever is larger |
| `distance_window` | double | `0.20` | > 0 | Wheel distance needed before judging (m) |
| `distance_tolerance` | double | `0.08` | > 0 | Allowed difference (m) … |
| `distance_tolerance_ratio` | double | `0.5` | 0 – 1 | … or this share of the wheel distance, whichever is larger |

## Example

```cpp
#include "srf_localization/nodes/wheel_slip_node.hpp"

nodes.push_back(std::make_unique<srf_localization::WheelSlipNode>(context));

// in the application
node.subscribe<srf_engine::msgs::Bool>("wheel_slip", [&](const srf_engine::msgs::Bool& slip) {
  if (slip.data) stop_and_report();
});
```

`WheelSlipMonitor` (`wheel_slip_monitor.hpp`) is the same logic without topics and TF, for replaying recordings.

## Differences from ROS 2

- ROS 2 has no node with this role. Nav2's progress checker (`progress_checker.*` on the controller server) fails a goal when the robot pose stops changing, but it reads that pose in the local costmap frame, usually `odom`, and `odom` keeps moving while the wheels slip. robot_localization's `*_rejection_threshold` drops a measurement that disagrees, without reporting it.
- Only standard interfaces: `nav_msgs/Odometry`, `sensor_msgs/LaserScan` and TF in; `diagnostic_msgs/DiagnosticArray` on `diagnostics` (the usual ROS 2 way to report hardware trouble, collected by `diagnostic_aggregator`) and `std_msgs/Bool` on `wheel_slip` out.
- It only reports and never publishes `cmd_vel`. A system without this node is unchanged.

## Caveats and limitations

- The lidar must see walls or other fixed things within `max_range`. In a long bare corridor the motion along it cannot be measured; the match then keeps the wheel motion and a slip stays unnoticed.
- A slip is reported after 30° or 0.20 m of wheel motion at the earliest.
- Less than 25 % of rotation slip (50 % on a straight line) is not reported with the defaults. Keep the tolerances above the normal error of the robot's wheel odometry.

## Related docs

- [diff_drive_odometry](diff_drive_odometry.md) — the wheel odometry this node checks
- [ekf](ekf.md) — fuses the same odometry with the IMU

## Source locations

- [`include/srf_localization/nodes/wheel_slip_node.hpp`](../include/srf_localization/nodes/wheel_slip_node.hpp), [`src/nodes/wheel_slip_node.cpp`](../src/nodes/wheel_slip_node.cpp)
- [`wheel_slip_monitor.hpp`](../include/srf_localization/wheel_slip_monitor.hpp) (keyframes), [`wheel_slip_detector.hpp`](../include/srf_localization/wheel_slip_detector.hpp) (decision), [`scan_matcher.hpp`](../include/srf_localization/scan_matcher.hpp) (ICP)
