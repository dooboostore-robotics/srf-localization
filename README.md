English · [한국어](README_KO.md)

# srf-localization — where the robot is: wheel odometry and EKF

> **Summary**: **diff_drive_odometry** integrates the wheel angles from `joint_states` into the robot pose in the `odom` frame and publishes `odom` (and the `odom → base_footprint` TF); **ekf** fuses wheel odometry and the IMU with an extended Kalman filter and publishes `odometry/filtered` (and the TF). Same roles as ROS 2's diff_drive odometry and robot_localization's ekf_node. Map-based correction (`map → odom`) is [srf-cartographer](https://github.com/dooboostore-robotics/srf-cartographer).

Part of the [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family): one static library, `srf_localization` (CMake target `srf_localization::srf_localization`), built on [srf-engine](https://github.com/dooboostore-robotics/srf-engine) and [srf-tf](https://github.com/dooboostore-robotics/srf-tf). Moved out of srf-engine (was `srf_engine::nodes::DiffDriveOdometry` / `Ekf`). Node names, parameters, topics and TF are unchanged.

| Header | Contents |
|---|---|
| `srf_localization/nodes/diff_drive_odometry_node.hpp` | `DiffDriveOdometryNode`, `ODOM_TOPIC_NAME` — [docs](docs/diff_drive_odometry.md) |
| `srf_localization/nodes/ekf_node.hpp` | `EkfNode`, `FILTERED_TOPIC_NAME` — [docs](docs/ekf.md) |
| `srf_localization/nodes/wheel_slip_node.hpp` | `WheelSlipNode`: the wheels turn but the lidar sees no motion — [docs](docs/wheel_slip.md) |

```cpp
auto odometry = std::make_unique<srf_localization::DiffDriveOdometryNode>(context, "diff_drive_odometry",
    std::map<std::string, srf_engine::ParamValue>{{"wheel_radius", 0.033}, {"wheel_separation", 0.16}, {"publish_tf", false}});
auto ekf = std::make_unique<srf_localization::EkfNode>(context);  // odom + imu → odometry/filtered, odom → base_footprint
```

## Viewer plugin

The web viewer display for this library lives here in `viz/` (like srf-nav's), built only where srf-viz's `srf_viz::web` exists:

| Viewer | Target | Register |
|---|---|---|
| Web | `srf_localization::viz_web` | `srf_localization::viz::register_web_plugins(registry, {"odometry"})` (`srf_localization_web_plugins.hpp`) — `odom` and `odometry/filtered` as position arrows and the robot trail on the 2D/3D views; relays both topics (`/plugins/odometry.js`, no panel) |

## Build

Put srf-engine and srf-tf next to this repo (or pass `-DSRF_ENGINE_DIR=` / `-DSRF_TF_DIR=`; without them they are fetched from GitHub once):

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-tf.git
git clone https://github.com/dooboostore-robotics/srf-localization.git && cd srf-localization
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
ctest --test-dir build --output-on-failure      # srf_localization_tests
```

In your project, after srf-engine and srf-tf:

```cmake
add_subdirectory(../srf-localization srf_localization)
target_link_libraries(my_robot PRIVATE srf_localization::srf_localization)
```

## License

MIT — see [LICENSE](LICENSE).
