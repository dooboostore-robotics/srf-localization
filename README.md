English · [한국어](README_KO.md)

# srf-localization — where the robot is: wheel, point-cloud and visual odometry, and EKF

**Know how far you have come.** Odometry for robots in C++: from wheels, from a depth camera, or from one ordinary camera, with an EKF that adds the gyro. [See it on the site](https://dooboostore-robotics.github.io/package/srf-localization).

```mermaid
flowchart LR
    J["joint_states"] --> W["diff_drive_odometry"]
    P["depth points"] --> I["icp_odometry"]
    C["image,<br/>camera_info"] --> V["visual_odometry"]
    W -- "odom" --> E["ekf"]
    M["imu"] --> E
    E --> F["odometry/filtered,<br/>odom → base"]
    I --> O["odom,<br/>odom → base"]
    V --> O
```

| With wheels | Without wheels | Errors in the open |
|---|---|---|
| Wheel angles become a position. The EKF adds the gyro of the IMU, so the heading drifts less when a wheel slips. | A hand-held depth camera is enough: `icp_odometry` matches each point cloud to the last few seconds. One camera, with or without an IMU, works too. | What was measured, what failed and what has not been tried on a robot computer yet is in [Measured](#measured). |

## Try it: where did the wheels take me?

Two wheels turn for two seconds, the right one a little faster. The robot ends up ahead and to the left:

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

The encoder values are made up here; on a robot the driver publishes `joint_states`. Build it as in [Build](#build).

## What is inside

> **Summary**: **diff_drive_odometry** integrates the wheel angles from `joint_states` into the robot pose in the `odom` frame and publishes `odom` (and the `odom → base_footprint` TF); **icp_odometry** does the same from depth point clouds alone (handheld camera, no wheels, no IMU — like rtabmap_odom `icp_odometry` / KISS-ICP); **visual_odometry** does it from one camera's images, with or without an IMU (like isaac_ros_visual_slam / VINS-Mono); **ekf** fuses wheel odometry and the IMU with an extended Kalman filter and publishes `odometry/filtered` (and the TF). Same roles as ROS 2's diff_drive odometry and robot_localization's ekf_node. Map-based correction (`map → odom`) is [srf-cartographer](https://github.com/dooboostore-robotics/srf-cartographer).

Part of the [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family): one static library, `srf_localization` (CMake target `srf_localization::srf_localization`), built on [srf-engine](https://github.com/dooboostore-robotics/srf-engine) and [srf-tf](https://github.com/dooboostore-robotics/srf-tf). Moved out of srf-engine (was `srf_engine::nodes::DiffDriveOdometry` / `Ekf`). Node names, parameters, topics and TF are unchanged.

| Header | Contents |
|---|---|
| `srf_localization/nodes/diff_drive_odometry_node.hpp` | `DiffDriveOdometryNode`, `ODOM_TOPIC_NAME` — [docs](docs/diff_drive_odometry.md) |
| `srf_localization/nodes/ekf_node.hpp` | `EkfNode`, `FILTERED_TOPIC_NAME` — [docs](docs/ekf.md) |
| `srf_localization/nodes/icp_odometry_node.hpp` | `IcpOdometryNode` (node), `IcpOdometry` (the algorithm, no node) — [below](#icp_odometry--odometry-from-point-clouds-alone) |
| `srf_localization/nodes/visual_odometry_node.hpp` | `VisualOdometryNode` (node), `VisualOdometry` (the algorithm, no node) — [below](#visual_odometry--odometry-from-one-camera-with-or-without-an-imu) |

## Flow

Pick one source of `odom` for a robot. `icp_odometry` and `visual_odometry` can take the `imu` too; without `ekf`, `diff_drive_odometry` publishes the TF itself. How the nodes work inside: [docs/architecture.md](docs/architecture.md). Speed and accuracy: [Measured](#measured).

**3D (robots with altitude, e.g. drones)**: `ekf` with `two_d_mode: false` (opt-in, default `true` = ground robot, unchanged) also estimates `z`, `vy`, `vz` from odom (config indices 2, 7, 8) and publishes them in `odometry/filtered` and the TF. Wheel odometry stays 2D (wheels give no height). Map-based `map → odom` is srf-cartographer; `icp_odometry` here only gives the continuous `odom → base` it corrects.

```cpp
#include "srf_localization/nodes/diff_drive_odometry_node.hpp"
#include "srf_localization/nodes/ekf_node.hpp"

auto odometry = std::make_unique<srf_localization::DiffDriveOdometryNode>(context, "diff_drive_odometry",
    std::map<std::string, srf_engine::ParamValue>{{"wheel_radius", 0.033}, {"wheel_separation", 0.16}, {"publish_tf", false}});
auto ekf = std::make_unique<srf_localization::EkfNode>(context);  // odom + imu → odometry/filtered, odom → base_footprint
```

## icp_odometry — odometry from point clouds alone

For a robot (or a hand-held camera) with no wheel encoders and no IMU: registers each depth point cloud against a local map of the last few seconds and publishes `odom → base_link` every frame, the ROS way. srf-cartographer keeps correcting `map → odom` on top of it, so the map pose stays right while odom drifts slowly.

- **Algorithm** (KISS-ICP style): line-of-sight depth filter (points in the same `depth_filter_angle` ray bin are averaged around their median range first, then range-clipped — depth noise grows as `depth_noise·z²` along the ray only, and averaging in 3D voxels instead tilts floor/wall normals toward the camera so forward motion is under-measured) → voxel downsample (frame at `voxel_size/2` goes into the map, `1.5·voxel_size` is registered) → constant-velocity prediction → point-to-plane ICP, full 6-DoF Gauss-Newton with Geman-McClure weights and KISS-ICP's adaptive correspondence threshold (from how far recent results were from the prediction). Before the passes a few in-place yaw candidates (±24°) are scored on a coarse map (voxel ×4) so a fast turn (> 10° per frame at ~5 Hz) starts near the truth; a coarse pass (coarse map, then a wide neighbourhood) runs before the fine one; a weak pull toward the prediction keeps unseen directions (a single wall, a corridor) on the prediction instead of jumping. Rotations are linearised about the current pose (not the odom origin — far from the origin that turned rotations into sideways slips). Residuals are weighted by the depth noise of the source and map points (`depth_noise·z²` projected on the normal). Normals come from inverse-variance PCA of local-map neighbours; a full voxel replaces its noisiest point. The local map is a voxel hash in `odom` (≤ 20 points per voxel); voxels beyond `local_map_radius` are dropped.
- **Failure**: fewer than 30 correspondences, or a mean residual larger than the expected model error → that frame keeps the prediction (covariance 1.0), the velocity is halved per failed frame (a held camera does not keep spinning), a throttled warning is logged, and publishing never stops.
- **Covariance**: pose covariance = Hessian inverse × residual², per eigen-direction (rotation scaled by the mean range). Directions whose eigenvalue is below 1e-3 of the largest (corridor along-axis, a bare wall) get 1.0 and `degenerate()` is set (throttled warning); they follow the prediction.
  Noise-aware solution remapping (`solution_remapping`, off by default; needs `ground_segmentation` + `hold_tilt`, not with `continuous_time` / wheel — the node rejects other combinations): the eigenvalue test above misses a bare wall, because noisy normals alone give the along-wall direction ~1e-2 of the largest eigenvalue. The expected noise Σ of the Hessian (normal variance λ3 / (N·λ2) from the voxel PCA, point noise along the ray — Hatleskog & Alexis 2024) is accumulated with it; in the space whitened by Σ the information / noise ratio of every direction is reduced by 2 and clipped at 0 (bare-wall directions measured 1.1 – 2.6, real structure > 4). What is left is weighed against the constant-velocity prediction (hand acceleration 2 m/s², 5 rad/s²). The velocity takes only the α–β tracker share β/α of a correction (Kalata 1984), so jitter in a weak direction no longer becomes a velocity that carries the pose away. A direction with no information keeps its last measured velocity: starting or stopping there is not seen without color.
- **Color** (`color_noise`, off by default — Colored ICP, Park et al., ICCV 2017): the brightness of the cloud's `rgb` is matched too. Each voxel fits a brightness plane (gradient d in the surface); the residual (light + d·(p − middle) − C(p)) / |d| acts like a point-to-plane residual along d with σ = `color_noise`/|d|. Only gradients above 3σ are used, a per-frame brightness offset (auto exposure) is eliminated, floor points take part, and the coarse map gives a wider basin. This is what measures a corridor or a bare wall with a pattern; a wall without one still can't be measured. `rgb` 0 means no color (depth points outside the color field of view, realsense-srf `pointcloud.allow_no_texture_points`): such points take part in the geometry only, and brightness is averaged over the colored ones.
- **Leveling to a floor seen late** (`level_to_floor`, off by default — 6-DoF only: the node rejects it together with `ground_segmentation`, `continuous_time` or the wheel model; for one flat floor): when no floor is visible at the start, odom starts from what the mount TF says (e.g. level at 1.3 m). Every 0.1 s the floor plane is looked for among the frame's points and the surface normals of the coarse map — 0.9 – 2.2 m below the sensor, at least 10 % of the points within 4 m, a narrow-side spread of 0.25 m or more, the camera not pitched over 60° or rolled over 25°, and at most 2 % of the frame and of the local map below it. Six equal answers in a row (within 2° and 5 cm) level odom once: height, roll and pitch from the floor; the first sensor position's x · y and the first yaw stay. ICP's map, pose and velocity stay in the first frame and only the published pose is multiplied by the transform, so registration is not interrupted. That frame publishes `<name>/leveled` (PoseStamped, new odom_from_old odom) before odom — maps built until then are tilted, so the receiver starts them over. From then on tilt and height drift are corrected slowly (time constant 2 s) whenever the floor is visible. Nothing closer than 0.9 m is a floor: a plane more than 45° off the up direction known so far is not a floor either (a camera that starts looking down and then up sees the wall ahead where its floor was); a desk top (0.72 m) is 0.64 – 0.88 m below a standing person's camera (real recording); a camera held lower than 0.9 m is therefore not leveled.
- **Holding the tilt on the building's planes** (`level_to_planes`, off by default — needs `level_to_floor`, which knows where up is): the large planes of each frame that are within 8° of horizontal (floor, ceiling, desks) or vertical (walls) add their normal's tilt error (roll · pitch only, never height) to the ICP least squares, weighted like the same points matched to the map. `level_to_floor` alone corrects only the published pose, so ICP's own map stays bent while no floor is in view. Turn it off where walls lean or the ground slopes.
- **Matching the picture** (`photometric`, off by default — needs `color_noise`, 6-DoF only: the node rejects it with `ground_segmentation`, `continuous_time` or the wheel model): the textured points of a recent key frame (replaced after 0.15 m or 8°) are projected into a small brightness picture drawn from the current cloud, and the difference joins the ICP least squares (Steinbrücker et al. 2011; E = E_icp + w·E_rgb as in ElasticFusion). Exposure gain and offset are eliminated (as in DSO) — without the gain, auto exposure looks like motion. Its total size is held at ICP's own, so geometry decides what it sees and the picture decides the rest: in front of a bare wall the sideways position and the turn about the wall's normal. Points with `rgb` 0 (outside the color field of view) are not drawn. Known limit: during a fast in-place turn (~130°/s) the blurred picture pulls the pose sideways by several cm.
- **Gyro** (`enable_imu_fusion`, off by default — 6-DoF only: the node rejects it with `ground_segmentation`, `solution_remapping`, `continuous_time` or the wheel model): a phone or IMU strapped to the camera gives the rotation between frames. The gyro is preintegrated (Forster et al. 2017, shared with `visual_odometry`) and enters the ICP least squares as a prior with its own covariance, next to ICP's information with the expected noise taken out (FAST-LIO, Xu & Zhang 2021). The gyro bias, the mount angle and the time offset are estimated too, so a mount wrong by 5° or stamps wrong by 20 ms are fine. The bias is learned mainly while standing: **hold the camera still for 2 – 5 s at the start**, until then the node runs as without a gyro. Position is not measured by a gyro: along a bare wall the velocity is carried on and fades, the covariance of that direction grows and `degenerate()` is set. Acceleration is not used. When the IMU stops, frames are solved as without it. The IMU is received apart from the clouds, so clouds that pile up do not hold it back. `IcpOdometryNode::gyro_note()` says whether the gyro is used now, and if not, why.
- **Zero velocity** (`enable_zero_velocity_update`, off by default; needs `enable_imu_fusion`): when the gyro and the accelerometer have both been quiet for 0.5 s, the sensor stands still, whatever moves in front of it (ZUPT, Skog et al. 2010). The frame is then not matched: the pose, and the floor correction of `level_to_floor`, stay as they are. For a phone or camera that is put down while people move in front of it. In a synthetic room with a face-sized box swinging 1 m away, the standing camera was dragged 4 cm without it and 0 with it. A hand tremor is above the limits, so it does not hold while carried. An even glide without vibration (a rail, a robot on a smooth floor) looks the same to an IMU: leave it off there. The acceleration must include gravity (REP 145).
- **Footprint frame** (`footprint_frame`, default "" = off — REP 120): publishes `base_link` dropped onto the floor (odom z = 0). `odom → footprint_frame` carries only x · y · yaw; height, roll and pitch are in `footprint_frame → base_frame` (both every frame, same stamp), and the `odom` topic is the footprint. Without it, giving the floor frame as `base_frame` makes that point turn as one body with the camera: tilting a hand-held camera by 18° in place moved it 0.35 m (real recording; 0.03 m with it). `start_height` is the height of `base_frame` above the floor at the start. Leave it off when `footprint → base_link` already exists as a static TF, as on a wheeled robot (two parents).
- **Ground two-step** (`ground_segmentation`, off by default — LeGO-LOAM, Shan & Englot, IROS 2018): points are stood up by the predicted gravity, put on an azimuth × elevation grid (the lidar's column × ring; bin = `depth_filter_angle`), and two elevation-neighbours below the horizon whose connecting slope is within 10° are ground. Step 1 matches ground points to up-facing map voxels (point-to-plane) and solves only [z, roll, pitch]; step 2 matches the rest (walls, edges) and solves only [x, y, yaw]. A frame with fewer than 100 ground correspondences skips step 1: `hold_tilt` = `true` keeps z · roll · pitch from the previous frame (LeGO-LOAM; robots, or sims where the hand does not tilt), `false` lets step 2 solve all six (a hand-held camera tilts while it only sees walls). `flat_floor` matches step 1 against one flat floor (odom z = the first frame's floor height, horizontal surfaces more than 15 cm off it are ignored) instead of the map — a gravity reference for one-floor indoor scenes.
- **Adaptive weighting** (`adaptive_weight`, off by default — GenZ-ICP, Lee et al., RA-L 2025): per correspondence, the map voxel's planarity λ3 / (λ1 + λ2 + λ3) < 0.1 → point-to-plane, else point-to-point (3D residual, J = [I, −[p − t]×]); the two normal equations are mixed with α = planar / all. In the office sim it was worse than point-to-plane alone (the sim's walls are almost all planar), so it is off.
- **Wheel motion model** (`motion_model: wheel` + `wheel_odom_topic` — Kinematic-ICP, Guadagnino et al., ICRA 2025): the first guess is the last pose × the wheel odometry's relative motion, and only the robot-frame forward displacement d and the yaw θ are solved (unicycle arc (d·sinθ/θ, d·(1−cosθ)/θ, θ)); d is regularised toward the wheels by β = 1 / mean residual² at the wheel guess (Ω = diag(β, 0), normal equations divided by N). With dense depth residuals β is large, so the forward distance follows the wheels and the yaw is corrected by ICP (unit test: 3° wheel yaw error → 0.3°; in a corridor the forward distance stays on the wheels).
- **Continuous time** (`continuous_time`, off by default — CT-ICP, Dellenbach et al., ICRA 2022): when the cloud has a per-point time field (`t` or `time`, seconds since `header.stamp` = scan start; Ouster UINT32 ns also read), the begin and end poses of the scan (12 DoF) are solved together; each point uses the pose interpolated at its time (rotation slerp, translation linear), Jacobian [(1−α)·J, α·J]. Between scans: location consistency β·|t_begin − previous t_end|², orientation consistency β·|log(R_begin previous R_endᵀ)|², constant velocity β·|(t_end − t_begin) − previous (t_end − t_begin)|², β = 0.001 × correspondences (CT-ICP defaults; orientation from its hand-held config). The map receives de-skewed points; `pose()` / `odom` is the scan-start pose. Without the time field the frame is registered rigidly (warning). Lidar settings are explicit: `depth_filter_angle: 0`, `depth_noise: 0`, a larger `voxel_size` (rings are far apart). With `ground_segmentation` too, the LeGO-LOAM step 1 runs after the CT solve: ground is picked from the de-skewed points (full resolution) and the [z, roll, pitch] correction D is applied to both poses (D·T_begin, D·T_end — the in-scan motion, i.e. the de-skew, is unchanged); step 2 is the CT solve as is. On the bench lidar recordings it was not better than CT alone (see Accuracy), so keep it off for lidar unless measured.
- **3D**: tracks and publishes the full 6-DoF pose (hand-held motion); cartographer projects it to 2D itself.
- **Threads**: correspondence + accumulation runs on a pool of persistent workers over index ranges (`accumulate()`).
- **GPU** (`device`, default `auto`): the nearest-neighbour search (the 3×3×3 / 5×5×5 voxel scan, 65–85 % of the registration time in a lidar / RealSense profile) runs as an OpenCL kernel, one work-item per point, on the first device of cuda → gpu → mps (srf-engine `select_opencl_device` order); the search runs in float, and a point whose float distances cannot decide it like the CPU would (a second candidate within the float error bound, a distance at the gate, or the point at a voxel boundary — ~1–2 % of points) is returned as undecided and searched again on the CPU in double; so the matches are always the CPU's. Residuals, weights and the JᵀWJ sums stay on the CPU with the same double code, so the pose is bit-identical to `device: cpu`. (An earlier version used the float match as is; a rare different match on a fragile frame split the lidar odometry off — office lidar CT drift 0.6 % → 2.6 %.) Both maps live on the GPU (open-addressing hash + a fixed slot of 20 points per voxel); after each frame only the voxels `update_map` touched or dropped are scattered over. Unit test and 300-frame replays (RealSense + ground segmentation, lidar CT voxel 0.05 / 0.1): pose difference CPU vs GPU exactly 0 on every frame. Incremental upload vs a full re-upload every frame: identical poses over 400 frames with a 4–5 m map radius (voxels dropped and re-added). The chosen device and why is logged at start (`ICP odom: 짝 찾기 장치 cuda (…)`). Built only when srf-engine found OpenCL (`SRF_ENGINE_HAS_OPENCL`); otherwise, or with no GPU / a kernel that fails to build, it runs on the CPU.
- **Accuracy** (measured on or before 2026-12-23, rgbd-slam sim, handheld RealSense, seed 42, offline replay of recorded clouds, odom vs truth): 120 m / 300 s — 0.4–1.3 % end error, ≤ 1.8 m worst at ~9 Hz and ~4.5 Hz; tilt wanders up to 14° and z up to ~0.7 m by default; with `ground_segmentation` tilt stays ≤ 3.4° and z ≤ 0.4 m at a similar end error. At ~3 Hz turns still break it. Hand-held 3D lidar (Mid-360-like, 50–65 m): 0.2–0.4 % end error; `continuous_time` removes the one large failure (voxel 0.2 at 1.2 m/s: 13 % → 0.6 %) and the worst error at voxel 0.1 (0.75 → 0.31 m), but tilts more (up to 10°) and is no better when the rigid fit is already fine. Adding `ground_segmentation` to CT: sim lidar2 z error max 1.57 → 0.08 m and tilt max 9.9 → 3.7° at the same end error, lidar1 unchanged; on the bench recordings (office / coworking hand-held lidar, with cartographer) odom z max 0.21 → 0.07 m (office) but office odom drift 0.56 → 6.1 % (coworking 0.05 % both) — not better overall.
- **Cost** (24-core laptop, Release, CPU): 14 – 18 ms per 424x240 cloud (~92k points) on average, 18 – 37 ms worst, in the unit test while other work ran (load average 14 – 16, 2026-12-24; 30 – 37 ms when the load rose to 25). Three real D435 recordings (2026-12-23) paced at 30 fps (4 cm voxels, 6-DoF, color, 12 workers, load 5–9): median 10–15 ms, 95 % 19–22 ms. Neighbour voxels are visited nearest first and one that can't hold a closer point is not opened (same matches as scanning all 27 / 125).
  CPU vs GPU (2026-12-23 or before, RTX 5060 Laptop, offline replay of 300 sim frames, ms per frame, pose identical on both; idle = load average 1.5–4, "4 cores" = `taskset` to 4 cores with the default 24 workers, load 3–11):

  | Cloud | CPU idle | GPU idle | CPU 4 cores | GPU 4 cores |
  |---|---|---|---|---|
  | RealSense, `ground_segmentation` | 25.6 | 24.2 | 16.8 | 13.5 |
  | Lidar CT, voxel 0.05 | 53.8 | 65.8 | 116.7 | 47.8 |
  | Lidar CT, voxel 0.1 | 25.4 | 42.6 | 45.2 | 20.4 |
  | Lidar CT, voxel 0.2 | 10.3 | 15.1 | 14.4 | 9.6 |

  On an idle 24-core machine the CPU is as fast or faster (the per-pass CPU work around the kernel — placing points, re-checking undecided ones, summing — runs on all workers either way); when the CPU is limited or busy the GPU is 1.2–2.4× faster and keeps lidar at 10 Hz (< 100 ms) where the CPU does not (voxel 0.05: 117 ms). Use `device: auto` on a busy or small CPU, `cpu` on an idle many-core one.

| Direction | Name | Type | Description |
|---|---|---|---|
| In | `points_topic` (default `camera/depth/color/points`) | `sensor_msgs/PointCloud2` | Depth cloud in the camera frame (x · y · z FLOAT32), `QOS_SENSOR_DATA` |
| In | `tf_static` / `tf` | `tf2_msgs/TFMessage` | `base_frame → cloud frame` (robot_state_publisher). Frames without it are dropped with a warning |
| In | `wheel_odom_topic` (only `motion_model: wheel`) | `nav_msgs/Odometry` | Wheel odometry; its relative motion between clouds is the first guess. Clouds before the first message are dropped |
| In | `imu_topic` (only `enable_imu_fusion`) | `sensor_msgs/Imu` | Gyro; clouds wait for it, at most 5 clouds or 0.3 s |
| Out | `odom` | `nav_msgs/Odometry` | `frame_id` = `odom_frame`, `child_frame_id` = `base_frame` (`footprint_frame` when it is set); twist in the child frame |
| Out | `tf` | `tf2_msgs/TFMessage` | `odom_frame → base_frame` (when `publish_tf`); with `footprint_frame`: `odom_frame → footprint_frame → base_frame` |
| Out | `<name>/leveled` (only `level_to_floor`) | `geometry_msgs/PoseStamped` | Once, when odom is leveled: the new odom seen from the old one |

| Parameter | Type | Default | Description |
|---|---|---|---|
| `points_topic` | string | `"camera/depth/color/points"` | Input cloud topic (read-only) |
| `odom_frame` | string | `"odom"` | Parent frame |
| `base_frame` | string | `"base_link"` | Child frame |
| `footprint_frame` | string | `""` | Frame dropped onto the floor (e.g. `base_footprint`): `odom → footprint` has x · y · yaw, the rest is `footprint → base_frame`. `""` = off (read-only) |
| `start_height` | double | `0.0` | Height of `base_frame` above the floor at the start (m) (read-only) |
| `publish_tf` | bool | `true` | Publish `odom → base_frame` (`false` when an EKF publishes it) |
| `voxel_size` | double | `0.05` | Local map voxel (m), > 0 (read-only) |
| `min_range` / `max_range` | double | `0.2` / `8.0` | Points closer / farther than this from the sensor are dropped (m) (read-only). Far walls are what measure forward motion and yaw |
| `local_map_radius` | double | `10.0` | Map voxels farther than this from the current pose are dropped (m) (read-only) |
| `max_iterations` | int | `30` | Gauss-Newton iterations per pass (read-only) |
| `convergence_criterion` | double | `1e-4` | Stop when one step's `\|δ\|` (m · rad) is below this (read-only) |
| `threads` | int | `0` | Worker threads, `0` = all cores (read-only) |
| `depth_noise` | double | `0.005` | Depth noise σ at 1 m (m); σ = `depth_noise·z²` (RealSense D435). `0` = range-independent (read-only) |
| `depth_filter_angle` | double | `0.02` | Line-of-sight bin (rad) whose points are averaged first; `0` = off (read-only) |
| `ground_segmentation` | bool | `false` | LeGO-LOAM two-step: ground → z · roll · pitch, rest → x · y · yaw (read-only) |
| `hold_tilt` | bool | `true` | No ground seen: keep z · roll · pitch (`true`) or solve them from walls (`false`, hand-held) (read-only) |
| `flat_floor` | bool | `false` | Step 1 against one flat floor (first frame's floor height) instead of the map; needs `ground_segmentation` (read-only) |
| `adaptive_weight` | bool | `false` | GenZ-ICP point-to-plane / point-to-point mix by planarity (read-only) |
| `solution_remapping` | bool | `false` | Take the expected noise out of the Hessian, weigh the rest against the constant-velocity prediction, α–β velocity; needs `ground_segmentation` + `hold_tilt` (read-only) |
| `level_to_floor` | bool | `false` | Level odom to gravity when the floor comes into view (publishes `<name>/leveled`), then correct tilt and height drift slowly. 6-DoF only (read-only) |
| `level_to_planes` | bool | `false` | Hold roll · pitch on horizontal and vertical planes inside ICP; needs `level_to_floor` (read-only) |
| `photometric` | bool | `false` | Match the brightness of a recent key frame together with ICP (bare walls); needs `color_noise`, 6-DoF only (read-only) |
| `max_normal_angle` | double | `0.0` | Drop a match whose surface in the frame and in the map differ by more than this (rad), `0` = off. Fine stage only; not with `continuous_time` or the wheel model (read-only) |
| `reject_depth_edges` | bool | `false` | Do not match points on an edge where the depth jumps to another surface (they still go into the map); not with `continuous_time` or the wheel model (read-only) |
| `photometric_depth_check` | bool | `false` | Leave a key point out of the brightness match when something nearer is now seen at its pixel (it is hidden); needs `photometric` (read-only) |
| `reject_free_space_points` | bool | `false` | Drop points that appear where recent frames saw past them (a person walking in), from both matching and the map. Cannot drop what appears in front of something unseen (beyond 8 m, depth holes) or what was there from the start; it may fail where only a far wall holds the forward direction. Standing in a synthetic corridor, drag off → on: 1.62 → 0.10 m (end wall 4.5 m, person up to 1.7 m), but 2.01 → 1.97 m (end wall 6 m, person up to 1.3 m); from an end wall at 5 m the pose is dragged once the person is about 2.2 m away. The lowest 30 cm of the person stay (the floor right behind them is within the depth tolerance), and a far wall is too weak to outvote them. For depth cameras; not with `continuous_time` (read-only) |
| `enable_imu_fusion` | bool | `false` | Take the rotation between frames from a gyro (`imu_topic`); needs the `base_frame` → IMU TF. 6-DoF only (read-only) |
| `enable_zero_velocity_update` | bool | `false` | Keep the pose while the IMU is quiet (the sensor stands still); needs `enable_imu_fusion` and an acceleration with gravity. Not for something that glides without vibration (read-only) |
| `imu_topic` | string | `"imu/data"` | `sensor_msgs/Imu`; `angular_velocity`, and `linear_acceleration` with `enable_zero_velocity_update` (read-only) |
| `imu_time_offset` | double | `0.0` | s the IMU's stamps are late against the cloud's (read-only) |
| `gyro_noise_density` · `gyro_random_walk` | double | `0.000244` · `0.000019393` | as in `visual_odometry` (read-only) |
| `gyro_bias_sigma` | double | `0.02` | How unknown the gyro bias is at the start (σ, rad/s). By default it is learned while standing still. Hold it at `0.0001` for a phone that removes its own bias (iPhone). **Holding ruins a device whose real bias is large**: at 0.01 rad/s the yaw was off by 24 – 30°. Measure first: leave it on a desk for 30 s, and hold only if the mean `angular_velocity` is under 0.001 rad/s on each axis (read-only) |
| `color_noise` | double | `0.0` | Colored ICP on the cloud's `rgb`: brightness σ (0 – 1); `0` = off, `0.03` for a RealSense. Not used with `continuous_time` / wheel (read-only) |
| `motion_model` | string | `"constant_velocity"` | `constant_velocity` (KISS-ICP) or `wheel` (Kinematic-ICP) (read-only) |
| `wheel_odom_topic` | string | `""` | `nav_msgs/Odometry` of the wheels; required for `wheel` (read-only) |
| `continuous_time` | bool | `false` | CT-ICP begin/end poses per scan from the per-point time field; with `ground_segmentation` the ground step runs after it (read-only) |
| `device` | string | `"auto"` | Nearest-neighbour search on: `auto` · `cuda` · `gpu` · `mps` (OpenCL GPU, tried in the order cuda → gpu → mps from the one named) or `cpu`. Falls back to the CPU when there is none (read-only) |

```cpp
#include "srf_localization/nodes/icp_odometry_node.hpp"

auto icp = std::make_unique<srf_localization::IcpOdometryNode>(context);  // camera/depth/color/points → odom, odom → base_link
```

References (formulas only, no code copied): KISS-ICP — Vizzo et al., "KISS-ICP: In Defense of Point-to-Point ICP — Simple, Accurate, and Robust Registration If Done the Right Way", RA-L 2023; LeGO-LOAM — Shan & Englot, "LeGO-LOAM: Lightweight and Ground-Optimized Lidar Odometry and Mapping on Variable Terrain", IROS 2018, pp. 4758–4765; GenZ-ICP — Lee et al., "GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting", RA-L 2025; Kinematic-ICP — Guadagnino et al., "Kinematic-ICP: Enhancing LiDAR Odometry with Kinematic Constraints for Wheeled Mobile Robots Moving on Planar Surfaces", ICRA 2025 (arXiv:2410.10277); CT-ICP — Dellenbach et al., "CT-ICP: Real-time Elastic LiDAR Odometry with Loop Closure", ICRA 2022 (arXiv:2109.12979); Solution remapping — Zhang, Kaess & Singh, "On Degeneracy of Optimization-based State Estimation Problems", ICRA 2016; noise-aware degeneracy — Hatleskog & Alexis, "Probabilistic Degeneracy Detection for Point-to-Plane Error Minimization", RA-L 2024 (arXiv:2410.10784); Colored ICP — Park, Zhou & Koltun, "Colored Point Cloud Registration Revisited", ICCV 2017; photometric term — Steinbrücker, Sturm & Cremers, "Real-Time Visual Odometry from Dense RGB-D Images", ICCV Workshops 2011, and Whelan et al., "ElasticFusion: Dense SLAM Without A Pose Graph", RSS 2015; exposure gain and offset — Engel, Koltun & Cremers, "Direct Sparse Odometry", IEEE T-PAMI 2018; α–β gains — Kalata, "The Tracking Index", IEEE T-AES 1984.

Limits: a scene with no geometry and no color pattern along one direction (a plain corridor, one flat wall) can't be measured along it — odom keeps the prediction there and drifts; cartographer's map correction is what brings it back. There is no reset service (recreate the node).

## visual_odometry — odometry from one camera, with or without an IMU

No depth, no wheels: one camera's images and its `camera_info`, and optionally an IMU. The same front end and the same optimization serve both; the IMU only adds its terms.

| `enable_imu_fusion` | Scale | What comes out |
|---|---|---|
| `false` (default) | **Unknown.** Lengths in `odom`, `tf` and `points` are not meters (the middle depth of the first scene is 1). The position variance in `odom` is `1e6` and diagnostics say so. `tf` cannot carry that warning: do not feed it to a consumer that needs meters | from the first sideways movement |
| `false` + `camera_height` | Meters, from the height you measured: the floor points must lie on the floor. Needs a floor with some pattern in view, and loses it at bare walls (below) | nothing until the floor is found |
| `true` | Meters, from the IMU | nothing until the scale is known to 5 % (1 σ): it needs a walk, 5 – 10 s of it. Standing still or gliding evenly tells nothing |

- **Front end**: Shi–Tomasi corners, tracked by KLT against the last *keyframe* (not the last image, so small errors and passers-by do not add up), with an affine warp for slanted floors and walls. Where to look comes from the gyro, or from aligning the small blurred image (PTAM).
- **Start**: two views solved both as a room (rotation + direction) and as one plane (homography); a third view picks between a plane's two answers. It does not start while the camera is turning.
- **Back end**: sliding window of 10 keyframes + the current image, robust Levenberg–Marquardt over poses and inverse depths; keyframes that leave are folded into a prior (marginalization). With the IMU: preintegration (Forster et al.), velocities and gyro / accelerometer biases join; scale, gravity and biases are first found from the visual track alone (ORB-SLAM3's inertial-only step).
- **Lost**: too few points that agree for 0.5 s (3 s with the IMU, which bridges the gap). It then looks for a place it has seen (BRIEF + pose from 3D points) and continues there, or after 1 s starts over: `restarts` counts these — scale and position do not carry over. While lost nothing is published.

| Dir | Topic (parameter) | Type | |
|---|---|---|---|
| In | `camera/color/image_raw` (`image_topic`) | `sensor_msgs/Image` | `jpeg`, `rgb8`, `bgr8` |
| In | `camera/color/camera_info` (`camera_info_topic`) | `sensor_msgs/CameraInfo` | `plumb_bob` or no distortion. Required |
| In | `imu/data` (`imu_topic`) | `sensor_msgs/Imu` | with `enable_imu_fusion`. Acceleration **with** gravity (REP 145) |
| In | `tf_static` | `tf2_msgs/TFMessage` | `base_frame` → camera and IMU frames (the `frame_id` of their messages) |
| Out | `odom` · `tf` | `nav_msgs/Odometry` | `odom_frame → base_frame`, 6-DoF. Switches: `enable_odom` · `publish_tf` |
| Out | `points` (`points_topic`) | `sensor_msgs/PointCloud2` | the feature map in `odom_frame`, latched. Switch: `enable_points` |
| Out | `diagnostics` | `diagnostic_msgs/DiagnosticArray` | `visual odometry`: WARN while the scale is unknown, ERROR while lost; `mode`, `scale`, `scale_sigma`, `tracked`, `keyframes`, `lost`, `relocalized`, `restarts`, `scale_breaks`, `frame_ms`, `last_frame_ms` |

With `odom`, `tf` and `points` all switched off the images are not even decoded.

| Parameter | Default | |
|---|---|---|
| `enable_imu_fusion` | `false` | name and default of isaac_ros_visual_slam (read-only) |
| `camera_height` | `0.0` | m from the floor to the camera when it starts, `0` = unknown. Walk holding it at about that height (±10 cm). Ignored with the IMU (read-only) |
| `imu_time_offset` | `0.0` | s the IMU's stamps are late against the camera's (read-only) |
| `imu_gravity_removed` | `false` | `true` when the phone app sends acceleration without gravity (iOS user acceleration): it is put back with the orientation of the same message (read-only) |
| `gyro_noise_density` · `gyro_random_walk` · `accel_noise_density` · `accel_random_walk` | `0.000244` · `0.000019393` · `0.001862` · `0.003` | as in isaac_ros_visual_slam (read-only) |
| `odom_frame` · `base_frame` | `"odom"` · `"base_link"` | `base_frame` is read-only |
| `publish_tf` · `points_period` · `diagnostics_period` | `true` · `1.0` · `1.0` | |
| `max_features` · `window` · `keyframe_parallax` | `200` · `10` · `20.0` | points (50 – 2000), keyframes (4 – 40), px at 640 wide (read-only) |

```cpp
#include "srf_localization/nodes/visual_odometry_node.hpp"

auto vo = std::make_unique<srf_localization::VisualOdometryNode>(context, "visual_odometry", std::map<std::string, srf_engine::ParamValue>{{"enable_imu_fusion", true}});
```

**The time offset and the mounting angle of the IMU decide whether it works.** Simulated 60 m walks (2026-12-23, SE(3) error, two walks): exact 0.05 m · 5 ms off 0.26 – 0.34 m · 10 ms off 0.5 – 0.7 m (scale 8 – 13 % wrong) · 2° off about each axis 0.9 m · 3 cm off 0.08 m. Measure them (`rgbd_slam_phone_align` in srf-examples), do not guess.

Simulated walks (srf-examples rgbd-slam, hand tremor, 30 ms exposure blur, JPEG, 100 Hz phone IMU with the noise of a BMI160; exact time offset and mounting; 2026-12-23). The last four were recorded and opened once, after the code was frozen; errors count from the first published pose:

| Walk | rgb + imu: SE(3) error · scale | from first step to meters | rgb + `camera_height`: SE(3) | rgb: error after fitting the scale |
|---|---|---|---|---|
| classroom 31, 61 m | 0.084 m · 1.000 | 2 s | 2.7 m | 2.8 m |
| classroom 32, 57 m | 0.051 m · 1.000 | 7 s | 1.6 m | 5.1 m |
| office 31, 25 m | 0.079 m · 1.005 | 8 s | none | 3.1 m |
| coworking 31, 20 m | 0.040 m · 1.004 | 18 s | 3.4 m | 4.5 m |

- **With the IMU** all 18 walks worked: 0.04 – 0.09 m, one 0.18 m. It once took 40 s of walking to find the scale (white floor, bare walls). The same walk started eight times a little differently (two walks): 16 of 16, at most 0.14 m. Turning in place for 1150°: yaw within 0.8°, position off by 0.3 – 0.6 m.
- **Images alone** did not meet the goal (2 % of the way, scale steady within 1.3×) in any walk that turns 100° in front of a bare wall: the scale changes 5 – 100×. `camera_height` kept it in 2 of 10 classroom walks (0.3 and 0.5 m), not in the office.
- 640×360, one core: 13 ms a frame, 95 % under 26 ms.
- **Not yet run on a real recording of color images.**

Limits: images alone lose the scale whenever the camera turns in place or faces a bare wall (counted in `scale_breaks` and `restarts`), and follow a person who walks along in view. Rolling shutter is not modelled (a D435's color image is read over about 28 ms) and the time offset is not estimated online. There is no loop closure: drift stays until srf-cartographer or another map corrects it.

References (formulas only, no code copied): Forster et al., "On-Manifold Preintegration for Real-Time Visual-Inertial Odometry", T-RO 2017; Qin, Li & Shen, "VINS-Mono", T-RO 2018; Campos et al., "ORB-SLAM3", T-RO 2021; Klein & Murray, "Improving the Agility of Keyframe-Based SLAM", ECCV 2008; Shi & Tomasi, "Good Features to Track", CVPR 1994; Baker & Matthews, "Lucas–Kanade 20 Years On", IJCV 2004; Ma et al., "An Invitation to 3-D Vision", 2004 (homography decomposition); Calonder et al., "BRIEF", ECCV 2010.

## Viewer plugin

![A simulated robot from above on its map with two arrows: pink odom from the wheels and blue odometry/filtered from the EKF](docs/images/odometry-arrows.png)

*The web plugin in simulation, after about 5 m of driving: `odom` (pink, wheels only) has turned away from `odometry/filtered` (blue, wheels + gyro).*

The viewer plugins for this library live here in `viz/` (like srf-nav's). Each is built only where its srf-viz target (`srf_viz::web`, `srf_viz::qt`, `srf_viz::tui`) exists:

| Viewer | Target | Register |
|---|---|---|
| Web | `srf_localization::viz_web` | `srf_localization::viz::register_web_plugins(registry, {"odometry"})` (`srf_localization_web_plugins.hpp`) — `odom` and `odometry/filtered` as position arrows and the robot trail on the 2D/3D views; relays both topics (`viz/web/front/index.ts`, built into `artifacts/viz/web/srf_localization.js`; no panel) |
| Qt | `srf_localization::viz_qt` | `srf_localization::viz::register_qt_plugins(registry, {"odometry"})` (`srf_localization_qt_plugins.hpp`) — a panel with pose and velocity of both topics and the gap between them |
| Terminal | `srf_localization::viz_tui` | `registry.add("odometry", [] { return std::make_unique<srf_localization::viz::OdometryTuiPlugin>(); })` (`tui/odometry_plugin.hpp`) — arrows on the map and a page with the same numbers and the speed over time |

## Measured

`icp_odometry` in synthetic scenes (unit tests, one run with a fixed seed, 2026-12-24, CPU):

| Situation | Setting | Error |
|---|---|---|
| Hand-held walk in a room, 2.5 m, 10 Hz | defaults | 0.2 cm at the end |
| The same at 5.5 Hz with depth noise | defaults | 0.7 cm |
| Corridor, pattern on walls and floor, 2 m forward | `color_noise` 0 → 0.03 | **2 m** (not seen at all) → 0.6 cm |
| Bare wall close in front, 0.75 m sideways | `photometric` off → on | **58 cm, 28°** → 0.6 cm, 0.7° |
| Turning past bare walls | `enable_imu_fusion` off → on | **12 m** → 13 cm |
| A person walks into view, camera still | `reject_free_space_points` off → on | **162 cm** → 10 cm (more cases in the parameter table) |

Real: seven hand-held D435 + iPhone recordings in a maze of about 440 × 380 cm, each replayed with three voxel sizes (2026-12-23). A replay succeeds when it is never more than 5° and 30 cm off the maze:

| `gyro_bias_sigma` | odometry alone | with loops closed by srf-cartographer |
|---|---|---|
| `0.02` (default) | 12 / 21 | 13 / 21 |
| `0.0001` (iPhone) | 12 / 21 | 18 / 21 (three of the five more are close to the limit) |

Time per cloud: *Cost* [above](#icp_odometry--odometry-from-point-clouds-alone). `visual_odometry`: the walks in [its section](#visual_odometry--odometry-from-one-camera-with-or-without-an-imu). Neither has been measured on a robot's computer (Raspberry Pi) yet.

## Build

Needs libjpeg (`libjpeg-dev`; macOS: `brew install jpeg-turbo`) besides what srf-engine needs. Put srf-engine and srf-tf next to this repo (or pass `-DSRF_ENGINE_DIR=` / `-DSRF_TF_DIR=`; without them they are fetched from GitHub once):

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
