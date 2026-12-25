English · [한국어](architecture_KO.md)

# Architecture

> **Summary**: Four nodes that do not call each other: `diff_drive_odometry`, `icp_odometry`, `visual_odometry` and `ekf`. They meet only in topics (`odom`, `imu`, `tf`). The algorithms of `icp_odometry` and `visual_odometry` are classes without a node, so they can be used on their own. Parameters and topics are in the [README](../README.md), [diff_drive_odometry](diff_drive_odometry.md) and [ekf](ekf.md).

## Parts

```mermaid
flowchart LR
    subgraph IC["icp_odometry"]
        D["filter,<br/>downsample"] --> S["start guess"]
        S --> R["match and solve"]
        R --> LM["local map"]
        LM --> R
    end
    subgraph VI["visual_odometry"]
        K["track corners"] --> B["start from<br/>two views"]
        K --> WI["sliding window"]
        B --> WI
        WI --> PL["places seen"]
        PL --> K
    end
    P["points"] --> D
    G["imu/data"] --> S
    G --> WI
    C["image"] --> K
```

| Part | Code | What it does |
|---|---|---|
| wheels | `diff_drive_odometry_node.cpp` | Adds up wheel angles; drops a jump of the encoder |
| EKF | `ekf_node.cpp` | Queue, sort by time, predict, correct |
| ICP node | `icp_odometry_node.cpp` (`IcpOdometryNode`) | Topics, TF, waiting for the gyro, footprint frame |
| ICP | `icp_odometry_node.cpp` (`IcpOdometry`) | Depth filter, matching, solving, local map, covariance, leveling |
| ICP on the GPU | `icp_odometry_opencl` | Finds the nearest points; the rest stays on the CPU |
| visual node | `visual_odometry_node.cpp` | Topics, TF, waiting for the IMU, diagnostics |
| visual | `visual_odometry.cpp` | States, scale, finding a place again |
| corners | `visual_tracker` | Finds corners and follows them |
| start | `visual_init` | First two views; scale and gravity from the IMU |
| window | `visual_window` | Solves the last keyframes together |
| gyro math | `visual_imu.hpp` | IMU samples between two images added up; shared with ICP |

All of it is in `src/nodes/`.

## Threads

```mermaid
flowchart LR
    subgraph ST["strand of icp_odometry"]
        A["take points,<br/>solve, publish"]
    end
    subgraph RE["any executor thread"]
        M["put imu<br/>in a box"]
    end
    subgraph PO["worker pool"]
        W["match a part<br/>of the points"]
    end
    M -- "box with a lock" --> A
    A -- "split" --> W
    W -- "sum" --> A
```

- Every node does its work on its own strand: one message or timer at a time.
- `icp_odometry` keeps `threads` workers (all cores by default) for matching. The strand works too and waits for them.
- The IMU of `icp_odometry` is received outside the strand (`CallbackGroup::Reentrant`): clouds that pile up do not hold it back. The box keeps the last 20 000 samples.
- `visual_odometry` uses no thread of its own: an image is solved on the strand.
- `ekf` callbacks only put measurements in a queue; the timer (`frequency`) does the work.

## Flow

One cloud in `icp_odometry` with the gyro on:

```mermaid
sequenceDiagram
    participant C as camera
    participant I as IMU
    participant N as icp_odometry
    participant R as receivers of odom
    C->>N: points
    I->>N: imu/data
    Note over N: wait until the IMU covers the cloud,<br/>at most 5 clouds or 0.3 s
    alt no TF from base_frame to the cloud, or an old stamp
        N->>N: drop the cloud, warn
    else
        N->>N: filter, guess, match, solve
        opt too few matches or too large an error
            N->>N: keep the guess, variance 1, halve the speed
        end
        N->>N: add the cloud to the local map
        opt first time the floor is sure
            N->>R: leveled (new odom from old)
        end
        N->>R: odom, tf
    end
```

A failed cloud does not stop `odom`: the guess is published with a large variance. The cloud still goes into the local map, otherwise the node could never catch on again in a new place.

## States

`visual_odometry` says its state in `diagnostics`:

```mermaid
stateDiagram-v2
    [*] --> starting
    starting --> tracking: two views solved
    tracking --> lost: too few points, or a gap in the images
    lost --> tracking: place found again
    lost --> starting: not found for 1 s
```

- `tracking` alone does not mean meters. With `enable_imu_fusion` or `camera_height`, `odom` is published only once the scale is known.
- `lost` → `tracking` goes on in the same `odom`. `lost` → `starting` counts in `restarts`: scale and place do not carry over.
- Too few points means 0.5 s, or 3 s with the IMU.
- A stamp that goes back (a recording played again) starts the node over.

`icp_odometry` has no such states. With `level_to_floor` odom is leveled once; `gyro_note()` says whether the gyro is used now, and if not, why.

## Messages

This library defines no messages. It uses `nav_msgs`, `sensor_msgs`, `tf2_msgs`, `geometry_msgs` and `diagnostic_msgs` of [srf-engine](https://github.com/dooboostore-robotics/srf-engine).
