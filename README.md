# Robomaster_ws

A ROS2 LiDAR–IMU SLAM and prior-map localization workspace
for mobile robots using Livox MID360S LiDAR.

## 1. Features

- Tightly coupled LiDAR–IMU odometry using IESKF
- LiDAR motion compensation
- Ground constraints with piecewise-frozen references
- Wall heading constraints
- Scan Context loop detection
- Pose graph optimization
- Point cloud map and trajectory export
- Real and virtual Scan Context databases
- Initial global relocalization
- Multi-frame consistency verification
- Continuous point-to-plane prior-map localization
- RViz visualization
- Multithreaded registration target preparation

Navigation, path planning and vehicle control are not included.

## 2. Workspace structure

    Robomaster_ws/
    ├── README.md
    ├── install_dependencies.sh
    ├── build.sh
    ├── setup.bash
    ├── dependencies/
    │   └── Livox-SDK2/
    └── src/
        ├── livox_ros_driver2/
        └── slam/

Bundled dependencies:

- Livox-SDK2: v1.3.1
- livox_ros_driver2: 1.2.6
- g2o: bundled with the SLAM package

The Livox SDK is built locally inside this workspace.
No global Livox SDK installation is required.

## 3. System requirements

Validated build environment:

- Ubuntu 22.04
- ROS2 Humble
- GCC 11
- C++17
- PCL 1.12
- Eigen 3.4

Ubuntu 24.04 / ROS2 Jazzy is supported by the build
script as a target configuration but has not been tested.

The default build uses CPU processing.
An NVIDIA GPU and CUDA are not required.

## 4. Installation

Install ROS2 Humble or Jazzy before proceeding. The scripts automatically detect the installed ROS2 distribution.

Open a terminal in the workspace directory:

```bash
bash install_dependencies.sh
bash build.sh
source setup.bash
```

For an experimental ROS2 Jazzy build:

```bash
bash install_dependencies.sh jazzy
bash build.sh jazzy 2
source setup.bash
```

The second build argument specifies the compilation
parallelism. Reduce it if memory is insufficient.

Do not use the original Livox driver build.sh inside
src/livox_ros_driver2. Use the workspace-level build.sh.

## 5. MID360S network configuration

Configuration file:

    src/livox_ros_driver2/config/MID360s_config.json

Default example addresses:

    Host computer: 192.168.1.5
    MID360S:       192.168.1.12
    Subnet mask:   255.255.255.0

These addresses must match the actual network configuration.

After editing the source configuration, update the installed
configuration before starting the official driver launch:

```bash
source setup.bash

cp src/livox_ros_driver2/config/MID360s_config.json \
   "$(ros2 pkg prefix --share livox_ros_driver2)/config/"
```

Keep driver-level extrinsic transformations at zero unless
the sensor frame conversion has been explicitly verified.

## 6. Start the LiDAR driver

Terminal 1:

```bash
cd Robomaster_ws
source setup.bash

ros2 launch livox_ros_driver2 rviz_MID360s_launch.py
```

The supplied official launch uses:

- PointCloud2 output
- 10 Hz point cloud publication
- Internal IMU
- Shared LiDAR topics

Expected topics:

    /livox/lidar
    /livox/imu

Check the actual published messages:

```bash
ros2 topic list
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic info /livox/lidar -v
ros2 topic echo /livox/imu --once
```

Verify the point cloud timestamp fields, IMU units,
sensor timestamps and QoS compatibility before mapping.

## 7. Sensor calibration

SLAM configuration:

    src/slam/config/mid360s.yaml

Important parameters:

    lidar_type
    lidar_topic
    imu_topic
    imu_acceleration_scale
    imu_extrinsic_q_il_x
    imu_extrinsic_q_il_y
    imu_extrinsic_q_il_z
    imu_extrinsic_q_il_w
    imu_extrinsic_p_il_x
    imu_extrinsic_p_il_y
    imu_extrinsic_p_il_z

The supplied extrinsics are reference values only.
They must be verified for the actual sensor installation.

When the stationary acceleration magnitude is approximately
1 g, use imu_acceleration_scale: 9.80665.

When acceleration is already expressed in m/s² and the
stationary magnitude is approximately 9.81, use 1.0.

Do not convert acceleration twice.

Keep the sensor stationary during IMU initialization.

## 8. SLAM mapping

Terminal 2:

```bash
cd Robomaster_ws
source setup.bash

ros2 launch slam lio.launch.py \
    params_file:="$PWD/src/slam/config/mid360s.yaml" \
    profile:=outdoor \
    ground_constraint_enable:=true \
    wall_constraint_enable:=true \
    backend_loop_closure_enable:=true \
    loop_verifier_backend:=cpu \
    prepare_target_threads:=4 \
    rviz:=true
```

Use profile:=indoor for indoor environments.

The structural constraints and loop closure can be
enabled or disabled independently.

The default output directory is:

    ~/slam_output/

## 9. Save maps and the real SC database

Stop robot motion and allow pending mapping and backend
operations to finish.

Keep the SLAM node running.

```bash
ros2 service call /save_slam_maps std_srvs/srv/Trigger "{}"
```

Only use a snapshot when the service returns success=True.

The snapshot contains:

    maps/
        raw_keyframe_map.pcd
        optimized_map.pcd
        refined_map.pcd
    trajectory/
        frontend_trajectory.csv
        optimized_trajectory.csv
        pose_graph_before_trajectory.csv
    relocalization/
        manifest.json
        keyframe_poses.csv
        sc_descriptors.bin
        keyframes/

If export reports a missing optimized PoseGraph node,
allow the backend to finish and retry the save.

An intermittent snapshot consistency issue was observed
during development. Retrying is a workaround, not a
confirmed permanent fix.

## 10. Generate virtual Scan Context

Replace SAVE with the successful snapshot directory.

```bash
source setup.bash

SAVE="/absolute/path/to/saved/snapshot"

ros2 run slam prepare_virtual_sc \
    --map "$SAVE/maps/refined_map.pcd" \
    --real-db "$SAVE/relocalization" \
    --output "$SAVE/virtual_sc_v1" \
    --step 3.0
```

The output directory must not already exist.

Both real and virtual descriptors are used for
global relocalization.

## 11. Initial and continuous localization

Start the Livox driver as described above.

Terminal 2:

```bash
source setup.bash

ros2 launch slam lio.launch.py \
    params_file:="$PWD/src/slam/config/mid360s.yaml" \
    backend_loop_closure_enable:=false \
    ground_constraint_enable:=true \
    wall_constraint_enable:=true \
    loop_verifier_backend:=cpu \
    rviz:=false
```

Terminal 3:

```bash
source setup.bash

SAVE="/absolute/path/to/saved/snapshot"

ros2 launch slam relocalization.launch.py \
    prior_map_file:="$SAVE/maps/refined_map.pcd" \
    database_dir:="$SAVE/relocalization" \
    virtual_sc_database_dir:="$SAVE/virtual_sc_v1" \
    tracking_enabled:=true \
    publish_prior_map:=false
```

The localization pipeline uses:

- Real and virtual Scan Context retrieval
- Top-K candidate search (K=10)
- ICP registration
- Multi-frame consistency verification
- Initial global pose acceptance
- Continuous point-to-plane registration at 0.5 Hz

Verify localization before consuming the global pose.

## 12. RViz visualization

```bash
source setup.bash

rviz2 -d src/slam/config/relocalization.rviz
```

Important ROS topics:

    /lidar_odometry
    /corrected_odometry
    /fr_slam/current_scan
    /fr_slam/relocalization/global_pose
    /fr_slam/relocalization/prior_map_cloud

## 13. Validation status

Completed:

- Independent CPU build on ROS2 Humble
- Integrated Livox SDK, driver and SLAM compilation
- Livox MID-360 CustomMsg dataset mapping
- Point cloud and trajectory export
- Real and virtual SC database generation
- Initial global relocalization
- Seven successful continuous localization registrations

The localization test used a map and replay from the
same dataset. It is a functional test, not an independent
accuracy benchmark.

Not yet validated:

- MID360S physical sensor operation
- MID360S live PointCloud2 timestamp compatibility
- ROS2 Jazzy compilation and runtime
- CUDA-enabled build
- Independent dataset localization accuracy
- Full loop closure and loop-triggered PGO regression
- Permanent resolution of asynchronous snapshot consistency

## 14. Licenses

The SLAM package declares the Apache-2.0 license.

Livox-SDK2, livox_ros_driver2, g2o and their bundled
dependencies retain their original licenses.

See the LICENSE, COPYING and related license files
in the corresponding source directories.

Upstream projects:

- https://github.com/Livox-SDK/Livox-SDK2
- https://github.com/Livox-SDK/livox_ros_driver2
- https://github.com/RainerKuemmerle/g2o

