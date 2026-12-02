# point_lio_unilidar

> **ROS 2 port.** This branch (`ros2`) is a port of
> [unitreerobotics/point_lio_unilidar](https://github.com/unitreerobotics/point_lio_unilidar) (v2.0.2, ROS 1)
> to ROS 2. It was built and tested on ROS 2 Jazzy (Ubuntu 24.04) with the L1 and L2 datasets linked below.
> The algorithm is unchanged; see [ROS 2 port notes](#6-ros-2-port-notes) for what differs.

## 1. Introduction

### 1.1 Unitree LiDAR

This repository adapts the state-of-the-art lidar inertial odometry algorithm, `Point-LIO`, for use with our lidar products:
- `Unitree LiDAR L1`
- `Unitree LiDAR L2`

Both `L1` and `L2` possess these features:
- large field of view (360° × 90°)
- non-repetitive scanning
- low cost
- suitable for applications in low-speed mobile robots

If you want to learn more about our lidar products, you can refer to the official website for details.
- <https://www.unitree.com/L2>
- <https://www.unitree.com/LiDAR>


### 1.2 Point-LIO

`Point-LIO` is a robust and high-bandwidth lidar inertial odometry (LIO) with the capability to provide accurate, high-frequency odometry and reliable mapping under severe vibrations and aggressive motions. If you need further information about the `Point-LIO` algorithm, you can refer to their official website and paper:
- <https://github.com/hku-mars/Point-LIO>
- [Point‐LIO: Robust High‐Bandwidth Light Detection and Ranging Inertial Odometry](https://onlinelibrary.wiley.com/doi/epdf/10.1002/aisy.202200459)


## 2. Video Demos

### 2.1 L1 LiDAR

[![Video](./doc/video.png)](https://oss-global-cdn.unitree.com/static/c0bd0ac7d1e147e7a7eaf909f1fc214f.mp4 "SLAM based on Unitree 4D LiDAR L1")

### 2.2 L2 LiDAR
 
[![Video](./doc/l2-demo-video-bilibili.png)](https://www.bilibili.com/video/BV1XVUVYHEHR "SLAM based on Unitree 4D LiDAR L2")

[YouTube](https://youtu.be/juAfGrg2xBg?si=IVTWM9shEmHsKKJ_)


## 3. Prerequisites

### 3.1 Ubuntu and ROS 2
This branch was tested on Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html).

Additional ROS packages are required:
```
sudo apt-get install ros-$ROS_DISTRO-pcl-conversions ros-$ROS_DISTRO-rviz2
```

### 3.2 Eigen and PCL
```
sudo apt-get install libeigen3-dev libpcl-dev
```

### 3.3 unilidar_sdk

For using lidar `L1`, download [unilidar_sdk](https://github.com/unitreerobotics/unilidar_sdk) and build its ROS 2 package `unitree_lidar_ros2` as described in that repository.

### 3.4 unilidar_sdk2

For using lidar `L2`, download [unilidar_sdk2](https://github.com/unitreerobotics/unilidar_sdk2) and build its ROS 2 package `unitree_lidar_ros2` as described in that repository.

## 4. Build

Clone this repository into the `src` directory of a ROS 2 workspace and build it with `colcon`:

```
mkdir -p ~/ros2_ws/src

cd ~/ros2_ws/src

git clone -b ros2 https://github.com/AntonioLAvila/point_lio_unilidar.git

cd ..

colcon build --packages-select point_lio_unilidar

source install/setup.bash
```


## 5. Run

### 5.1 Run with L1 or L2

To ensure proper initialization of the IMU, it is advisable to keep the lidar in a stationary state during the initial few seconds of algorithm execution.

Run the lidar driver (`unitree_lidar_ros2` from `unilidar_sdk` for L1, from `unilidar_sdk2` for L2):
```
ros2 launch unitree_lidar_ros2 launch.py
```

Run `Point-LIO`, for L1:
```
ros2 launch point_lio_unilidar mapping_unilidar_l1.launch.xml
```

or for L2:
```
ros2 launch point_lio_unilidar mapping_unilidar_l2.launch.xml
```

Add `rviz:=false` to run without RViz.

Point-LIO subscribes to `/unilidar/cloud` and `/unilidar/imu`. If your driver uses other topic names, change `common.lid_topic` and `common.imu_topic` in `config/unilidar_l1.yaml` or `config/unilidar_l2.yaml`. If it publishes with best-effort QoS, also set `common.reliable_qos: false` there.

The outputs are published on `/pointlio/odom`, `/pointlio/path`, `/pointlio/cloud_registered` and `/pointlio/laser_map`, and as the TF transform `camera_init` -> `aft_mapped`. The frame names can be changed with the `publish.odom_frame` and `publish.body_frame` parameters.

When you stop the node with `Ctrl-C`, all cached pointcloud map will be saved to the `PCD` directory of this package in your workspace's `src` directory:
```
~/ros2_ws/src/point_lio_unilidar/PCD/scans.pcd
```

You can use the `pcl_viewer` tool to view this pcd file:
```
pcl_viewer scans.pcd 
```

### 5.2 Run with a dataset

If you don't have our lidar for now, you can download our dataset recorded with our lidar and run testify this algorithm with it.
The download address is here:
- [unilidar-2023-09-22-12-42-04.bag (L1) - Download](https://oss-global-cdn.unitree.com/static/unilidar-2023-09-22-12-42-04.zip)
- [L2 Indoor Point Cloud Data.bag - Download](https://oss-global-cdn.unitree.com/static/L2%20Indoor%20Point%20Cloud%20Data.bag)
- [L2 Park Observed Point Cloud Data.bag - Download](https://oss-global-cdn.unitree.com/static/L2%20Park%20Point%20Cloud%20Data.bag)

These are ROS 1 bags, so convert them to the ROS 2 bag format first, for example with the [rosbags](https://pypi.org/project/rosbags/) Python package:
```
rosbags-convert --src XXXXXX.bag --dst XXXXXX_ros2
```

Run `Point-LIO` with the launch file that matches the lidar (see 5.1), and play the dataset:
```
ros2 bag play XXXXXX_ros2
```


## 6. ROS 2 port notes

- Launch files are ROS 2 XML launch files (`launch/*.launch.xml`), and the config files use the ROS 2 parameter file layout. Parameter names use `.` instead of `/`, e.g. `mapping.extrinsic_T`.
- New parameter `common.reliable_qos` (default `true`): QoS reliability of the lidar and IMU subscriptions.
- `/pointlio/odom` also carries the velocity of the body frame (`twist`, in the body frame), from the state of the filter. Upstream leaves it empty.
- New parameters `publish.odom_frame` (default `camera_init`), `publish.body_frame` (default `aft_mapped`) and `publish.cloud_body_frame` (default `body`): the frame names of the published odometry, TF transform and point clouds. The defaults are the names upstream hard-codes.
- `odometry.publish_odometry_without_downsample` was set to `enable` in the L1 and L2 configs, which ROS 1 silently read as `false`. It is now written as `false`, so the behavior is the same as upstream.
- Only the Unitree L1 (`mapping_unilidar_l1`) and L2 (`mapping_unilidar_l2`) setups were tested on ROS 2. The launch and config files for other lidars were converted the same way but not run. As in upstream, Livox custom messages (`lidar_type: 1`) are not supported.
- `Log/` and `PCD/` are still written inside the source directory of this package, so build it from source in a workspace.
