cat > README.md << 'EOF'
# Kinect V1 ROS2 Driver (libfreenect)

A ROS2 C++ driver for the Microsoft Kinect V1 (Xbox 360 sensor) built using libfreenect.
No native ROS2 driver exists for Kinect V1 — this node fills that gap.

## What It Publishes

| Topic | Type | Description |
|-------|------|-------------|
| /kinect/depth/image_raw | sensor_msgs/Image | 16-bit depth image (11-bit raw) |
| /kinect/rgb/image_raw | sensor_msgs/Image | 640x480 RGB image |
| /kinect/rgb/camera_info | sensor_msgs/CameraInfo | RGB intrinsics (Kinect V1 standard) |
| /kinect/points | sensor_msgs/PointCloud2 | XYZRGB point cloud |

## Hardware

- Microsoft Kinect V1 (Xbox 360 model 1414 or 1473)
- USB 2.0 or 3.0 port

## Dependencies

- ROS2 Humble
- libfreenect
- PCL (Point Cloud Library)

## Installation

### 1. Install libfreenect
```bash
sudo apt install libfreenect-dev
```

### 2. Clone into your ROS2 workspace
```bash
cd ~/ros2_ws/src
git clone https://github.com/himanshu4312/kinect_v1_ros2.git
```

### 3. Build
```bash
cd ~/ros2_ws
colcon build --packages-select kinect_v1_ros2
source install/setup.bash
```

### 4. Run (with USB permissions)
```bash
sudo ros2 run kinect_v1_ros2 kinect_node
```

## Architecture

The node runs two concurrent threads:
- **freenect thread** — drives the libfreenect event loop, receives depth and RGB callbacks
- **ROS2 spin thread** — handles publishers and node lifecycle

A mutex-protected shared buffer synchronizes RGB data between the two threads for coloured point cloud generation.

## Notes

- Depth range filter: 500mm to 4000mm (configurable in source)
- RGB-to-depth alignment uses nearest-neighbour pixel mapping (sufficient for most use cases)
- Camera intrinsics are standard Kinect V1 values: fx=fy=525.0, cx=319.5, cy=239.5

## Tested On

- Ubuntu 22.04
- ROS2 Humble
- Kinect V1 (model 1414)
EOF