# ROS 2 PMSM Differential Drive Wheel Odometry (`pmsm_diff_drive`)

A C++ ROS 2 package that computes motor/power-plant command speeds from road velocity commands (`/cmd_vel`) and publishes 2D wheel odometry (`/odom`) in `nav_msgs/msg/Odometry` format for visualization and simulation tools such as RViz2 and Gazebo.

## Overview

- **Subscribes to:** `/cmd_vel` (`geometry_msgs/msg/Twist`)
- **Publishes to:** `/odom` (`nav_msgs/msg/Odometry`)
- **Frames:** `odom` → `base_link`

### Kinematics Model
Given left and right linear wheel velocities ($v_L, v_R$) and track width ($L$):

$$v = \frac{v_R + v_L}{2}, \qquad \omega = \frac{v_R - v_L}{L}$$

Pose is integrated over each timer interval $\Delta t$:

$$x_{t+1} = x_t + v \cos(\theta_t) \Delta t$$
$$y_{t+1} = y_t + v \sin(\theta_t) \Delta t$$
$$\theta_{t+1} = \theta_t + \omega \Delta t$$

---

## Prerequisites

- **ROS 2** (Humble / Jazzy)
- **Dependencies:** `rclcpp`, `nav_msgs`, `geometry_msgs`, `tf2`

Install missing ROS 2 dependencies if needed:
```bash
sudo apt update
sudo apt install ros-$ROS_DISTRO-nav-msgs ros-\(ROS_DISTRO-geometry-msgs ros-\)ROS_DISTRO-tf2
```

---

## Build

Clone this repository into your ROS 2 workspace `src/` directory and build with `colcon`:

```bash
cd ~/ros2_ws/src
git clone https://github.com:abhijitptech/ros2_wheel_odometry.git
cd ~/ros2_ws
colcon build --packages-select pmsm_diff_drive
source install/setup.bash
```

---

## Usage

### 1. Run the Odometry Node
```bash
ros2 run pmsm_diff_drive listener
```

### 2. Test Circular Motion
Publish a constant linear and angular velocity to `/cmd_vel` in a second terminal:
```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.5}}"
```

### 3. Verify & Visualize
- **Inspect live odometry messages:**
  ```bash
  ros2 topic echo /odom
  ```
- **Visualize trajectory in RViz2:**
  1. Launch `ros2 run rviz2 rviz2`.
  2. Set **Fixed Frame** to `odom`.
  3. Click **Add** → **Odometry**, set **Topic** to `/odom`, and increase **Keep** to `300`.

