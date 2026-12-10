#!/bin/bash


source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

WS="$HOME/ros2_ws"

# ------------------------------------------------------------
# Create an RViz configuration automatically
# ------------------------------------------------------------

cat > "$WS/demo.rviz" <<'RVIZ'
Panels:
  - Class: rviz_common/Displays
    Name: Displays
  - Class: rviz_common/Views
    Name: Views

Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/Grid
      Enabled: true
      Name: Grid
      Plane: XY
      Cell Size: 1
      Line Style:
        Line Width: 0.03
        Value: Lines
      Color: 160; 160; 160

    - Class: rviz_default_plugins/RobotModel
      Enabled: true
      Name: RobotModel
      Robot Description: robot_description

    - Class: rviz_default_plugins/LaserScan
      Enabled: true
      Name: LaserScan
      Topic:
        Depth: 5
        Durability: Volatile
        History Policy: Keep Last
        Reliability: Best Effort
        Value: /scan
      Size (m): 0.03
      Style: Points
      Decay Time: 0
      Position Transformer: XYZ
      Selectable: true

    - Class: rviz_default_plugins/TF
      Enabled: true
      Name: TF
      Frame Timeout: 15
      Marker Scale: 0.5
      Show Axes: true
      Show Names: true

  Enabled: true

  Global Options:
    Background Color: 48; 48; 48
    Fixed Frame: base_link
    Frame Rate: 30

  Name: Demo

  Tools:
    - Class: rviz_default_plugins/Interact
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
    - Class: rviz_default_plugins/FocusCamera

  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 5
      Focal Point:
        X: 0
        Y: 0
        Z: 0
      Pitch: 0.5
      Yaw: 0.8
      Target Frame: base_link

Window Geometry:
  Height: 800
  Width: 1200
  X: 50
  Y: 50
RVIZ

# ------------------------------------------------------------
# Cleanup function
# Ctrl+C stops ONLY autonomous driving.
# Gazebo and RViz remain running.
# ------------------------------------------------------------

AUTO_PID=""

stop_robot() {
    echo
    echo "============================================================"
    echo " STOPPING AUTONOMOUS ROBOT"
    echo " Gazebo and RViz will remain open."
    echo "============================================================"

    # Immediately command zero velocity
    ros2 topic pub --once \
        /diff_drive_controller/cmd_vel \
        geometry_msgs/msg/TwistStamped \
        "{twist: {linear: {x: 0.0}, angular: {z: 0.0}}}" \
        >/dev/null 2>&1 || true

    # Stop only obstacle avoidance
    if [ -n "${AUTO_PID}" ]; then
        kill -INT "$AUTO_PID" 2>/dev/null || true
    fi

    sleep 1

    # One more zero command for safety
    ros2 topic pub --once \
        /diff_drive_controller/cmd_vel \
        geometry_msgs/msg/TwistStamped \
        "{twist: {linear: {x: 0.0}, angular: {z: 0.0}}}" \
        >/dev/null 2>&1 || true

    echo
    echo "Robot stopped."
    echo "Gazebo and RViz are still running."
    echo
    echo "To close the remaining demo windows manually, close Gazebo/RViz."
}

trap stop_robot INT

echo
echo "============================================================"
echo " AUTONOMOUS ROS 2 ROBOT DEMO"
echo "============================================================"
echo

# ------------------------------------------------------------
# 1. Gazebo + robot
# ------------------------------------------------------------

echo "[1/6] Starting Gazebo + robot..."

setsid ros2 launch my_robot_sim simulation.launch.py \
    >/tmp/robot_demo_gazebo.log 2>&1 &

GAZEBO_PID=$!

sleep 8

# ------------------------------------------------------------
# 2. Clock bridge
# ------------------------------------------------------------

echo "[2/6] Starting simulation clock..."

setsid ros2 run ros_gz_bridge parameter_bridge \
    '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
    >/tmp/robot_demo_clock.log 2>&1 &

sleep 1

# ------------------------------------------------------------
# 3. LiDAR bridge
# ------------------------------------------------------------

echo "[3/6] Starting LiDAR..."

setsid ros2 run ros_gz_bridge parameter_bridge \
    '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
    >/tmp/robot_demo_scan.log 2>&1 &

sleep 2

# ------------------------------------------------------------
# 4. Controllers
# ------------------------------------------------------------

echo "[4/6] Starting controllers..."

setsid ros2 run controller_manager spawner \
    joint_state_broadcaster \
    --controller-manager /controller_manager \
    >/tmp/robot_demo_jsb.log 2>&1 &

sleep 3

setsid ros2 run controller_manager spawner \
    diff_drive_controller \
    --controller-manager /controller_manager \
    >/tmp/robot_demo_diff.log 2>&1 &

sleep 3

# ------------------------------------------------------------
# 5. RViz
# ------------------------------------------------------------

echo "[5/6] Starting RViz..."

setsid rviz2 -d "$WS/demo.rviz" \
    >/tmp/robot_demo_rviz.log 2>&1 &

sleep 3

# ------------------------------------------------------------
# 6. Autonomous obstacle avoidance
# ------------------------------------------------------------

echo "[6/6] Starting autonomous obstacle avoidance..."

setsid ros2 run obstacle_avoidance obstacle_avoidance \
    >/tmp/robot_demo_autonomy.log 2>&1 &

AUTO_PID=$!

sleep 2

echo
echo "============================================================"
echo "              DEMO IS RUNNING"
echo "============================================================"
echo
echo "Gazebo : RUNNING"
echo "RViz   : RUNNING"
echo "LiDAR  : RUNNING"
echo "Robot  : AUTONOMOUS"
echo
echo "The robot should move toward the obstacles and avoid them."
echo
echo "Press Ctrl+C when you want to STOP THE ROBOT."
echo "Gazebo + RViz will remain open."
echo
echo "============================================================"

# Wait for autonomy process.
# Ctrl+C triggers stop_robot().
wait "$AUTO_PID"
