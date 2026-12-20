# Autonomous Mobile Manipulator (ROS 2 Jazzy + Gazebo Harmonic)

A 4-wheel mobile manipulator simulated in Gazebo Harmonic using ROS 2 Jazzy, Nav2, MoveIt 2, and OpenCV.

The robot starts on the blue home pad, navigates around indoor obstacles to a pickup table, finds a red cube with an RGB-D camera, picks it up using a 4-DOF arm and 2-finger parallel gripper, carries it to a green drop-off table, places it on top, and drives back to its starting spot.

## Demo Run

**1. Leaving home base and navigating around obstacles toward the pickup table**
![Navigating to pickup](docs/images/01_navigating_to_pickup.png)

**2. Lining up with the red cube using RGB-D depth and grasping**
![Picking up the cube](docs/images/02_picking_cube.png)

**3. Centering on the green drop-off table with 2D LiDAR and placing the cube**
![Placing the cube](docs/images/03_placing_cube.png)

**4. Cube placed on the destination table and robot back at home base**
![Returned home](docs/images/04_returned_home.png)

## Robot Setup

- **Mobile base:** Custom two-tier chassis (`custom_chassis.stl`) with 4 skid-steer drive wheels
- **Arm mounting:** Custom square mounting plate, rotating yaw base, and vertical post
- **Robotic arm:** 4 revolute joints (`arm_base_yaw_joint`, `shoulder_pitch_joint`, `elbow_pitch_joint`, `wrist_pitch_joint`)
- **Gripper:** 2-finger prismatic parallel gripper (`left_finger_joint`, `right_finger_joint`)
- **Sensors:** 2D GPU LiDAR (`/scan`), forward RGB-D camera (`/camera/image`, `/camera/depth_image`), IMU (`/imu`)
- **Software stack:** Gazebo Harmonic (`DiffDrive` + `gz_ros2_control`), Nav2 (`AMCL`, `NavFn A*`, `Regulated Pure Pursuit`), MoveIt 2 (`KDL` position-only IK + `OMPL`), OpenCV (`cv_bridge`)

## Folder Layout

```text
autonomous-mobile-manipulator/
├── docs/images/                          # Gazebo simulation screenshots
├── tools/make_meshes.py                  # Generates custom STL files for chassis & arm mount
├── setup_workspace.sh                    # Installs ROS 2 Jazzy dependencies and builds packages
└── src/
    ├── mobile_manipulator/
    │   ├── urdf/
    │   │   ├── robot.urdf.xacro          # Main URDF combining all component files
    │   │   ├── materials.xacro           # Visual colors
    │   │   ├── inertia.xacro             # Box and cylinder inertia macros
    │   │   ├── chassis.xacro             # Custom chassis + rear battery & board
    │   │   ├── wheels.xacro              # 4 drive wheels
    │   │   ├── arm_mount.xacro           # Arm plate, rotating base, and vertical column
    │   │   ├── arm.xacro                 # Shoulder, elbow, and wrist joints/links
    │   │   ├── gripper.xacro             # 2-finger parallel gripper
    │   │   ├── lidar.xacro               # 2D LiDAR sensor
    │   │   ├── camera.xacro              # RGB-D camera on front mast
    │   │   ├── imu.xacro                 # IMU sensor
    │   │   └── control.xacro             # DiffDrive + ros2_control config
    │   ├── meshes/                       # Custom STL meshes
    │   ├── worlds/indoor_warehouse.sdf   # Indoor room, obstacles, tables, and red cube
    │   ├── maps/                         # 2D occupancy map for Nav2
    │   ├── config/                       # Bridge, controller, Nav2, and SLAM YAML files
    │   ├── launch/                       # Gazebo, Nav2, SLAM, and full_system launch files
    │   ├── rviz/                         # Saved RViz2 config
    │   └── scripts/
    │       ├── detect_object.py          # OpenCV HSV + depth detector for the red cube
    │       └── pick_and_place.py         # Runs the 5-stage pick-and-place mission
    └── mobile_manipulator_moveit_config/ # MoveIt 2 SRDF, kinematics, joint limits, OMPL, move_group
```

## How to Build and Run (Ubuntu 24.04 / WSL2)

### 1. Install dependencies and build
```bash
chmod +x setup_workspace.sh
./setup_workspace.sh
```

### 2. Launch Gazebo, Nav2, MoveIt 2, object detector, and RViz2 (Terminal 1)
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch mobile_manipulator full_system.launch.py
```

### 3. Run the autonomous pick-and-place script (Terminal 2)
Wait ~20 seconds and check that Nav2 is active (`ros2 lifecycle get /bt_navigator` should print `active [3]`), then run:
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run mobile_manipulator pick_and_place.py --ros-args -p use_sim_time:=true
```

### Optional: Live SLAM Mapping
```bash
# Terminal 1
ros2 launch mobile_manipulator sim_bringup.launch.py
# Terminal 2
ros2 launch mobile_manipulator slam.launch.py
# Terminal 3
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Notes from Testing on WSL2

- **Black Gazebo screen on WSLg:** Exporting `LIBGL_ALWAYS_SOFTWARE=1`, `MESA_GL_VERSION_OVERRIDE=3.3`, `GALLIUM_DRIVER=llvmpipe`, and `GZ_IP=127.0.0.1` fixed the stalled `ogre2` renderer.
- **Nav2 Jazzy lifecycle:** `nav2_bringup` expects a `docking_server` section in `nav2_params.yaml`, otherwise `bt_navigator` stays inactive and rejects goals.
- **Grasping and drop-off alignment:** Using softer finger pad stiffness (`kp=20000`, `kd=60`) with higher friction (`mu=5.0`) and slower turn acceleration kept the cube from slipping during transport, and using the front 2D LiDAR scan to center on the green table before releasing prevented edge drops.
