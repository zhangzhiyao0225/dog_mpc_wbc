# X30 on ROS 2 Humble: build, run, and AMP recording

This workspace contains two X30 descriptions:

- `urdf/x30_urdf`: the original vendor ROS 1/catkin package, kept only as source material.
- `ocs2_robotic_assets/resources/x30`: the converted description used by OCS2 and RViz.

Do not remove `COLCON_IGNORE` or `CATKIN_IGNORE` from the vendor package. Without
them, ROS 2 colcon tries to build the catkin package and fails while looking for
`catkinConfig.cmake`.

## 1. Prepare a fresh Ubuntu 22.04 computer

Install ROS 2 Humble Desktop first, then install the build tools and system
dependencies:

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git pkg-config \
  python3-colcon-common-extensions python3-rosdep \
  libeigen3-dev libboost-all-dev liburdfdom-dev liboctomap-dev \
  libassimp-dev libmpfr-dev libpcap-dev libglpk-dev \
  ros-humble-desktop \
  ros-humble-grid-map-cv ros-humble-grid-map-msgs \
  ros-humble-grid-map-ros ros-humble-grid-map-sdf
```

Initialize rosdep once on a new computer:

```bash
sudo rosdep init
rosdep update
```

If `rosdep init` reports that it was already initialized, continue with
`rosdep update`.

## 2. Put the complete workspace on the computer

The workspace must include the local `hpp-fcl`, `pinocchio`, and
`ocs2_robotic_assets` directories. From the workspace root:

```bash
cd ~/path/to/ocs2_ros2
source /opt/ros/humble/setup.bash
rosdep install --from-paths . --ignore-src -r -y --rosdistro humble
```

The optional MuJoCo DDS bridge uses an external `custom_msgs` package. It is not
required for the X30 RViz controller or AMP recorder.

## 3. Build

Use the checked-in build script. It builds `hpp-fcl` and `pinocchio` first,
then OCS2, then the X30 RViz controller and recorder:

```bash
cd ~/path/to/ocs2_ros2
./scripts/build_humble_x30.sh
source install/setup.bash
```

The script temporarily disables Bash undefined-variable checking whenever it
sources ROS 2 or colcon setup files, because they may read optional unset
`AMENT_*` and `COLCON_*` trace variables.

To rebuild after changing source code, run the same script again:

```bash
./scripts/build_humble_x30.sh
```

A plain `colcon build` also attempts to build unrelated optional examples and
vendor packages in this large workspace. For X30 development, use the script's
scoped package sequence.

## 4. Run the X30 RViz controller

```bash
source /opt/ros/humble/setup.bash
source ~/path/to/ocs2_ros2/install/setup.bash
ros2 launch ocs2_legged_robot_ros legged_robot_x30_sqp.launch.py
```

The X30 launch configures the OCS2 visualizer to publish `odom -> base_link`.
This must match the root link of the X30 URDF; otherwise RViz reports missing
transforms for the RobotModel and TF displays.

Use the gait terminal to enter a gait such as `trot`. Use the target terminal
to enter torso displacement as `X Y Z Yaw(deg)`, for example:

```text
0.5 0 0 0
```

## 5. Record AMP data

Start the controller and recorder together:

```bash
source install/setup.bash

ros2 launch ocs2_legged_robot_ros legged_robot_x30_sqp.launch.py \
  record_amp:=true \
  amp_frame_duration:=0.02 \
  amp_output:=/home/huahui/zzy/robot_control/ocs2_ros2/x30_amp/x30_motion_50hz.txt

```

The recorder samples at 24 Hz by default and writes the same outer JSON format
as `datasets/hopturn/hopturn.txt`. It automatically updates the output file
every two seconds. Stop the launch with `Ctrl+C`; the recorder also flushes the
collected frames during shutdown.

Each AMP frame contains exactly 61 values in this order:

| Index | Size | Field | Coordinates/order |
|---|---:|---|---|
| `0:3` | 3 | root position | world XYZ |
| `3:7` | 4 | root rotation | quaternion XYZW |
| `7:19` | 12 | joint positions | LF, LH, RF, RH; HAA, HFE, KFE |
| `19:31` | 12 | toe positions | relative to base; LF, LH, RF, RH |
| `31:34` | 3 | root linear velocity | world XYZ |
| `34:37` | 3 | root angular velocity | world XYZ |
| `37:49` | 12 | joint velocities | LF, LH, RF, RH; HAA, HFE, KFE |
| `49:61` | 12 | toe velocities | relative to base; LF, LH, RF, RH |

Toe positions and velocities are rotated into the base frame. Root position
and root velocities remain in the world frame, matching the `hopturn` AMP
dataset convention.

All leg-dependent fields use the same order: left-front, left-hind,
right-front, right-hind (`LF, LH, RF, RH`). The recorder explicitly reorders
the X30 URDF's native `LF, RF, LH, RH` order when writing each frame.

To explicitly stop recording and write immediately from another terminal:

```bash
ros2 service call /legged_robot_amp_recorder/stop std_srvs/srv/Trigger "{}"
```

## 6. Record field-oriented YAML data

The YAML recorder writes the same field-oriented format as
`trot0d7_x0d00_y0d00_yaw0d40_height0d52.yaml`. It is independent from the AMP
TXT recorder and defaults to `dt: 0.005` (200 Hz):

```bash
mkdir -p ~/x30_yaml
ros2 launch ocs2_legged_robot_ros legged_robot_x30_sqp.launch.py \
  record_yaml:=true \
  yaml_output:=$HOME/x30_yaml/x30_motion.yaml
```

The generated YAML contains:

- `root_position_world` and `root_quaternion_wxyz`
- `root_linear_velocity_base` and `root_angular_velocity_base`
- `FL/FR/RL/RR_foot_position_base`
- `FL/FR/RL/RR_foot_velocity_base`
- `FL/FR/RL/RR_hip/thigh/calf_joint_q`
- `FL/FR/RL/RR_hip/thigh/calf_joint_dq`

Stop and immediately flush the YAML file from another terminal:

```bash
ros2 service call /legged_robot_yaml_recorder/stop std_srvs/srv/Trigger "{}"
```

Change the sampling frequency through `yaml_frame_duration`. For example,
50 Hz uses `yaml_frame_duration:=0.02`. The requested frequency cannot exceed
the frequency of `/legged_robot_mpc_observation`.

The launch argument `amp_frame_duration` changes the sampling interval:

```bash
ros2 launch ocs2_legged_robot_ros legged_robot_x30_sqp.launch.py \
  record_amp:=true \
  amp_frame_duration:=0.02 \
  amp_output:=/home/huahui/zzy/robot_control/ocs2_ros2/x30_amp/x30_motion_50hz.txt
```

## Common failures

`Could not find catkinConfig.cmake`:
the vendor package ignore files are missing. Restore:

```bash
touch urdf/x30_urdf/COLCON_IGNORE urdf/x30_urdf/CATKIN_IGNORE
```

`/usr/bin/ld: cannot find -lhpp-fcl`:
build the rigid-body dependencies first and source the result:

```bash
colcon build --packages-select hpp-fcl pinocchio \
  --cmake-args -DBUILD_TESTING=OFF -DBUILD_PYTHON_INTERFACE=OFF
source install/setup.bash
./scripts/build_humble_x30.sh
```

After every successful build, source `install/setup.bash` in each new terminal.
