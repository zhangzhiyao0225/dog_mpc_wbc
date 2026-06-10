# OCS2 -> DDS -> MuJoCo integration

The existing `mujoco_dog` transport chain is reused:

```text
legged_robot_dds_mrt
  -> DDS RobotControlCommandTopic (domain 25)
  -> mujoco_simulation_bridge
  -> ROS2 actuators_cmds
  -> mujoco_node

mujoco_node
  -> ROS2 joint_states + imu_data + mujoco_base_state
  -> mujoco_simulation_bridge
  -> DDS RobotDataTopic (domain 15)
  -> legged_robot_dds_mrt
```

`mujoco_base_state` is consumed directly by `legged_robot_dds_mrt`; it is not
carried by the existing DDS `RobotData` type.

Do not run `RobotControl_Dog` at the same time as `legged_robot_dds_mrt`.
Both publish `RobotControlCommandTopic`.

## Build

```bash
cd /home/huahui/zzy/robot_control/ocs2_ros2
source /opt/ros/humble/setup.bash
source /home/huahui/zzy/robot_control/mujoco_dog/src/mj/install/setup.bash
colcon build --packages-select ocs2_legged_robot_ros
```

## Start

Use four terminals:

```bash
# Terminal 1
cd /home/huahui/zzy/robot_control/mujoco_dog
./start_mujoco_simulation_bridge.sh mujoco
```

```bash
# Terminal 2
cd /home/huahui/zzy/robot_control/mujoco_dog
./start_mujoco_simulation_bridge.sh bridge
```

```bash
# Terminal 3
cd /home/huahui/zzy/robot_control/ocs2_ros2
source /opt/ros/humble/setup.bash
source /home/huahui/zzy/robot_control/mujoco_dog/src/mj/install/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=70
export LD_LIBRARY_PATH=/home/huahui/zzy/robot_control/mujoco_dog/lib/dds:$LD_LIBRARY_PATH
ros2 launch ocs2_legged_robot_ros legged_robot_sr01_dds_mujoco.launch.py
```

Direct MPC command output is blocked by default. First verify reset-pose
standing:

```bash
# Terminal 4
source /opt/ros/humble/setup.bash
source /home/huahui/zzy/robot_control/ocs2_ros2/install/setup.bash
export ROS_DOMAIN_ID=70
ros2 service call /legged_robot_dds_mrt/reset std_srvs/srv/Trigger "{}"
```

The reset service disables MPC output but keeps a reset-pose PD hold active.
Expected logs are:

```text
Reset published three times; holding the converted initial joint pose.
```

Before enabling MPC, confirm the new MuJoCo process publishes base state:

```bash
ros2 topic echo /mujoco_base_state --once
```

Then restart the OCS2 launch with explicit MPC permission:

```bash
ros2 launch ocs2_legged_robot_ros legged_robot_sr01_dds_mujoco.launch.py \
  allow_mpc_commands:=true
```

Keep the initial gait at `stance`, reset, and only then enable:

```bash
ros2 service call /legged_robot_dds_mrt/reset std_srvs/srv/Trigger "{}"
ros2 service call /legged_robot_dds_mrt/enable std_srvs/srv/SetBool "{data: true}"
```

The enable request remains in reset hold until the MPC policy is ready, joint
pose error is within tolerance, `/mujoco_base_state` is fresh, base height is
within limits, and roll/pitch are within limits. A violated base-state limit
immediately disables MPC output and queues another reset.

Normal MPC output uses inverse-dynamics/contact-force torque feedforward with
moderate joint PD (`Kp=80`, `Kd=3`, torque limit `80`). Reset hold separately
uses `Kp=1000`, `Kd=3`, torque limit `120`. These are simulation parameters and
must not be copied directly to real hardware.

Disabling commands, stale `RobotDataTopic`, and node shutdown publish an
explicit zero-gain/zero-torque stop frame so MuJoCo does not keep the previous
`ctrl` value. Note that disabling torque will let the robot fall. A stale state
also latches command output off until the enable service is called again.

The full-reset callback is installed in
`mujoco_dog/src/mj/src/mujoco_node/src/MujocoMsgHandler.cpp`. It calls
`mj_resetDataKeyframe` with the `reload_pose` keyframe, restores the requested
initial joint positions, and calls `mj_forward`, so base pose, velocities,
controls, contacts, and simulation time are reset together. The reusable source patch is
`patches/mujoco_dog_full_reset.patch`.

## Current safety boundary

- This simulation integration reads ground-truth MuJoCo base state. A real
  robot still needs a proper base-state estimator.
- OCS2 uses the SR01 model while MuJoCo currently loads SR02. Mass, inertia,
  joint axes, limits, foot frames, and initial pose must match before walking
  can be considered reliable.
- The bridge has clamps and state checks, but it is not a production real-time
  whole-body controller. Begin with `stance` and very small target changes.
