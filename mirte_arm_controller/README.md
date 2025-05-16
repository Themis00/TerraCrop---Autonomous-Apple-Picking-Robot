# Package to move arm and gripper

This package is based on the arm and gripper movement commands found in https://github.com/mklomp/mirte-gazebo/tree/develop

For the arm joints control we use a cpp equivalent of the following terminal command:

```bash
ros2 topic pub --once /mirte_master_arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_joint'], points: [{positions: [0.0, 0.0, 0.0, 0.0], time_from_start:{ sec: 3, nanosec: 0}}]}"
```

Where positions defines the arm joint angles. When every joint is set to 0.0 the arm is facing straight up.

For the gripper control we use a cpp equivalent to:

```bash
ros2 action send_goal /mirte_master_gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.1}}"
```

Where position 0.1 and -0.1 correspond to respectively closing and opening the gripper.

To run the package, use:

```bash
ros2 run mirte_arm_controller mirte_arm_controller --ros-args --log-level DEBUG
```