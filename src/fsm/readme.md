# Finite State Machine (FSM) Node (`fsm.cpp`)

## Overview

This document describes the C++ implementation of the Finite State Machine (FSM) for the Apple Picking Task in a ROS2 environment. The FSM manages the robot's high-level behavior, including navigation, apple picking, and returning to the basket.

## States

The FSM cycles through the following states:

- **REST**: Idle state, waiting for a trigger to start the task.
- **NAVIGATING**: Navigates to a tree or basket location.
- **SCAN_TREE**: Scans the tree for apples.
- **FINE_NAVIGATION**: Performs fine navigation to approach the apple.
- **OPEN_GRIPPER**: Opens the gripper before picking.
- **ARM_MANIPULATION_TREE**: Moves the arm to the apple's position.
- **GRASP_APPLE**: Closes the gripper to grasp the apple.
- **HOME_ARM_1**: Returns the arm to the home position after picking.
- **GOTO_BASKET**: Navigates to the basket to deposit apples.
- **ARM_MANIPULATION_BASKET**: Moves the arm to the basket position.
- **RELEASE_APPLE**: Opens the gripper to release the apple.
- **HOME_ARM_2**: Returns the arm to the home position after releasing.

## Transitions

- **REST → NAVIGATING**: Triggered by a command (e.g., `/fsm_trigger` topic).
- **NAVIGATING → SCAN_TREE**: Upon reaching a tree.
- **SCAN_TREE → FINE_NAVIGATION**: After scanning for apples.
- **FINE_NAVIGATION → OPEN_GRIPPER**: When ready to pick.
- **OPEN_GRIPPER → ARM_MANIPULATION_TREE**: Gripper is open.
- **ARM_MANIPULATION_TREE → GRASP_APPLE**: Arm in position.
- **GRASP_APPLE → HOME_ARM_1**: Apple grasped.
- **HOME_ARM_1 → GOTO_BASKET**: Arm homed, ready to move.
- **GOTO_BASKET → ARM_MANIPULATION_BASKET**: At basket.
- **ARM_MANIPULATION_BASKET → RELEASE_APPLE**: Arm in position.
- **RELEASE_APPLE → HOME_ARM_2**: Apple released.
- **HOME_ARM_2 → REST**: Task complete or next cycle.

## Key Topics, Actions, and Services

- **Actions**:
  - `navigate_to_pose` ([`nav2_msgs::action::NavigateToPose`](https://github.com/ros-planning/navigation2))
  - `move_arm` ([`fsm::action::MoveArm`](action/MoveArm.action))
- **Services**:
  - `get_point` ([`fsm::srv::GetPoint`](srv/GetPoint.srv))
  - `toggle_gripper` ([`std_srvs::srv::SetBool`](https://github.com/ros2/rcl_interfaces))
  - `send_state` ([`fsm::srv::SendState`](srv/SendState.srv))
- **Topics**:
  - `/fsm_debug` (`std_msgs/msg/String`): Publishes debug messages.
  - `/fsm_trigger` (`std_msgs/msg/String`): Receives start/stop commands.

## Parameters

- `tree_pose1`, `tree_pose2`, `tree_pose3`: Tree positions (as arrays of doubles).
- `basket`: Basket position (as array of doubles).

## Usage

1. **Build the package** (from the workspace root):

   ```sh
   colcon build --packages-select fsm

ros2 run fsm fsm_node --ros-args --params-file install/fsm/share/fsm/config/fsm_params.yaml

ros2 topic pub --once /fsm_trigger std_msgs/msg/String '{data: "start"}'

Implementation Notes
The FSM logic is implemented in fsm.cpp.
The node uses ROS2 actions for navigation and arm control, and services for gripper and state management.
Debug output is published to /fsm_debug for monitoring.
