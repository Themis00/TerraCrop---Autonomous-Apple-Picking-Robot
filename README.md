## Introduction

Welcome to the gitlab repository of group 17 for the course RO47007: Multidisciplinary Project.
This page contains all the software for our robotic solution; TerraCrop.
This README file aims to provide the user with the tools required to run the software we developed for this course.

The solution provides localization & mapping, autonomous navigation and obstacle avoidance (both static and dynamic),
 2D apple detection, estimation of 3D apple location, manipulator control for apple pick-and-place, and a GUI for monitoring the start 
 and the end of the operation and displaying information to the user.

This README helps the user to either initialize separate functionalities, or start the main operation.

In case of questions or recommendations, feel free to reach out!

Kind regards,

Efthymios, Harm, Nicodemus, Teun

## Launch main functionality
In order to run the whole robot operation (after mapping), launch the task_launcher package that runs the packages needed, using the following command:
```bash
ros2 launch task_launcher task_launch.py
```

## Launching the Interface

The GUI node allows the user to start and stop the robot operation, and displays useful information.

To run the GUI:
```bash
ros2 run task_gui gui_node
```

In the naive implementation, you can publish a string (`std_msgs/msg/String`) to the `/status` topic, and inspect how a text label will display it in the main window.


## Running the FSM

To run the FSM node:

```bash
ros2 run fsm fsm_node --ros-args --params-file install/fsm/share/fsm/config/fsm_params.yaml
```

The FSM node will start and wait for a trigger to start, this will eventually be performed through the GUI. For now it can be performed with:

```bash
ros2 topic pub --once /fsm_trigger std_msgs/msg/String '{data: "start"}'
```

## Running the Nav2 Stack
 
To run the Nav2 stack:

```bash
ros2 launch mirte_navigation robot_navigation.launch.py
```

## Running the Arm Manipulator separately

To test the arm control, the user needs to run three terminals in parallel.

In the first terminal, run the inverse kinematics solver:

```bash
ros2 run ik_solver ik_solver
```

In the second terminal, run the simple arm controller:

```bash
ros2 run sinple_arn_pkg simple_arm_node
```

Once these two are set up, we will publish a cartesian coordinate which the ik\_solver will convert to joint states and the simple\_arm\_node will publish to the joints.

```bash
ros2 topic pub --once /goal_arm_cartesian_coordinates std_msgs/msg/Float64MultiArray '{data: {0.0, 0.0, 0.5}}'
```

## Running the Apple Detector

To run the apple detection node independently, the user needs to launch the `detection_node`:

```bash
ros2 run detection_3d_apples detection_node
```

## Running the 3D apple locator

The 3D apple locator package estimates the 3D location of the apple, given a 2D bounding box and the corresponding depth image.

To run the node separately, use the following command:

```bash
ros2 run proj_pts_location point_locator --ros-args -p image_transport:=compressedDepth
```

The argument specifies that the node needs the compressed version of the depth image.