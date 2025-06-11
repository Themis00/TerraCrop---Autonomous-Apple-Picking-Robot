## Introduction

Welcome to the gitlab repository of group 17 for the course RO47007: Multidisciplinary Project.
This page contains all the software for our robotic solution; TerraCrop.
This README file aims to provide the user with the tools required to run the software we developed for this course.
As the project is still a work in progress, this README allow the user to initialize separate functionalities and provides a theoretical way to start the entire operation. The latter is not yet fully implemented.

In case of questions or recommendations, feel free to reach out!

Kind regards,

Efthymios, Harm, Nicodemus, Teun

## Launching the Interface

Until now, we have a very basic and naive implementation of the GUI node (`task_gui`). It will handle the whole interface with the farmer, and start/stop the operation of the robot by publishing to the respective topics.

To run the interface, use the command:

```bash
ros2 run task_gui gui_node
```

In the naive implementation, you can publish a string (`std_msgs/msg/String`) to the `/status` topic, and inspect how a text label will display it in the main window.

## Launching the Light Interface
```bash
ros2 run task_gui_no_cam gui_node_no_cam
```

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

The `proj_pts_location` package includes the node that implements the computation of the 3D location of an apple (expressed in the map frame), given its 2D detection (bounding box).

It subscribes to the `/apple_detection/bbox_coords` topic, published by the `detection_node`, to the raw image of the depth camera, and to the information of the color and depth camera, and using a combination of intrinsic and extrinsic transformations it computes the 3D coordinates as the mean of the respective coordinates of the points closest to the center of the 2D detection.

It publishes the location through the `/point_3D` topic.

To run the node separately, use the following command:

```bash
ros2 ros2 run proj_pts_location point_locator --ros-args -p image_transport:=compressedDepth
```

The argument specifies that the node needs the compressed version of the depth image.