## Introduction

Welcome to the gitlab repository of group 17 for the course RO47007: Multidisciplinary Project.
This page contains all the software for our robotic solution; TerraCrop.
This README file aims to provide the user with the tools required to run the software we developed for this course.
As the project is still a work in progress, this README allow the user to initialize separate functionalities and provides a theoretical way to start the entire operation. The latter is not yet fully implemented.

In case of questions or recommendations, feel free to reach out!

Kind regards,

Efthymios, Harm, Nicodemus, Teun

## Running the FSM

Lorem ipsum dolor sit amet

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
