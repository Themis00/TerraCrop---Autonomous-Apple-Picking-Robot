## Introduction

Welcome to the gitlab repository of group 17 for the course RO47007: Multidisciplinary Project.
This page contains all the software for our robotic solution; TerraCrop.
This README file aims to provide the user with the tools required to run the software we developed for this course.

The solution provides localization & mapping, autonomous navigation and obstacle avoidance (both static and dynamic),
 2D apple detection, estimation of 3D apple location, manipulator control for apple pick-and-place, and a GUI for monitoring the start 
 and the end of the operation and displaying information to the user.

This README helps the user to set up the project and start the main operation.

More information about each package can be found in the respective folder.

In case of questions or recommendations, feel free to reach out!

Kind regards,

Efthymios, Harm, Nicodemus, Teun

## Setup
To build and run this workspace (after downloading) with ROS 2 Humble, follow these steps:
1. Source the ROS 2 Humble environment:
   ```bash
   source /opt/ros/humble/setup.bash
   ```
2. Navigate to the workspace root directory. For example:
    ```bash
   cd ~/group17
   ```
3. Build the workspace:
    ```bash
   colcon build --symlink-install
   ```
4. Source the local workspace:
    ```bash
   source install/setup.bash
   ```


## Launch main functionality
In order to run the whole robot operation (after mapping), launch the task_launcher package that runs the packages needed, using the following command:
```bash
ros2 launch task_launcher task_launch.launch.py
```

Additional descriptions on the individual packages can be found in their individual package.