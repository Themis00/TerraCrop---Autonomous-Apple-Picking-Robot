# Mirte Navigation

## Overview
Forked from `https://github.com/kas-lab/mirte_navigation/tree/physical_robot` as some changes were required. 

### Modifications
1. Launch file missed out on including the mirte_nav2_params.yaml for the localization launch. 
2. Other modifications were made to the AMCL, local costmap and cost critic for the MPPI controller parameters.

## Pre-deployment activities
Before starting the navigation package, a map first needs to be created for AMCL to work. The static map will also be used for the global costmap. There is also remapping required for this package to work, hence the yaml which is loaded in the command below.

```sh
ros2 launch slam_toolbox online_sync_launch.py slam_params_file:=$(ros2 pkg prefix mirte_navigation)/share/mirte_navigation/params/slam_config.yaml
```

To drive around for SLAM, use the teleop package.

```sh
ros2 launch mirte_teleop teleop_key.launch.py
```

Once done mapping, you can either use the command below or add the slam_toobox panel in Rviz and use the GUI to save map.

```sh
ros2 run nav2_map_server map_saver_cli -f map
```

Place the map in the maps folder and ensure that the .pgm file name matches the name within the accompanying yaml.

## Deployment

**Build the package** (from the workspace root):

 ```sh
 colcon build --packages-select mirte_navigation
```
To run the navigation, 

```sh 
ros2 launch mirte_navigation robot_navigation.launch.py
```

## Notes:
AMCL requires odom, map and inital pose, if one of the 3 is not there, it will not localise. Sometimes manually setting the initial pose 2D in Rviz can help.
```sh
ros2 run nav2_map_server map_saver_cli -f map
```
To manually send goal poses through the action server, use the command below. It can also be published to the topic `/goal_pose`, however, actions is the most suitable.

```sh
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '{
  pose: {
    header: {
      frame_id: "map"
    },
    pose: {
      position: {x: -0.6, y: -12.0, z: 0.0},
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    }
  }
}' --feedback
```

## References

- [Mirte Navigation (Original Repository)](https://github.com/kas-lab/mirte_navigation/tree/physical_robot)
- [ROS 2 Navigation (Nav2) Documentation](https://docs.nav2.org//)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)