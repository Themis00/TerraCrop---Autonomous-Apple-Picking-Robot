#ifndef SIMPLE_ARM_HPP
#define SIMPLE_ARM_HPP

#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include <cmath>

class SimpleArm : public rclcpp::Node
{
public:
    SimpleArm();

    double shoulder_pan;
    double shoulder_lift;
    double elbow_lift = 0.0;
    double wrist_lift;

    bool manual = true;

private:
    void timer_callback();

    void arm_movement(double shoulder_p, double shoulder_l, double elbow_l, double wrist_l);

    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_;

    rclcpp::TimerBase::SharedPtr timer_;
};

#endif
