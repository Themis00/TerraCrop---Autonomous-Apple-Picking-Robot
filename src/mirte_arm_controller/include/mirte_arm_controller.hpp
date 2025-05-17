#ifndef MIRTE_ARM_CONTROLLER_HPP
#define MIRTE_ARM_CONTROLLER_HPP

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <memory>

class MirteArmController : public rclcpp::Node
{
public:
    MirteArmController();
    void send_gripper_goal(bool close);
    void publish_joint_trajectory();

private:
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr arm_pub_;
    rclcpp_action::Client<control_msgs::action::GripperCommand>::SharedPtr gripper_client_;
};

#endif  // MIRTE_ARM_CONTROLLER_HPP
