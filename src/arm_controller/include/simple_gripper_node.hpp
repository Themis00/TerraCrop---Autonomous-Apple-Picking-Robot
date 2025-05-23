#ifndef SIMPLE_GRIPPER_HPP
#define SIMPLE_GRIPPER_HPP

#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "control_msgs/action/gripper_command.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

class SimpleGripper : public rclcpp::Node
{
public:
    SimpleGripper();

    bool open;

    void gripper_movement(bool open);

    void toggle_gripper();

private:
    void timer_callback();

    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp_action::Client<control_msgs::action::GripperCommand>::SharedPtr gripper_client_;
};

#endif
