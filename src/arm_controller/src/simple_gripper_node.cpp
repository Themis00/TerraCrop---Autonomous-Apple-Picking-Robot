#include "simple_gripper_node.hpp"

SimpleGripper::SimpleGripper()
  : Node("simple_gripper")
{   
    timer_ = create_wall_timer(
      std::chrono::seconds(10), std::bind(&SimpleGripper::timer_callback, this));

    gripper_client_ = rclcpp_action::create_client<control_msgs::action::GripperCommand>(
      this, "/mirte_master_gripper_controller/gripper_cmd");

    open = true;
}

void SimpleGripper::timer_callback()
{
  open = !open;
  gripper_movement(open);
}

void SimpleGripper::gripper_movement(bool open)
{
    float position = open ? -0.1f : 0.1f;
    auto goal_msg = control_msgs::action::GripperCommand::Goal();
    goal_msg.command.position = position;

    auto send_goal_future = gripper_client_->async_send_goal(goal_msg);
}

void SimpleGripper::toggle_gripper()
{
    open = !open;  // Toggle the gripper state
    gripper_movement(open);
}