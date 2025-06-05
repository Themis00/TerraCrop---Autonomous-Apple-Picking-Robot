#include <memory>
#include <string>
#include <mutex>
#include <future>
#include <chrono>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "control_msgs/action/gripper_command.hpp"
#include "std_srvs/srv/set_bool.hpp"

using GripperCommand = control_msgs::action::GripperCommand;
using GoalHandleGripperCommand = rclcpp_action::ClientGoalHandle<GripperCommand>;
using SetBool = std_srvs::srv::SetBool;
using namespace std::chrono_literals;

class GripperControllerNode : public rclcpp::Node
{
public:
  GripperControllerNode()
  : Node("gripper_controller_node")
  {
    gripper_action_client_ = rclcpp_action::create_client<GripperCommand>(
      this, "/mirte_master_gripper_controller/gripper_cmd");

    while (!gripper_action_client_->wait_for_action_server(2s)) {
      RCLCPP_WARN(this->get_logger(), "Waiting for gripper action server...");
    }

    gripper_service_ = this->create_service<SetBool>(
      "toggle_gripper",
      std::bind(&GripperControllerNode::handle_gripper_request, this,
                std::placeholders::_1, std::placeholders::_2));

    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      std::bind(&GripperControllerNode::joint_state_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Gripper controller node ready.");
  }

private:
  rclcpp_action::Client<GripperCommand>::SharedPtr gripper_action_client_;
  rclcpp::Service<SetBool>::SharedPtr gripper_service_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  sensor_msgs::msg::JointState::SharedPtr latest_joint_state_;
  std::mutex joint_state_mutex_;

  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(joint_state_mutex_);
    latest_joint_state_ = msg;
  }

  bool is_gripper_at_position(double target_pos, double tolerance = 0.05)
  {
    RCLCPP_INFO(this->get_logger(), "Checking gripper position");
    std::lock_guard<std::mutex> lock(joint_state_mutex_);
    if (!latest_joint_state_) return false;

    for (size_t i = 0; i < latest_joint_state_->name.size(); ++i) {
      if (latest_joint_state_->name[i] == "gripper_joint") {  // change if needed
        double actual_pos = latest_joint_state_->position[i];
        RCLCPP_INFO(this->get_logger(), "Actual pos: %.2f, Goal pos: %.2f", actual_pos, target_pos);
        return std::abs(actual_pos - target_pos) <= tolerance;
      }
    }
    return false;
  }

  void handle_gripper_request(
    const std::shared_ptr<SetBool::Request> request,
    std::shared_ptr<SetBool::Response> response)
  {
    double open = 0.0;
    double close = -0.3;
    double target_position = request->data ? open : close;
    double target_inv = request->data ? close : open;

    auto goal_msg = GripperCommand::Goal();
    goal_msg.command.position = target_position;

    RCLCPP_INFO(this->get_logger(), "Sending gripper command with position: %.2f", target_position);

    gripper_action_client_->async_send_goal(goal_msg);  // no need to wait

    // Wait for joint to reach position
    auto start_time = this->now();
    rclcpp::Rate rate(10);  // 50 Hz
    rclcpp::Duration timeout = rclcpp::Duration::from_seconds(10.0);

    while (rclcpp::ok() && (this->now() - start_time) < timeout) {
      if (is_gripper_at_position(target_inv)) {
        RCLCPP_INFO(this->get_logger(), "Gripper reached target position.");
        response->success = true;
        response->message = "Gripper reached target position.";
        return;
      }
      rate.sleep();
    }

    RCLCPP_WARN(this->get_logger(), "Gripper did not reach target position in time.");
    response->success = false;
    response->message = "Gripper did not reach target position.";
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GripperControllerNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
