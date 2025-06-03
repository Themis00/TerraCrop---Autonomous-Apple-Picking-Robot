#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "control_msgs/action/gripper_command.hpp"
#include "std_srvs/srv/set_bool.hpp"

using GripperCommand = control_msgs::action::GripperCommand;
using GoalHandleGripperCommand = rclcpp_action::ClientGoalHandle<GripperCommand>;
using SetBool = std_srvs::srv::SetBool;

class GripperControllerNode : public rclcpp::Node
{
public:
  GripperControllerNode()
  : Node("gripper_controller_node")
  {
    gripper_action_client_ = rclcpp_action::create_client<GripperCommand>(
      this, "/mirte_master_gripper_controller/gripper_cmd");

    // Wait for action server in a separate thread to avoid blocking
    while (!gripper_action_client_->wait_for_action_server(std::chrono::seconds(2))) {
      RCLCPP_WARN(this->get_logger(), "Waiting for gripper action server...");
    }

    gripper_service_ = this->create_service<SetBool>(
      "toggle_gripper",
      std::bind(&GripperControllerNode::handle_gripper_request, this,
                std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(this->get_logger(), "Gripper controller node ready.");
  }

private:
  rclcpp_action::Client<GripperCommand>::SharedPtr gripper_action_client_;
  rclcpp::Service<SetBool>::SharedPtr gripper_service_;

  void handle_gripper_request(
    const std::shared_ptr<SetBool::Request> request,
    std::shared_ptr<SetBool::Response> response)
  {
    double position = request->data ? 0.1 : -0.1;

    auto goal_msg = GripperCommand::Goal();
    goal_msg.command.position = position;

    RCLCPP_INFO(this->get_logger(), "Sending gripper command with position: %.2f", position);

    // Setup send goal options with callbacks
    auto send_goal_options = rclcpp_action::Client<GripperCommand>::SendGoalOptions();

    send_goal_options.result_callback =
      [this, response](const GoalHandleGripperCommand::WrappedResult & result) {
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          bool reached = result.result->reached_goal;
          if (reached) {
            RCLCPP_INFO(this->get_logger(), "Gripper reached goal position.");
            response->success = true;
            response->message = "Gripper reached goal position.";
          } else {
            RCLCPP_WARN(this->get_logger(), "Gripper did not reach goal position.");
            response->success = false;
            response->message = "Gripper did NOT reach goal position.";
          }
        } else {
          RCLCPP_ERROR(this->get_logger(), "Gripper action failed.");
          response->success = false;
          response->message = "Gripper action failed.";
        }
      };

    gripper_action_client_->async_send_goal(goal_msg, send_goal_options);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GripperControllerNode>());
  rclcpp::shutdown();
  return 0;
}
