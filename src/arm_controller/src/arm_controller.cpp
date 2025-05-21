#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "fsm/action/move_arm.hpp"

using std::placeholders::_1;
using std::placeholders::_2;

class MoveArmServer : public rclcpp::Node
{
public:
  using MoveArm = fsm::action::MoveArm;
  using GoalHandle = rclcpp_action::ServerGoalHandle<MoveArm>;

  MoveArmServer() : Node("move_arm_server")
  {
    action_server_ = rclcpp_action::create_server<MoveArm>(
      this,
      "move_arm",
      std::bind(&MoveArmServer::handle_goal, this, _1, _2),
      std::bind(&MoveArmServer::handle_cancel, this, _1),
      std::bind(&MoveArmServer::handle_accepted, this, _1)
    );

    RCLCPP_INFO(this->get_logger(), "MoveArm Action Server Ready.");
  }

private:
  rclcpp_action::Server<MoveArm>::SharedPtr action_server_;

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const MoveArm::Goal> goal)
  {
    RCLCPP_INFO(this->get_logger(), "Received goal: x=%.2f, y=%.2f, z=%.2f", goal->x, goal->y, goal->z);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle> /*goal_handle*/)
  {
    RCLCPP_INFO(this->get_logger(), "Received cancel request.");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
  {
    std::thread{std::bind(&MoveArmServer::execute, this, goal_handle)}.detach();
  }

  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    auto result = std::make_shared<MoveArm::Result>();
    auto feedback = std::make_shared<MoveArm::Feedback>();

    RCLCPP_INFO(this->get_logger(), "Executing arm movement...");

    // Simulate movement with feedback
    for (int i = 0; i <= 5; ++i) {
      if (goal_handle->is_canceling()) {
        result->success = false;
        result->message = "Canceled.";
        goal_handle->canceled(result);
        RCLCPP_INFO(this->get_logger(), "Goal canceled.");
        return;
      }

      feedback->status = "Moving... Step " + std::to_string(i);
      goal_handle->publish_feedback(feedback);
      rclcpp::sleep_for(std::chrono::milliseconds(500));
    }

    if (rclcpp::ok()) {
      result->success = true;
      result->message = "Reached position.";
      goal_handle->succeed(result);
      RCLCPP_INFO(this->get_logger(), "Arm moved successfully.");
    }
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MoveArmServer>());
  rclcpp::shutdown();
  return 0;
}
