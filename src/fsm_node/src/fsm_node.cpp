#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std::chrono_literals;

class FSM : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  enum class State {
    INIT,
    CONNECTING,
    NAVIGATING,
    REST
  };

  FSM() : Node("nav2_goal_fsm"), state_(State::INIT)
  {
    client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    timer_ = this->create_wall_timer(1s, std::bind(&FSM::loop, this));
  }

private:
  State state_;
  int retry_count_ = 0;
  const int max_retries_ = 10;

  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;

  void loop()
  {
    switch (state_) {
      case State::INIT:
        RCLCPP_INFO(this->get_logger(), "State: INIT");
        retry_count_ = 0;
        state_ = State::CONNECTING;
        break;

      case State::CONNECTING:
        RCLCPP_INFO(this->get_logger(), "State: CONNECTING (%d/%d)", retry_count_, max_retries_);
        if (client_->wait_for_action_server(2s)) {
          RCLCPP_INFO(this->get_logger(), "Connected to action server.");
          state_ = State::NAVIGATING;
        } else if (++retry_count_ >= max_retries_) {
          RCLCPP_WARN(this->get_logger(), "Failed to connect after %d retries. Entering REST state.", max_retries_);
          state_ = State::REST;
        }
        break;

      case State::NAVIGATING:
        RCLCPP_INFO(this->get_logger(), "State: NAVIGATING");
        send_goal(3, 23, M_PI / 2);  // Goal once
        state_ = State::REST;
        break;

      case State::REST:
        RCLCPP_INFO_ONCE(this->get_logger(), "State: REST (idle)");
        // Could wait for input, or loop here for manual mode
        break;
    }
  }

  void send_goal(double x, double y, double yaw)
  {
    auto goal_msg = NavigateToPose::Goal();
    goal_msg.pose.header.frame_id = "map";
    goal_msg.pose.header.stamp = this->now();

    goal_msg.pose.pose.position.x = x;
    goal_msg.pose.pose.position.y = y;
    goal_msg.pose.pose.position.z = 0.5;

    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    goal_msg.pose.pose.orientation = tf2::toMsg(q);

    auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    options.feedback_callback = [this](GoalHandle::SharedPtr,
                                       const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
      RCLCPP_INFO(this->get_logger(), "Distance remaining: %.2f", feedback->distance_remaining);
    };
    options.result_callback = [this](const GoalHandle::WrappedResult & result) {
      RCLCPP_INFO(this->get_logger(), "Goal result: %d", static_cast<int>(result.code));
    };

    client_->async_send_goal(goal_msg, options);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FSM>());
  rclcpp::shutdown();
  return 0;
}