#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"

class GoalSelector : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  GoalSelector()
  : Node("goal_selector")
  {
    client_ptr_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    goal_sub_ = this->create_subscription<std_msgs::msg::Int32>(
      "goal_select", 10,
      std::bind(&GoalSelector::goal_select_callback, this, std::placeholders::_1));

    goal_reached_pub_ = this->create_publisher<std_msgs::msg::String>("goal_reached", 10);

    if (!client_ptr_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_ERROR(this->get_logger(), "NavigateToPose action server not available");
      rclcpp::shutdown();
      return;
    }

    // Define two hardcoded goals (frame_id "map")
    goal1_ = create_goal(1.0, -2.0, 1.0);
    goal2_ = create_goal(1.0, 0.0, 1.0);
  }

private:
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_ptr_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr goal_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr goal_reached_pub_;

  NavigateToPose::Goal goal1_;
  NavigateToPose::Goal goal2_;

  NavigateToPose::Goal create_goal(double x, double y, double w)
  {
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = this->get_clock()->now();
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    goal.pose.pose.orientation.w = w;
    return goal;
  }

  void goal_select_callback(const std_msgs::msg::Int32::SharedPtr msg)
  {
    RCLCPP_INFO(this->get_logger(), "Received goal_select: %d", msg->data);

    NavigateToPose::Goal goal_to_send;

    if (msg->data == 1) {
      goal_to_send = goal1_;
    } else if (msg->data == 2) {
      goal_to_send = goal2_;
    } else {
      RCLCPP_WARN(this->get_logger(), "Unknown goal selection: %d", msg->data);
      return;
    }

    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
    options.goal_response_callback =
      std::bind(&GoalSelector::goal_response_callback, this, std::placeholders::_1);
    options.feedback_callback =
      std::bind(&GoalSelector::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);
    options.result_callback =
      std::bind(&GoalSelector::result_callback, this, std::placeholders::_1, msg->data);  // Pass goal ID for publishing

    RCLCPP_INFO(this->get_logger(), "Sending goal %d", msg->data);
    client_ptr_->async_send_goal(goal_to_send, options);
  }

  void goal_response_callback(GoalHandleNavigateToPose::SharedPtr goal_handle)
  {
    if (!goal_handle) {
      RCLCPP_ERROR(this->get_logger(), "Goal rejected by server");
    } else {
      RCLCPP_INFO(this->get_logger(), "Goal accepted, waiting for result");
    }
  }

  void feedback_callback(
    GoalHandleNavigateToPose::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback)
  {
    RCLCPP_INFO(this->get_logger(), "Distance remaining: %.2f", feedback->distance_remaining);
  }

  // Overloaded result callback to receive goal_id
  void result_callback(const GoalHandleNavigateToPose::WrappedResult & result, int goal_id)
  {
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_INFO(this->get_logger(), "Goal %d reached!", goal_id);

      // Publish message that goal is reached
      auto msg = std_msgs::msg::String();
      msg.data = "Goal " + std::to_string(goal_id) + " reached";
      goal_reached_pub_->publish(msg);
    } else {
      RCLCPP_ERROR(this->get_logger(), "Goal %d failed or was canceled", goal_id);
    }
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GoalSelector>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
