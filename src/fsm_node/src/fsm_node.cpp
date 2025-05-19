#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

struct TreePose {
  std::string name;  // Tree name, e.g. "tree_pose1"
  double x;
  double y;
  double yaw;
};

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
    this->declare_parameter<std::vector<double>>("tree_pose1", {1.0, 2.0, 1.57});
    this->declare_parameter<std::vector<double>>("tree_pose2", {-3.5, 0.0, 0.0});
    this->declare_parameter<std::vector<double>>("tree_pose3", {4.2, -1.3, -1.57});

    client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    timer_ = this->create_wall_timer(1s, std::bind(&FSM::loop, this));

    debug_pub_ = this->create_publisher<std_msgs::msg::String>("fsm_debug", 10);

    load_tree_goals();
  }

private:
  State state_;
  int retry_count_ = 0;
  const int max_retries_ = 10;
  std::vector<TreePose> tree_poses_;

  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr debug_pub_;

  void loop()
  {
    std_msgs::msg::String debug_msg;

    switch (state_) {
      case State::INIT:
        publish_debug("FSM: INIT state entered.");
        retry_count_ = 0;
        state_ = State::CONNECTING;
        break;

      case State::CONNECTING:
        publish_debug("FSM: Trying to connect. Retry " + std::to_string(retry_count_));

        if (client_->wait_for_action_server(2s)) {
          publish_debug("Connected to action server.");
          state_ = State::NAVIGATING;
        } else if (++retry_count_ >= max_retries_) {
          publish_debug("Failed to connect after "+ std::to_string(max_retries_) + " retries. Entering REST state.");
          state_ = State::REST;
        }
        break;

      case State::NAVIGATING:
        publish_debug("State: NAVIGATING");
        // Iterate through all loaded poses and send goals one by one
        for (const auto & tree : tree_poses_) {
          publish_debug("Sending goal to " + tree.name + ": x=" + std::to_string(tree.x) +
                        ", y=" + std::to_string(tree.y) +
                        ", yaw=" + std::to_string(tree.yaw));
          send_goal(tree.x, tree.y, tree.yaw);
          // For demo, break after first goal (could implement more logic for next goals)
          break;
        }

        state_ = State::REST;
        break;

      case State::REST:
        publish_debug("State: REST (idle)");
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
    publish_debug("Feedback: Distance remaining = " + std::to_string(feedback->distance_remaining));
    };
    options.result_callback = [this](const GoalHandle::WrappedResult & result) {
    publish_debug("Goal result code: " + std::to_string(static_cast<int>(result.code)));
    };

    client_->async_send_goal(goal_msg, options);
  }

  void publish_debug(const std::string & msg)
  {
  std_msgs::msg::String debug_msg;
  debug_msg.data = "[" + std::to_string(this->now().seconds()) + "] " + msg;
  debug_pub_->publish(debug_msg);
  }

  void load_tree_goals()
  {
    const std::vector<std::string> tree_names = {"tree_pose1", "tree_pose2", "tree_pose3"};

    for (const auto & name : tree_names) {
      std::vector<double> pose_vec;
      if (this->get_parameter(name, pose_vec)) {
        if (pose_vec.size() == 3) {
          tree_poses_.push_back({name, pose_vec[0], pose_vec[1], pose_vec[2]});
          publish_debug("Loaded " + name + ": x=" + std::to_string(pose_vec[0]) +
                        ", y=" + std::to_string(pose_vec[1]) +
                        ", yaw=" + std::to_string(pose_vec[2]));
        } else {
          publish_debug(name + " parameter invalid: does not have exactly 3 elements.");
        }
      } else {
        publish_debug("Parameter " + name + " not found.");
      }
    }
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FSM>());
  rclcpp::shutdown();
  return 0;
}