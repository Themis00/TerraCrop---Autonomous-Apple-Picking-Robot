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

#include "fsm/action/move_arm.hpp" 

using namespace std::chrono_literals;

struct TreePose {
  std::string name;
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
    REST,
    NAVIGATING,
    SCAN_TREE,
    FINE_NAVIGATION,
    ARM_MANIPULATION,
    GRASP_APPLE,
    RETURN_APPLE
  };

  FSM() : Node("fsm_node"), state_(State::INIT)
  {
    std::vector<double> default_vec;

    this->declare_parameter("tree_pose1", rclcpp::ParameterValue(default_vec));
    this->declare_parameter("tree_pose2", rclcpp::ParameterValue(default_vec));
    this->declare_parameter("tree_pose3", rclcpp::ParameterValue(default_vec));

    client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    timer_ = this->create_wall_timer(1s, std::bind(&FSM::loop, this));

    debug_pub_ = this->create_publisher<std_msgs::msg::String>("fsm_debug", 10);

    load_tree_goals();

    start_sub_ = this->create_subscription<std_msgs::msg::String>(
      "fsm_trigger", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (msg->data == "start") {
          start_received_ = true;
          publish_debug("Trigger received: starting navigation.");
        }
      }
    );
  }

private:
  State state_;
  int retry_count_ = 0;
  const int max_retries_ = 10;
  size_t current_tree_index_ = 0;
  std::vector<TreePose> tree_poses_;
  bool start_received_ = false; //Trigger to start the process
  bool waiting_on_nav_ = false;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr start_sub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr debug_pub_;

  void loop()
  {
    switch (state_) {
      case State::INIT:
        publish_debug("State: INIT");
        retry_count_ = 0;
        state_ = State::CONNECTING;
        break;

      case State::CONNECTING:
        publish_debug("State: CONNECTING");
        if (client_->wait_for_action_server(2s)) {
          publish_debug("Connected to navigation server.");
          state_ = State::REST;
        } else if (++retry_count_ >= max_retries_) {
          publish_debug("Failed to connect. Moving to REST.");
          state_ = State::REST;
        }
        break;

      case State::REST:
        publish_debug("State: REST");
        if (start_received_) {
          start_received_ = false;
          current_tree_index_ = 0;
          state_ = State::NAVIGATING;
          }
        break;

        case State::NAVIGATING:
          if (!waiting_on_nav_) {
            if (current_tree_index_ < tree_poses_.size()) {
              const auto & tree = tree_poses_[current_tree_index_];
              publish_debug("Navigating to scan " + tree.name);

              const double offset = 1.0;
              double goal_x = tree.x - offset * std::cos(tree.yaw);
              double goal_y = tree.y - offset * std::sin(tree.yaw);
              double goal_yaw = tree.yaw + M_PI;
              if (goal_yaw > M_PI) goal_yaw -= 2 * M_PI;

              send_goal(goal_x, goal_y, goal_yaw);
              waiting_on_nav_ = true;
            } else {
              publish_debug("All trees processed. Going to REST.");
              state_ = State::REST;
            }
          }
          break;

      case State::SCAN_TREE:
        publish_debug("Scanning tree...");
        // TODO: Add scan logic here
        state_ = State::FINE_NAVIGATION;
        break;

      case State::FINE_NAVIGATION:
        publish_debug("Fine navigation near tree...");
        // TODO: Replace with actual fine-tune movement
        state_ = State::ARM_MANIPULATION;
        break;

      case State::ARM_MANIPULATION:
        publish_debug("Positioning arm...");
        // TODO: Add MoveIt! or custom arm control
        state_ = State::GRASP_APPLE;
        break;

      case State::GRASP_APPLE:
        publish_debug("Grasping apple...");
        // TODO: Trigger gripper action
        state_ = State::RETURN_APPLE;
        break;

      case State::RETURN_APPLE:
        publish_debug("Returning apple to drop zone...");
        // TODO: Replace with drop-off navigation goal
        ++current_tree_index_;
        state_ = State::NAVIGATING;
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
    goal_msg.pose.pose.position.z = 0.0;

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
      if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
        publish_debug("Goal reached successfully.");
        state_ = State::SCAN_TREE;
      } else {
        publish_debug("Goal failed. Going to REST.");
        state_ = State::REST;
      }
      waiting_on_nav_ = false;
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
        publish_debug("Invalid " + name + ": needs exactly 3 elements.");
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