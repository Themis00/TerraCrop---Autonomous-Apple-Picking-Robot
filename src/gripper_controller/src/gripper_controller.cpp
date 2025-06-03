#include <memory>
#include <string>
#include <mutex>
#include <chrono>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

using namespace std::chrono_literals;
using SetBool = std_srvs::srv::SetBool;

class GripperControllerNode : public rclcpp::Node
{
public:
  GripperControllerNode()
  : Node("gripper_controller_node")
  {
    joint_trajectory_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/mirte_master_gripper_controller/joint_trajectory", 10);

    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      std::bind(&GripperControllerNode::joint_state_callback, this, std::placeholders::_1));

    gripper_service_ = this->create_service<SetBool>(
      "toggle_gripper",
      std::bind(&GripperControllerNode::handle_gripper_request, this,
                std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(this->get_logger(), "Gripper controller node ready.");
  }

private:
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr joint_trajectory_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Service<SetBool>::SharedPtr gripper_service_;

  std::mutex mutex_;
  std::unordered_map<std::string, double> current_joint_positions_;

  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (size_t i = 0; i < msg->name.size(); ++i)
    {
      if (msg->name[i] == "gripper_joint" && i < msg->position.size())
      {
        current_joint_positions_["gripper_joint"] = msg->position[i];
      }
    }
  }

  double get_current_gripper_position()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (current_joint_positions_.count("gripper_joint"))
      return current_joint_positions_["gripper_joint"];
    return std::numeric_limits<double>::quiet_NaN();
  }

  void handle_gripper_request(
    const std::shared_ptr<SetBool::Request> request,
    std::shared_ptr<SetBool::Response> response)
  {
    double target_position = request->data ? 0.1 : -0.1;
    constexpr double tolerance = 0.02;
    constexpr auto timeout = 5s;

    // Publish trajectory command
    trajectory_msgs::msg::JointTrajectory traj_msg;
    traj_msg.joint_names.push_back("gripper_joint");

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.push_back(target_position);
    point.time_from_start = rclcpp::Duration(3s);

    traj_msg.points.push_back(point);

    joint_trajectory_pub_->publish(traj_msg);

    RCLCPP_INFO(this->get_logger(), "Published gripper joint trajectory to position: %.3f", target_position);

    // Wait for the gripper to reach position
    auto start_time = this->now();
    rclcpp::Rate rate(10);
    while ((this->now() - start_time) < timeout)
    {
      double current_pos = get_current_gripper_position();
      if (!std::isnan(current_pos))
      {
        double error = std::abs(current_pos - target_position);
        if (error < tolerance)
        {
          response->success = true;
          response->message = "Gripper reached target position.";
          RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
          return;
        }
      }
      rate.sleep();
    }

    response->success = false;
    response->message = "Timed out waiting for gripper to reach target position.";
    RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GripperControllerNode>());
  rclcpp::shutdown();
  return 0;
}
