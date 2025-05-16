#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

using namespace std::chrono_literals;

class SimpleArm: public rclcpp::Node
{
public:
SimpleArm()
  : Node("simple_arm")
  {
    pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>("/mirte_master_arm_controller/joint_trajectory", 10);
    
    timer_ = create_wall_timer(
      10s, std::bind(&SimpleArm::timer_callback, this));
  }

private:
  void timer_callback()
  {
    trajectory_msgs::msg::JointTrajectory joint_trajectory_msg;
    trajectory_msgs::msg::JointTrajectoryPoint point;

    joint_trajectory_msg.joint_names = {
        "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_joint"
    };

    point.positions = {0.0, 0.2, 0.2, -0.2};
    point.time_from_start.sec = 5;

    joint_trajectory_msg.points.push_back(point);

    pub_->publish(joint_trajectory_msg);
  }

  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimpleArm>());
  rclcpp::shutdown();
  return 0;
}

