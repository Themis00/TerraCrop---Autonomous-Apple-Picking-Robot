#include "simple_arm_node.hpp"

SimpleArm::SimpleArm()
  : Node("simple_arm")
{
    pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>("/mirte_master_arm_controller/joint_trajectory", 10);
    
    joint_state_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "goal_arm_joint_states", 10,
      std::bind(&SimpleArm::joint_state_callback, this, std::placeholders::_1));

    //timer_ = create_wall_timer(
    //  std::chrono::seconds(10), std::bind(&SimpleArm::timer_callback, this));

}

void SimpleArm::joint_state_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
    // Assuming the message contains joint angles in radians
    double shoulder_pan = msg->data[0];
    double shoulder_lift = msg->data[1];
    double elbow_lift = msg->data[2];
    double wrist_lift = msg->data[3];

    // Call arm movement based on received joint angles
    this->arm_movement(shoulder_pan, shoulder_lift, elbow_lift, wrist_lift);
}

void SimpleArm::timer_callback()
{
    if (manual)
    {
        shoulder_pan = 0.0;
        shoulder_lift = 0.0;
        elbow_lift = std::fabs(elbow_lift)-1.56;
        wrist_lift = 0.0;
    }

    this->arm_movement(shoulder_pan, shoulder_lift, elbow_lift, wrist_lift);
}

void SimpleArm::arm_movement(double shoulder_p, double shoulder_l, double elbow_l, double wrist_l)
{
    trajectory_msgs::msg::JointTrajectory joint_trajectory_msg;
    trajectory_msgs::msg::JointTrajectoryPoint point;

    joint_trajectory_msg.joint_names = {
        "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_joint"
    };

    point.positions = {shoulder_p, shoulder_l, elbow_l, wrist_l};
    point.time_from_start.sec = 5;

    joint_trajectory_msg.points.push_back(point);

    pub_->publish(joint_trajectory_msg);
}

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimpleArm>());
  rclcpp::shutdown();
  return 0;
}
