#include <stdio.h>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"
#include "std_msgs/msg/string.hpp"
#include "kdl/tree.hpp"
#include "kdl/chain.hpp"
#include "kdl/frames.hpp"
#include "kdl/jntarray.hpp"
#include "kdl/chainiksolverpos_lma.hpp"
#include "kdl_parser/kdl_parser.hpp"

using std::placeholders::_1;


class gripperIK : public rclcpp::Node
{
public:
  gripperIK() : Node("gripper_inverse_kinematics")
  {
    // Subscribe to URDF
    subscription_ = this->create_subscription<std_msgs::msg::String>(
      "robot_description",
      rclcpp::QoS(rclcpp::KeepLast(1))
        .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL),
      std::bind(&gripperIK::robotDescriptionCallback, this, _1));
  }

private:
  //!
  //! Construct KDL IK solver from URDF string
  void robotDescriptionCallback(const std_msgs::msg::String& msg)
  {
    // Construct KDL tree from URDF
    const std::string urdf = msg.data;
    kdl_parser::treeFromString(urdf, tree_);
    // Print basic information about the tree
    RCLCPP_INFO(this->get_logger(), "nb joints:        %d", tree_.getNrOfJoints());
    RCLCPP_INFO(this->get_logger(), "nb segments:      %d", tree_.getNrOfSegments());
    RCLCPP_INFO(this->get_logger(), "root segment:     %s", tree_.getRootSegment()->first.c_str());

  // Get kinematic chain of the arm
    tree_.getChain("base_link", "gripper", chain_);
    RCLCPP_INFO(this->get_logger(), "chain nb joints:  %d", chain_.getNrOfJoints());
    // Create IK solver
    solver_ = std::make_unique<KDL::ChainIkSolverPos_LMA>(chain_);

    // Run usage example
    usageExample();
  }

  //!
  //! Cartesian x, y, z => shoulder pan, lift, elbow and wrist joint angles
  void getJointAngles(
    const double x, const double y, const double z, double & shoulder_pan_angle, double & shoulder_lift_angle, double & elbow_angle, double & wrist_angle)
  {
    // Prepare IK solver input variables
    KDL::JntArray q_init(chain_.getNrOfJoints());
    q_init(0) = -0.1;
    q_init(1) = 0.2;
    q_init(2) = -0.3;
    q_init(3) = 0.4;
    const KDL::Frame p_in(KDL::Vector(x, y, z));
    KDL::JntArray q_out(chain_.getNrOfJoints());
    // Run IK solver
    solver_->CartToJnt(q_init, p_in, q_out);
    // Write out
    shoulder_pan_angle = q_out(0);
    shoulder_lift_angle = q_out(1);
    elbow_angle = q_out(2);
    wrist_angle = q_out(3);
  }

  //!
  //! Calculate and print the joint angles

  void usageExample()
  {
    double shoulder_pan_angle, shoulder_lift_angle, elbow_angle, wrist_angle;
    getJointAngles(0.6, 0.3, 0.4, shoulder_pan_angle, shoulder_lift_angle, elbow_angle, wrist_angle);
    RCLCPP_INFO(this->get_logger(), "SOLVED: shoulder pan, lift, elbow and wrist joint angles: %.1f, %.1f, %.1f, %.1f °",
           shoulder_pan_angle*180/M_PI, shoulder_lift_angle*180/M_PI, elbow_angle*180/M_PI, wrist_angle*180/M_PI);
  }

  // Class members
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  KDL::Tree tree_;
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainIkSolverPos_LMA> solver_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<gripperIK>());
  rclcpp::shutdown();
  return 0;
}