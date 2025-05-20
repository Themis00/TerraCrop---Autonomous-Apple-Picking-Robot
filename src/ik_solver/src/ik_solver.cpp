#include "ik_solver.hpp"

IkSolver::IkSolver() : Node("ik_solver")
{
  // Subscribe to the URDF
  subscription_ = this->create_subscription<std_msgs::msg::String>(
    "robot_description",
    rclcpp::QoS(rclcpp::KeepLast(1))
      .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL),
    std::bind(&IkSolver::robotDescriptionCallback, this, std::placeholders::_1));

    // Subscribe to Cartesian coordinates
  cartesian_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
    "goal_arm_cartesian_coordinates", 
    rclcpp::QoS(rclcpp::KeepLast(1)),
    std::bind(&IkSolver::cartesianCoordinatesCallback, this, std::placeholders::_1));

  // Publisher for joint states as floats
  joint_angles_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("goal_arm_joint_states", rclcpp::QoS(10));
}

void IkSolver::robotDescriptionCallback(const std_msgs::msg::String& msg)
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
}

void IkSolver::cartesianCoordinatesCallback(const std_msgs::msg::Float64MultiArray& msg)
{
  // Assuming the message contains x, y, z in the data array
  double x = msg.data[0];
  double y = msg.data[1];
  double z = msg.data[2];

  // Calculate joint angles based on Cartesian coordinates
  calculateAngles(x, y, z);
}

void IkSolver::getJointAngles(
  const double x, const double y, const double z, 
  double & shoulder_pan_angle, double & shoulder_lift_angle, 
  double & elbow_angle, double & wrist_angle)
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
  
  // Write out the results
  shoulder_pan_angle = q_out(0);
  shoulder_lift_angle = q_out(1);
  elbow_angle = q_out(2);
  wrist_angle = q_out(3);
}

void IkSolver::calculateAngles(double x, double y, double z)
{
  double shoulder_pan_angle, shoulder_lift_angle, elbow_angle, wrist_angle;
  getJointAngles(x, y, z, shoulder_pan_angle, shoulder_lift_angle, elbow_angle, wrist_angle);
  
  // Log the solved joint angles in degrees
  RCLCPP_INFO(this->get_logger(), "SOLVED: shoulder pan, lift, elbow and wrist joint angles: %.1f, %.1f, %.1f, %.1f °",
              shoulder_pan_angle, shoulder_lift_angle, elbow_angle, wrist_angle);

  // Create the message to publish joint angles in radians
  std_msgs::msg::Float64MultiArray joint_angles_msg;
  joint_angles_msg.data = {shoulder_pan_angle, shoulder_lift_angle, elbow_angle, wrist_angle};
  
  // Publish the joint angles
  joint_angles_pub_->publish(joint_angles_msg);
}

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<IkSolver>());
  rclcpp::shutdown();
  return 0;
}