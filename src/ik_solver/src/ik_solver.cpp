#include "ik_solver.hpp"

IkSolver::IkSolver() : Node("ik_solver")
{
  // Subscribe to the URDF (commented out for now)
  /*
  subscription_ = this->create_subscription<std_msgs::msg::String>(
    "robot_description",
    rclcpp::QoS(rclcpp::KeepLast(1))
      .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL),
    std::bind(&IkSolver::robotDescriptionCallback, this, std::placeholders::_1));
  */

  // Get the package share directory for "ik_solver" using ament_index_cpp
  std::string urdf_file = ament_index_cpp::get_package_share_directory("ik_solver") + "/../../../mirte_master_description/share/mirte_master_description/urdf/mirte_master.xacro";
  std::string urdf_output_file = "/tmp/mirte_master.urdf";

  // Use system call to convert .xacro to .urdf
  std::string command = "ros2 run xacro xacro " + urdf_file + " > " + urdf_output_file;
  if (std::system(command.c_str()) != 0) {
    RCLCPP_ERROR(this->get_logger(), "Failed to run xacro command to generate URDF");
    return;
  }

  // Load the generated URDF from file
  if (!kdl_parser::treeFromFile(urdf_output_file, tree_)) {
    RCLCPP_ERROR(this->get_logger(), "Failed to parse URDF file: %s", urdf_output_file.c_str());
    return;
  }

  // Print basic information about the tree
  RCLCPP_INFO(this->get_logger(), "nb joints:        %d", tree_.getNrOfJoints());
  RCLCPP_INFO(this->get_logger(), "nb segments:      %d", tree_.getNrOfSegments());
  RCLCPP_INFO(this->get_logger(), "root segment:     %s", tree_.getRootSegment()->first.c_str());

  // Get kinematic chain of the arm
  tree_.getChain("base_link", "gripper_center", chain_);
  RCLCPP_INFO(this->get_logger(), "chain nb joints:  %d", chain_.getNrOfJoints());

  // Create IK solver
  solver_ = std::make_unique<KDL::ChainIkSolverPos_LMA>(chain_);

  // Subscribe to Cartesian coordinates
  cartesian_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
    "goal_arm_cartesian_coordinates", 
    rclcpp::QoS(rclcpp::KeepLast(1)),
    std::bind(&IkSolver::cartesianCoordinatesCallback, this, std::placeholders::_1));

  // Publisher for joint angles in radians
  joint_angles_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("goal_arm_joint_states", rclcpp::QoS(10));
}

// void IkSolver::robotDescriptionCallback(const std_msgs::msg::String& msg)
// {
//   // Construct KDL tree from URDF
//   const std::string urdf = msg.data;
//   kdl_parser::treeFromString(urdf, tree_);
//
//   // Print basic information about the tree
//   RCLCPP_INFO(this->get_logger(), "nb joints:        %d", tree_.getNrOfJoints());
//   RCLCPP_INFO(this->get_logger(), "nb segments:      %d", tree_.getNrOfSegments());
//   RCLCPP_INFO(this->get_logger(), "root segment:     %s", tree_.getRootSegment()->first.c_str());
//
//   // Get kinematic chain of the arm
//   tree_.getChain("base_link", "gripper", chain_);
//   RCLCPP_INFO(this->get_logger(), "chain nb joints:  %d", chain_.getNrOfJoints());
//
//   // Create IK solver
//   solver_ = std::make_unique<KDL::ChainIkSolverPos_LMA>(chain_);
// }

void IkSolver::cartesianCoordinatesCallback(const std_msgs::msg::Float64MultiArray& msg)
{
  double x = msg.data[0];
  double y = msg.data[1];
  double z = msg.data[2];

  calculateAngles(x, y, z);
}

void IkSolver::getJointAngles(
  const double x, const double y, const double z, 
  double & shoulder_pan_angle, double & shoulder_lift_angle, 
  double & elbow_angle, double & wrist_angle)
{
  KDL::JntArray q_init(chain_.getNrOfJoints());
  q_init(0) = -0.1;
  q_init(1) = 0.2;
  q_init(2) = -0.3;
  q_init(3) = 0.4;

  KDL::Vector position(x, y, z);
  KDL::Rotation rotation = KDL::Rotation::RPY(0.0, 0.0, 0.0);
  KDL::Frame end_effector_pose(rotation, position);
  //KDL::Frame pos(position);

  KDL::JntArray q_out(chain_.getNrOfJoints());
  
  solver_->CartToJnt(q_init, end_effector_pose, q_out);

  shoulder_pan_angle = q_out(0);
  shoulder_lift_angle = q_out(1);
  elbow_angle = q_out(2);
  wrist_angle = q_out(3);
}

void IkSolver::calculateAngles(double x, double y, double z)
{
  double shoulder_pan_angle, shoulder_lift_angle, elbow_angle, wrist_angle;
  getJointAngles(x, y, z, shoulder_pan_angle, shoulder_lift_angle, elbow_angle, wrist_angle);
  
  RCLCPP_INFO(this->get_logger(), "SOLVED: shoulder pan, lift, elbow and wrist joint angles: %.2f, %.2f, %.2f, %.2f radians",
              shoulder_pan_angle, shoulder_lift_angle, elbow_angle, wrist_angle);

  std_msgs::msg::Float64MultiArray joint_angles_msg;
  joint_angles_msg.data = {shoulder_pan_angle, shoulder_lift_angle, elbow_angle, wrist_angle};
  
  joint_angles_pub_->publish(joint_angles_msg);
}

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<IkSolver>());
  rclcpp::shutdown();
  return 0;
}
