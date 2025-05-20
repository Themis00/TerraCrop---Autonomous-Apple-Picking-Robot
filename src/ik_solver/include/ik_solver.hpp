#ifndef IK_SOLVER_HPP
#define IK_SOLVER_HPP

#include <string>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "kdl/tree.hpp"
#include "kdl/chain.hpp"
#include "kdl/frames.hpp"
#include "kdl/jntarray.hpp"
#include "kdl/chainiksolverpos_lma.hpp"
#include "kdl_parser/kdl_parser.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp> 

class IkSolver : public rclcpp::Node
{
public:
  IkSolver();
  
private:
  void robotDescriptionCallback(const std_msgs::msg::String& msg);
  void cartesianCoordinatesCallback(const std_msgs::msg::Float64MultiArray& msg);
  void getJointAngles(const double x, const double y, const double z, 
                      double & shoulder_pan_angle, double & shoulder_lift_angle, 
                      double & elbow_angle, double & wrist_angle);
  void calculateAngles(double x, double y, double z);

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr cartesian_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr joint_angles_pub_;

  KDL::Tree tree_;
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainIkSolverPos_LMA> solver_;
};

#endif // IK_SOLVER_HPP
