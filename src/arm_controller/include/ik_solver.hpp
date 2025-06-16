#ifndef IK_SOLVER_HPP
#define IK_SOLVER_HPP

#include <rclcpp/rclcpp.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chain.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <vector>

/**
 * @class IkSolver
 * @brief Provides inverse kinematics calculation for the mirte master robotic arm using the KDL library.
 *
 * This class loads the robot model from a URDF file and sets up a KDL chain and solver to compute
 * joint angles from Cartesian end-effector coordinates.
 */
class IkSolver : public rclcpp::Node
{
public:
  /**
   * @brief Constructs the IkSolver node and initializes the IK solver.
   *
   * Loads the robot description, extracts the kinematic chain, and sets up the LMA IK solver.
   */
  IkSolver();

  /**
   * @brief Calculates joint angles from the desired end-effector position.
   *
   * @param x Target X coordinate in meters.
   * @param y Target Y coordinate in meters.
   * @param z Target Z coordinate in meters.
   * @return std::vector<double> Joint angles [shoulder_pan, shoulder_lift, elbow, wrist].
   */
  std::vector<double> calculateAngles(double x, double y, double z);

private:
  /**
   * @brief Internal method to compute joint angles using KDL given a Cartesian target.
   *
   * @param x Target X coordinate.
   * @param y Target Y coordinate.
   * @param z Target Z coordinate.
   * @param shoulder_pan_angle Output shoulder pan angle.
   * @param shoulder_lift_angle Output shoulder lift angle.
   * @param elbow_angle Output elbow angle.
   * @param wrist_angle Output wrist angle.
   */
  void getJointAngles(const double x, const double y, const double z,
                      double &shoulder_pan_angle, double &shoulder_lift_angle,
                      double &elbow_angle, double &wrist_angle);
  
  /// Kinematic tree parsed from the URDF
  KDL::Tree tree_;

  /// Extracted kinematic chain from base to end-effector
  KDL::Chain chain_;

  /// Pointer to the IK solver instance
  std::unique_ptr<KDL::ChainIkSolverPos_LMA> solver_;
};

#endif // IK_SOLVER_HPP
