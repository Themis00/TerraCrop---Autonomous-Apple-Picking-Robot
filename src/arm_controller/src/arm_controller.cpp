#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "fsm/action/move_arm.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "ik_solver.hpp"
#include <type_traits>  // For std::underlying_type

using std::placeholders::_1;
using std::placeholders::_2;

class MoveArmServer : public rclcpp::Node
{
public:
    using MoveArm = fsm::action::MoveArm;
    using GoalHandle = rclcpp_action::ServerGoalHandle<MoveArm>;

    MoveArmServer() : Node("move_arm_server")
    {
        // Create action server for MoveArm
        action_server_ = rclcpp_action::create_server<MoveArm>(
            this,
            "move_arm",
            std::bind(&MoveArmServer::handle_goal, this, _1, _2),
            std::bind(&MoveArmServer::handle_cancel, this, _1),
            std::bind(&MoveArmServer::handle_accepted, this, _1)
        );

        joint_trajectory_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>("/mirte_master_arm_controller/joint_trajectory", 10);

    }

private:
    rclcpp_action::Server<MoveArm>::SharedPtr action_server_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr joint_trajectory_pub_;

    // Handle incoming goal
    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID &,
        std::shared_ptr<const MoveArm::Goal> goal)
    {
        RCLCPP_INFO(this->get_logger(), "Received goal: x=%.2f, y=%.2f, z=%.2f", goal->x, goal->y, goal->z);
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    // Handle cancel request
    rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle> /*goal_handle*/)
    {
        RCLCPP_INFO(this->get_logger(), "Received cancel request.");
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    // Handle accepted goal
    void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
    {
        std::thread{std::bind(&MoveArmServer::execute, this, goal_handle)}.detach();
    }

    // Execute the goal
    void execute(const std::shared_ptr<GoalHandle> goal_handle)
    {
        auto result = std::make_shared<MoveArm::Result>();
        auto feedback = std::make_shared<MoveArm::Feedback>();

        double x = goal_handle->get_goal()->x;
        double y = goal_handle->get_goal()->y;
        double z = goal_handle->get_goal()->z;

        // Instantiate the IK solver and calculate joint angles
        IkSolver ik_solver;
        std::vector<double> joint_angles = ik_solver.calculateAngles(x, y, z);

        RCLCPP_INFO(this->get_logger(), "Calculated joint angles: %.2f, %.2f, %.2f, %.2f", joint_angles[0], joint_angles[1], joint_angles[2], joint_angles[3]);

        // Provide feedback to the client
        feedback->status = "Goal joint angles: " + std::to_string(joint_angles[0]) + " " +
                          std::to_string(joint_angles[1]) + " " +
                          std::to_string(joint_angles[2]) + " " +
                          std::to_string(joint_angles[3]);
        goal_handle->publish_feedback(feedback);

        RCLCPP_INFO(this->get_logger(), "Executing arm movement...");

        send_joint_trajectory(joint_angles);

        // Simulate movement and provide feedback while the action is being executed
        for (int i = 0; i <= 5; ++i) {
            if (goal_handle->is_canceling()) {
                result->success = false;
                result->message = "Canceled.";
                goal_handle->canceled(result);
                RCLCPP_INFO(this->get_logger(), "Goal canceled.");
                return;
            }

            feedback->status = "Moving... Step " + std::to_string(i);
            goal_handle->publish_feedback(feedback);
            rclcpp::sleep_for(std::chrono::milliseconds(500));
        }

        if (rclcpp::ok()) {
            result->success = true;
            result->message = "Reached position.";
            goal_handle->succeed(result);
            RCLCPP_INFO(this->get_logger(), "Arm moved successfully.");
        }
    }

    void send_joint_trajectory(const std::vector<double> &joint_angles)
    {
        trajectory_msgs::msg::JointTrajectory joint_trajectory_msg;
        trajectory_msgs::msg::JointTrajectoryPoint point;

        // Define the joint names
        joint_trajectory_msg.joint_names = {
            "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_joint"
        };

        point.positions = joint_angles;  // Set the joint angles from IK solver
        point.time_from_start.sec = 5;  // Set the time to 5 seconds for the movement

        joint_trajectory_msg.points.push_back(point);

        // Publish the joint trajectory
        joint_trajectory_pub_->publish(joint_trajectory_msg);
    }

};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MoveArmServer>());
    rclcpp::shutdown();
    return 0;
}
