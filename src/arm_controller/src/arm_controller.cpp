#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "fsm/action/move_arm.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "control_msgs/msg/joint_trajectory_controller_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "ik_solver.hpp"
#include "simple_gripper_node.hpp"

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

        // Create subscriber to listen to the controller state (JointTrajectoryControllerState)
        controller_state_sub_ = create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
            "/mirte_master_arm_controller/state",
            10,
            std::bind(&MoveArmServer::controller_state_callback, this, _1)
        );

    }

private:
    rclcpp_action::Server<MoveArm>::SharedPtr action_server_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr joint_trajectory_pub_;
    rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr controller_state_sub_;
    SimpleGripper gripper_;

    // Feedback object to send to the client
    std::shared_ptr<MoveArm::Feedback> feedback_;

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

        double x = goal_handle->get_goal()->x;
        double y = goal_handle->get_goal()->y;
        double z = goal_handle->get_goal()->z;
        bool home = goal_handle->get_goal()->home;

        if (home){
            RCLCPP_INFO(this->get_logger(), "Executing arm movement...");
            std::vector<double> zeros = {0.0, 0.0, 0.0, 0.0,};
            send_joint_trajectory(zeros);
            RCLCPP_INFO(this->get_logger(), "Arm movement sent successfully.");
            return;
        }

        else{

            // Instantiate the IK solver and calculate joint angles
            IkSolver ik_solver;
            std::vector<double> target_joint_angles = ik_solver.calculateAngles(x, y, z);

            RCLCPP_INFO(this->get_logger(), "Calculated joint angles: %.2f, %.2f, %.2f, %.2f", target_joint_angles[0], target_joint_angles[1], target_joint_angles[2], target_joint_angles[3]);

            // Provide feedback to the client
            feedback_ = std::make_shared<MoveArm::Feedback>();
            feedback_->status = "Goal joint angles: " + std::to_string(target_joint_angles[0]) + " " +
                                std::to_string(target_joint_angles[1]) + " " +
                                std::to_string(target_joint_angles[2]) + " " +
                                std::to_string(target_joint_angles[3]);
            goal_handle->publish_feedback(feedback_);

            RCLCPP_INFO(this->get_logger(), "Executing arm movement...");

            send_joint_trajectory(target_joint_angles);

            // Wait for feedback from the controller and update progress
            while (rclcpp::ok()) {
                if (goal_handle->is_canceling()) {
                    result->success = false;
                    result->message = "Canceled.";
                    goal_handle->canceled(result);
                    RCLCPP_INFO(this->get_logger(), "Goal canceled.");
                    return;
                }
                
                // publish feedback on error
                if (error_positions_) {
                    // Calculate the squared sum of errors using std::accumulate

                    send_joint_trajectory(target_joint_angles);

                    double error_magnitude = std::accumulate(error_positions_->begin(), error_positions_->end(), 0.0,
                        [](double sum, double error) { return sum + error * error; });

                    // Calculate the Euclidean norm (square root of the sum of squared errors)
                    error_magnitude = std::sqrt(error_magnitude);

                    feedback_->status = "Error: " + std::to_string(error_magnitude) + " (Target: " +
                                        std::to_string(target_joint_angles[0]) + ", " +
                                        std::to_string(target_joint_angles[1]) + ", " +
                                        std::to_string(target_joint_angles[2]) + ", " +
                                        std::to_string(target_joint_angles[3]) + ")";
                    goal_handle->publish_feedback(feedback_);
                }

                // Stop if the error is small enough
                if (error_positions_ && std::accumulate(error_positions_->begin(), error_positions_->end(), 0.0,
                    [](double sum, double error) { return sum + error * error; }) < 0.01) {  // Threshold for completion

                    // Trigger gripper movement when goal is reached
                    gripper_.gripper_movement(false);  // Toggle gripper (open/close) upon goal completion

                    result->success = true;
                    result->message = "Goal reached.";
                    goal_handle->succeed(result);
                    RCLCPP_INFO(this->get_logger(), "Arm moved successfully.");
                    return;
                }

                rclcpp::sleep_for(std::chrono::milliseconds(500));
            }
        }

        result->success = false;
        result->message = "Movement failed.";
        
        RCLCPP_INFO(this->get_logger(), "Arm movement failed.");
    }

    // Send joint trajectory to the controller
    void send_joint_trajectory(const std::vector<double>& joint_angles)
    {
        trajectory_msgs::msg::JointTrajectory joint_trajectory_msg;
        trajectory_msgs::msg::JointTrajectoryPoint point;

        joint_trajectory_msg.joint_names = {
            "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_joint"
        };

        point.positions = joint_angles;
        point.time_from_start.sec = 5;  // Set time to 5 seconds for the movement

        joint_trajectory_msg.points.push_back(point);

        joint_trajectory_pub_->publish(joint_trajectory_msg);
    }

    // Callback for controller state
    void controller_state_callback(const control_msgs::msg::JointTrajectoryControllerState::SharedPtr msg)
    {
        // Capture the error positions from the message
        error_positions_ = msg->error.positions;
    }

    std::optional<std::vector<double>> error_positions_;  // Store error positions from the controller
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MoveArmServer>());
    rclcpp::shutdown();
    return 0;
}
