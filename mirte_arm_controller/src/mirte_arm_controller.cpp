#include "mirte_arm_controller.hpp"
#include <csignal>
#include <atomic>
#include <thread>
#include <chrono>

// Flag to handle shutdown requests
std::atomic<bool> g_shutdown_requested(false);

// Signal handler for Ctrl+C (SIGINT)
void signal_handler(int signum) {
    g_shutdown_requested.store(true);  // Set the flag when Ctrl+C is pressed
}

MirteArmController::MirteArmController()
    : Node("mirte_arm_controller")
{
    // Create publisher for joint trajectory
    arm_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "/mirte_master_arm_controller/joint_trajectory", 10);

    // Create action client for gripper control
    gripper_client_ = rclcpp_action::create_client<control_msgs::action::GripperCommand>(
        this, "/mirte_master_gripper_controller/gripper_cmd");

    // Wait for the action server to be available
    gripper_client_->wait_for_action_server();
}

void MirteArmController::send_gripper_goal(bool close)
{
    // Set the gripper position (0.1 for close, -0.1 for open)
    float position = close ? 0.1f : -0.1f;
    auto goal_msg = control_msgs::action::GripperCommand::Goal();
    goal_msg.command.position = position;

    // Send the goal asynchronously
    auto send_goal_future = gripper_client_->async_send_goal(goal_msg);

    // Wait for the goal to be accepted
    auto goal_handle = send_goal_future.get();

    if (!goal_handle) {
        RCLCPP_ERROR(this->get_logger(), "Goal was rejected");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Goal accepted, awaiting result...");

    // Get the result of the action with a timeout (e.g., 10 seconds)
    auto result_future = gripper_client_->async_get_result(goal_handle);
    if (result_future.wait_for(std::chrono::seconds(10)) == std::future_status::timeout) {
        RCLCPP_ERROR(this->get_logger(), "Timed out waiting for result");
        return;
    }

    if (result_future.valid()) {
        auto result = result_future.get();
        if (result.result) {
            RCLCPP_INFO(this->get_logger(), "Gripper position: %f", result.result->position);
        } else {
            RCLCPP_ERROR(this->get_logger(), "Failed to receive result");
        }
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to get result");
    }
}

void MirteArmController::publish_joint_trajectory()
{
    // Create a JointTrajectory message
    auto joint_trajectory_msg = trajectory_msgs::msg::JointTrajectory();
    
    // Set the joint names
    joint_trajectory_msg.joint_names = {
        "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_joint"
    };
    
    // Set the trajectory points
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {0.0, 0.0, 0.0, 0.0};  // Joint positions
    point.time_from_start.sec = 3;  // Time duration (3 seconds)
    point.time_from_start.nanosec = 0;

    // Add the point to the trajectory
    joint_trajectory_msg.points.push_back(point);

    // Publish the message to the arm controller
    arm_pub_->publish(joint_trajectory_msg);
    RCLCPP_INFO(this->get_logger(), "Published joint trajectory to /mirte_master_arm_controller/joint_trajectory");
}

int main(int argc, char **argv)
{
    // Register signal handler for SIGINT (Ctrl+C)
    signal(SIGINT, signal_handler);

    rclcpp::init(argc, argv);
    auto controller = std::make_shared<MirteArmController>();

    // Example of sending a gripper goal to close the gripper (position 0.1)
    controller->send_gripper_goal(true);  // Close gripper

    // Example of sending a gripper goal to open the gripper (position -0.1)
    controller->send_gripper_goal(false);  // Open gripper

    // Publish the joint trajectory
    controller->publish_joint_trajectory();

    // Manual loop to spin and check for shutdown request
    while (rclcpp::ok() && !g_shutdown_requested.load()) {
        rclcpp::spin_some(controller);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));  // Sleep for 100ms
    }

    // Once the shutdown signal is set, call shutdown
    RCLCPP_INFO(controller->get_logger(), "Shutdown requested, exiting.");
    rclcpp::shutdown();

    return 0;
}
