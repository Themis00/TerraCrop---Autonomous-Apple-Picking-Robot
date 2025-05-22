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

        // Create action client for FollowJointTrajectory
        arm_action_client_ = rclcpp_action::create_client<control_msgs::action::FollowJointTrajectory>(
            this,
            "/mirte_master_arm_controller/follow_joint_trajectory"
        );

        if (!arm_action_client_->wait_for_action_server(std::chrono::seconds(10))) {
            RCLCPP_ERROR(this->get_logger(), "Action server '/mirte_master_arm_controller/follow_joint_trajectory' is not available.");
        } else {
            RCLCPP_INFO(this->get_logger(), "Action server '/mirte_master_arm_controller/follow_joint_trajectory' is ready.");
        }

        RCLCPP_INFO(this->get_logger(), "MoveArm Action Server Ready.");
    }

private:
    rclcpp_action::Server<MoveArm>::SharedPtr action_server_;
    rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SharedPtr arm_action_client_;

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

        // Create goal for FollowJointTrajectory action
        auto goal_msg = control_msgs::action::FollowJointTrajectory::Goal();
        std::vector<std::string> joint_names = {"shoulder_pan", "shoulder_lift", "elbow", "wrist"};
        trajectory_msgs::msg::JointTrajectory trajectory;
        trajectory.joint_names = joint_names;

        // Create a joint trajectory point (for a single point trajectory)
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions = joint_angles;  // Set the joint angles from IK solver
        point.velocities = {0.0, 0.0, 0.0, 0.0};  // Set velocities to zero
        point.accelerations = {0.0, 0.0, 0.0, 0.0};  // Set accelerations to zero
        point.effort = {0.0, 0.0, 0.0, 0.0};  // Set effort to zero
        point.time_from_start = rclcpp::Duration(std::chrono::seconds(3));  // Set the time to 3 seconds
        trajectory.points.push_back(point);

        goal_msg.trajectory = trajectory;

        // Send goal to action client (FollowJointTrajectory)
        auto send_goal_options = rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SendGoalOptions();

        send_goal_options.feedback_callback = [this](std::shared_ptr<rclcpp_action::ClientGoalHandle<control_msgs::action::FollowJointTrajectory>>,
                                                      std::shared_ptr<const control_msgs::action::FollowJointTrajectory::Feedback> feedback) {
            if (feedback) {
                // Log actual and desired joint states
                RCLCPP_INFO(this->get_logger(), "FollowJointTrajectory Feedback: Actual positions: %f, %f, %f, %f",
                            feedback->actual.positions[0], feedback->actual.positions[1],
                            feedback->actual.positions[2], feedback->actual.positions[3]);
                RCLCPP_INFO(this->get_logger(), "FollowJointTrajectory Feedback: Desired positions: %f, %f, %f, %f",
                            feedback->desired.positions[0], feedback->desired.positions[1],
                            feedback->desired.positions[2], feedback->desired.positions[3]);
            } else {
                RCLCPP_WARN(this->get_logger(), "No feedback received.");
            }
        };

        send_goal_options.result_callback = [this, goal_handle, result](const rclcpp_action::ClientGoalHandle<control_msgs::action::FollowJointTrajectory>::WrappedResult & res) {
            if (res.code == rclcpp_action::ResultCode::SUCCEEDED) {
                RCLCPP_INFO(this->get_logger(), "FollowJointTrajectory succeeded.");
                result->success = true;
                result->message = "Arm movement succeeded.";
                goal_handle->succeed(result);
            } else {
                RCLCPP_ERROR(this->get_logger(), "FollowJointTrajectory failed with error code: %d", static_cast<std::underlying_type<rclcpp_action::ResultCode>::type>(res.code));
                result->success = false;
                result->message = "Arm movement failed.";
                goal_handle->canceled(result);
            }
        };

        RCLCPP_INFO(this->get_logger(), "Sending FollowJointTrajectory goal...");
        arm_action_client_->async_send_goal(goal_msg, send_goal_options);

        arm_action_client_->wait_for_action_server(std::chrono::seconds(10));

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

};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MoveArmServer>());
    rclcpp::shutdown();
    return 0;
}
