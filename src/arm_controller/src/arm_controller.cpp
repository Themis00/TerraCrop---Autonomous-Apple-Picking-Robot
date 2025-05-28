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
#include "simple_gripper_node.hpp"
#include <sensor_msgs/msg/joint_state.hpp>
#include <unordered_map>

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

        joint_state_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            std::bind(&MoveArmServer::joint_state_callback, this, std::placeholders::_1));

        target_joints_ = {
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_joint",
            "shoulder_pan_joint"
        };

    }

private:
    rclcpp_action::Server<MoveArm>::SharedPtr action_server_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr joint_trajectory_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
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
        // bool home = goal_handle->get_goal()->home;

        // if (home){
        //     RCLCPP_INFO(this->get_logger(), "Executing arm movement...");
        //     std::vector<double> zeros = {0.0, 0.0, 0.0, 0.0,};
        //     send_joint_trajectory(zeros);
        //     RCLCPP_INFO(this->get_logger(), "Arm movement sent successfully.");
        //     return;
        // }
        if (1 == 2){} //placeholder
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
                                std::to_string(target_joint_angles[3]); // Shoulder pan, shoulder lift, elbow, wrist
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

                auto joint_positions = this->get_current_joint_positions();

                if (!joint_positions.empty()) {
                    double shoulder = joint_positions["shoulder_lift_joint"];
                    double elbow = joint_positions["elbow_joint"];
                    double wrist = joint_positions["wrist_joint"];
                    double pan = joint_positions["shoulder_pan_joint"];

                    // Example logic: check if joint is close to a goal
                    double total_error = abs(pan - target_joint_angles[0]) + 
                                        abs(shoulder - target_joint_angles[1]) + 
                                        abs(elbow - target_joint_angles[2]) + 
                                        abs(wrist - target_joint_angles[3]);

                    if (total_error < 0.05){
                        result->success = true;
                        result->message = "Goal reached.";
                        goal_handle->succeed(result);
                        RCLCPP_INFO(this->get_logger(), "Arm moved successfully.");
                        return;
                    }

                    else{
                        feedback_->status = "Error: " + std::to_string(total_error);
                        goal_handle->publish_feedback(feedback_);
                        feedback_->status = " (Target: " +
                                            std::to_string(target_joint_angles[0]) + ", " +
                                            std::to_string(target_joint_angles[1]) + ", " +
                                            std::to_string(target_joint_angles[2]) + ", " +
                                            std::to_string(target_joint_angles[3]) + ")";   
                        goal_handle->publish_feedback(feedback_);
                        feedback_->status = "(Current: " + 
                                            std::to_string(pan) + ", " + std::to_string(shoulder) + ", " +
                                            std::to_string(elbow) + ", " + std::to_string(wrist) + ")";
                        goal_handle->publish_feedback(feedback_);
                    }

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
    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mutex_);  // Ensure thread safety if accessed elsewhere

        for (size_t i = 0; i < msg->name.size(); ++i)
        {
            const std::string& joint_name = msg->name[i];
            if (target_joints_.count(joint_name) && i < msg->position.size())
            {
                current_joint_positions_[joint_name] = msg->position[i];
            }
        }
    }

    std::unordered_map<std::string, double> get_current_joint_positions()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return current_joint_positions_;
    }

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
    std::unordered_map<std::string, double> current_joint_positions_;
    std::unordered_set<std::string> target_joints_{
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_joint",
        "shoulder_pan_joint"
    };
    std::mutex mutex_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MoveArmServer>());
    rclcpp::shutdown();
    return 0;
}
