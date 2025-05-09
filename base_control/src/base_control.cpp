#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;        // lets us write 10s

class BaseControl: public rclcpp::Node
{
public:
BaseControl()
  : Node("base_control"), count_{0}
  {
    /* Publish on the typical “cmd_vel” topic, QoS 10-deep. */
    pub_ = create_publisher<geometry_msgs::msg::Twist>("/mirte_base_controller/cmd_vel", 10);

    /* Run the callback every 10 seconds. */
    timer_ = create_wall_timer(
      10s, std::bind(&BaseControl::timer_callback, this));
  }

private:
  void timer_callback()
  {
    geometry_msgs::msg::Twist twist;
    /* Example pattern: alternate forward/backward motion. */
    twist.linear.x  = (count_ % 2 == 0) ? 1 : -1;   // m s⁻¹
    twist.angular.z = 0.0;                              // rad s⁻¹
    ++count_;

    RCLCPP_INFO(get_logger(), "Publishing Twist: linear.x = %.2f",
                twist.linear.x);
    pub_->publish(twist);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::size_t count_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BaseControl>());
  rclcpp::shutdown();
  return 0;
}
