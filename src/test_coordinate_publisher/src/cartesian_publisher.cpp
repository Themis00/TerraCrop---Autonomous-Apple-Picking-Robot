#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

class CartesianPublisher : public rclcpp::Node
{
public:
  CartesianPublisher() : Node("cartesian_publisher")
  {
    publisher_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("goal_arm_cartesian_coordinates", 10);
    timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&CartesianPublisher::publishCoordinates, this)
    );
  }

private:
  void publishCoordinates()
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data = {0.3, 0.0, 0.5};  // Example coordinates (x, y, z)

    publisher_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Published coordinates: [%.2f, %.2f, %.2f]", msg.data[0], msg.data[1], msg.data[2]);
  }

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CartesianPublisher>());
  rclcpp::shutdown();
  return 0;
}
