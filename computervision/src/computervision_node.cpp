#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <filesystem>
#include <chrono>
#include <sstream>

class ImageSaver : public rclcpp::Node
{
public:
    ImageSaver() : Node("image_saver_node"), counter_(0)
    {
        subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/gripper_camera/image_raw", 10,
            std::bind(&ImageSaver::image_callback, this, std::placeholders::_1));

        std::filesystem::create_directory("saved_images");
        RCLCPP_INFO(this->get_logger(), "Beeldopslag gestart op /camera/color/image_raw");
    }

private:
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try
        {
            cv::Mat image = cv_bridge::toCvCopy(msg, "bgr8")->image;

            std::ostringstream filename;
            filename << "saved_images/frame_" << std::setw(4) << std::setfill('0') << counter_++ << ".jpg";
            cv::imwrite(filename.str(), image);

            RCLCPP_INFO(this->get_logger(), "Afbeelding opgeslagen: %s", filename.str().c_str());
        }
        catch (cv_bridge::Exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge fout: %s", e.what());
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
    int counter_;
};
 
int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImageSaver>());
    rclcpp::shutdown();
    return 0;
}
