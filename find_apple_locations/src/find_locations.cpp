#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <mutex>

class ManageLocation : public rclcpp::Node
{
private:
    rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr pixel_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr point_pub_;

    cv::Mat depth_image_;
    bool got_depth_ = false;

    float fx_, fy_, cx_, cy_;
    bool got_camera_info_ = false;

    int pixel_u_ = -1;
    int pixel_v_ = -1;
    bool got_pixel_ = false;

    std::mutex mutex_;

public:
    ManageLocation() : Node("apple_locations_node")
    {
        pixel_sub_ = this->create_subscription<std_msgs::msg::Int32MultiArray>(
            "/location_2D", 10, std::bind(&ManageLocation::pixelCallback, this, std::placeholders::_1));

        depth_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/depth/image_raw", 10, std::bind(&ManageLocation::depthCallback, this, std::placeholders::_1));

        camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/depth/camera_info", 10, std::bind(&ManageLocation::cameraInfoCallback, this, std::placeholders::_1));

        point_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/point_3D", 10);
    }

    void pixelCallback(const std_msgs::msg::Int32MultiArray::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (msg->data.size() >= 2)
        {
            pixel_u_ = msg->data[0];
            pixel_v_ = msg->data[1];
            got_pixel_ = true;
        }
        compute3DPointIfReady();
    }

    void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        fx_ = msg->k[0];
        fy_ = msg->k[4];
        cx_ = msg->k[2];
        cy_ = msg->k[5];
        got_camera_info_ = true;
    }

    void depthCallback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mutex_);

        try
        {
            cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(msg);
            if (cv_ptr->image.type() == CV_16UC1)
            {
                cv_ptr->image.convertTo(depth_image_, CV_32FC1, 1.0 / 1000.0);
            }
            else if (cv_ptr->image.type() == CV_32FC1)
            {
                depth_image_ = cv_ptr->image;
            }
            else
            {
                RCLCPP_WARN(rclcpp::get_logger("ManageLocation"), "Unexpected depth image type: %d", cv_ptr->image.type());
            }
            got_depth_ = true;
        }
        catch (cv_bridge::Exception& e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("ManageLocation"), "cv_bridge exception: %s", e.what());
        }

        compute3DPointIfReady();
    }


    void compute3DPointIfReady()
    {
        if (!(got_pixel_ && got_depth_ && got_camera_info_))
            return;

        if (pixel_u_ < 0 || pixel_v_ < 0 || pixel_v_ >= depth_image_.rows || pixel_u_ >= depth_image_.cols)
        {
            RCLCPP_WARN(this->get_logger(), "Pixel (%d,%d) out of bounds", pixel_u_, pixel_v_);
            return;
        }

        float Z = depth_image_.at<float>(pixel_v_, pixel_u_);
        if (std::isnan(Z) || Z <= 0.0)
        {
            RCLCPP_WARN(this->get_logger(), "Invalid depth at (%d,%d): %f", pixel_u_, pixel_v_, Z);
            return;
        }

        float X = (pixel_u_ - cx_) * Z / fx_;
        float Y = (pixel_v_ - cy_) * Z / fy_;

        std_msgs::msg::Float32MultiArray point_msg;
        point_msg.data = {X, Y, Z};

        point_pub_->publish(point_msg);

        RCLCPP_INFO(this->get_logger(), "3D point: [%.3f, %.3f, %.3f]", X, Y, Z);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ManageLocation>());
    rclcpp::shutdown();
    return 0;
}
