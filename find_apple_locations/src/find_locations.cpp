#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <mutex>
#include <image_transport/image_transport.hpp>
#include <image_transport/subscriber.hpp>
#include <sensor_msgs/msg/region_of_interest.hpp>

class ManageLocation : public rclcpp::Node
{
private:
    image_transport::Subscriber depth_sub_;
    std::shared_ptr<image_transport::ImageTransport> it_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr point_pub_;
    rclcpp::Subscription<sensor_msgs::msg::RegionOfInterest>::SharedPtr bbox_sub_;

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
        camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/depth/camera_info", 10, std::bind(&ManageLocation::cameraInfoCallback, this, std::placeholders::_1));

        point_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/point_3D", 10);

        bbox_sub_ = this->create_subscription<sensor_msgs::msg::RegionOfInterest>(
            "/apple_detection/bbox_coords", 10,
            std::bind(&ManageLocation::bboxCallback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Subscribed to /apple_detection/bbox_coords");

    }

    void init()
    {
        it_ = std::make_shared<image_transport::ImageTransport>(shared_from_this());


        depth_sub_ = it_->subscribe(
            "/camera/depth/image_raw",
            10,
            std::bind(&ManageLocation::depthCallback, this, std::placeholders::_1));
    }


    void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        fx_ = msg->k[0];
        fy_ = msg->k[4];
        cx_ = msg->k[2];
        cy_ = msg->k[5];
        got_camera_info_ = true;
        RCLCPP_INFO(this->get_logger(), "Camera info received");
    }

    void depthCallback(const sensor_msgs::msg::Image::ConstSharedPtr& msg)
    {
        std::lock_guard<std::mutex> lock(mutex_);

        try
        {
            cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(msg);
            if (cv_ptr->image.type() == CV_16UC1)
            {
                cv_ptr->image.convertTo(depth_image_, CV_32FC1, 1.0 / 1000.0); // mm to meters
            }
            else if (cv_ptr->image.type() == CV_32FC1)
            {
                depth_image_ = cv_ptr->image;
            }
            else
            {
                RCLCPP_WARN(this->get_logger(), "Unexpected image type: %d", cv_ptr->image.type());
                return;
            }

            got_depth_ = true;
            compute3DPointIfReady();
        }
        catch (cv_bridge::Exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        }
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

    void bboxCallback(const sensor_msgs::msg::RegionOfInterest::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mutex_);

        //RCLCPP_INFO(this->get_logger(), "bboxCallback triggered: x=%d, y=%d, w=%d, h=%d",
        //        msg->x_offset, msg->y_offset, msg->width, msg->height);

        pixel_u_ = msg->x_offset + msg->width / 2;
        pixel_v_ = msg->y_offset + msg->height / 2;

        got_pixel_ = true;

        compute3DPointIfReady();
    }

};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ManageLocation>();
    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
