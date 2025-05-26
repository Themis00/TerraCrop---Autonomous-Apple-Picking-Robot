#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/region_of_interest.hpp>
#include <geometry_msgs/msg/point.hpp>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <opencv2/opencv.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <mutex>
#include <limits>
#include <cmath>
#include <optional>

#include "fsm/srv/exchange_point.hpp"

class PointLocator : public rclcpp::Node {
public:
    PointLocator()
    : rclcpp::Node("point_locator_node"),
      tf_buffer_(this->get_clock()),
      tf_listener_(tf_buffer_)
    {
        using std::placeholders::_1;

        camera_info_depth_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/depth/camera_info", 10,
            std::bind(&PointLocator::depthCameraInfoCallback, this, _1));

        camera_info_color_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/color/camera_info", 10,
            std::bind(&PointLocator::colorCameraInfoCallback, this, _1));

        service_ = this->create_service<fsm::srv::ExchangePoint>(
            "exchange_point",
            std::bind(&PointLocator::handleGet3DPoint, this, std::placeholders::_1, std::placeholders::_2));
    }

    void init() {
        it_ = std::make_shared<image_transport::ImageTransport>(shared_from_this());
        depth_sub_ = it_->subscribe("/camera/depth/image_raw", 10,
                                    std::bind(&PointLocator::depthCallback, this, std::placeholders::_1));
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_depth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_color_sub_;
    image_transport::Subscriber depth_sub_;
    std::shared_ptr<image_transport::ImageTransport> it_;
    rclcpp::Service<fsm::srv::ExchangePoint>::SharedPtr service_;

    std::mutex mutex_;
    cv::Mat depth_image_;
    bool got_depth_info_ = false;
    bool got_color_info_ = false;
    bool got_depth_ = false;

    float fx_d_, fy_d_, cx_d_, cy_d_;
    float fx_c_, fy_c_, cx_c_, cy_c_;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    void depthCameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        fx_d_ = msg->k[0];
        fy_d_ = msg->k[4];
        cx_d_ = msg->k[2];
        cy_d_ = msg->k[5];
        got_depth_info_ = true;
        RCLCPP_INFO_ONCE(get_logger(), "Depth camera intrinsics received.");
    }

    void colorCameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        fx_c_ = msg->k[0];
        fy_c_ = msg->k[4];
        cx_c_ = msg->k[2];
        cy_c_ = msg->k[5];
        got_color_info_ = true;
        RCLCPP_INFO_ONCE(get_logger(), "Color camera intrinsics received.");
    }

    void depthCallback(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        try {
            cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(msg);
            if (cv_ptr->image.type() == CV_16UC1) {
                cv_ptr->image.convertTo(depth_image_, CV_32FC1, 1.0 / 1000.0);
            } else if (cv_ptr->image.type() == CV_32FC1) {
                depth_image_ = cv_ptr->image;
            } else {
                RCLCPP_WARN(get_logger(), "Unexpected depth image type: %d", cv_ptr->image.type());
                return;
            }
            got_depth_ = true;
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(get_logger(), "cv_bridge exception: %s", e.what());
        }
    }

    void handleGet3DPoint(
        const std::shared_ptr<fsm::srv::ExchangePoint::Request> request,
        std::shared_ptr<fsm::srv::ExchangePoint::Response> response)
    {
        auto result = compute3DPoint(request->roi);
        if (result) {
            response->point = result.value();
            RCLCPP_INFO(get_logger(), "I have replied to the request");
        } else {
            response->point.x = std::numeric_limits<float>::quiet_NaN();
            response->point.y = std::numeric_limits<float>::quiet_NaN();
            response->point.z = std::numeric_limits<float>::quiet_NaN();
        }
    }

    std::optional<geometry_msgs::msg::Point> compute3DPoint(const sensor_msgs::msg::RegionOfInterest &roi) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!(got_depth_info_ && got_color_info_ && got_depth_)) return std::nullopt;

        geometry_msgs::msg::TransformStamped transform;
        try {
            transform = tf_buffer_.lookupTransform("camera_color_optical_frame",
                                                   "camera_depth_optical_frame",
                                                   tf2::TimePointZero);
        } catch (tf2::TransformException &ex) {
            RCLCPP_WARN(get_logger(), "Transform lookup failed: %s", ex.what());
            return std::nullopt;
        }

        int u_center = roi.x_offset + roi.width / 2;
        int v_center = roi.y_offset + roi.height / 2;

        int width_offset = roi.width / 4;
        int height_offset = roi.height / 4;

        int x_min = u_center - width_offset;
        int x_max = u_center + width_offset;
        int y_min = v_center - height_offset;
        int y_max = v_center + height_offset;

        float sum_x = 0, sum_y = 0, sum_z = 0;
        int count = 0;

        for (int v = 0; v < depth_image_.rows; ++v) {
            for (int u = 0; u < depth_image_.cols; ++u) {
                float Z = depth_image_.at<float>(v, u);
                if (!std::isfinite(Z) || Z <= 0.0f) continue;

                float X_d = (u - cx_d_) * Z / fx_d_;
                float Y_d = (v - cy_d_) * Z / fy_d_;

                tf2::Vector3 pt_d(X_d, Y_d, Z);
                tf2::Transform tf;
                tf2::fromMsg(transform.transform, tf);
                tf2::Vector3 pt_c = tf * pt_d;

                float u_c = fx_c_ * pt_c.x() / pt_c.z() + cx_c_;
                float v_c = fy_c_ * pt_c.y() / pt_c.z() + cy_c_;

                if (u_c < x_min || u_c >= x_max || v_c < y_min || v_c >= y_max)
                    continue;

                sum_x += pt_c.x();
                sum_y += pt_c.y();
                sum_z += pt_c.z();
                count++;
            }
        }

        if (count > 0) {
            geometry_msgs::msg::Point point;
            point.x = sum_x / count;
            point.y = sum_y / count;
            point.z = sum_z / count;
            RCLCPP_INFO(get_logger(), "3D point: [%.3f, %.3f, %.3f] from %d points", point.x, point.y, point.z, count);
            return point;
        } else {
            RCLCPP_WARN(get_logger(), "No valid 3D points found.");
            return std::nullopt;
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PointLocator>();
    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}