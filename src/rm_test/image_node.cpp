#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include <opencv2/opencv.hpp>
#include <chrono>

class EnvCheckNode : public rclcpp::Node
{
public:
    EnvCheckNode() : Node("env_check_node")
    {
        // 打印版本信息，确认库已正确链接
        RCLCPP_INFO(this->get_logger(), "=== ROS2 + OpenCV 环境检查 ===");
        RCLCPP_INFO(this->get_logger(), "OpenCV Version: %s", CV_VERSION);
        RCLCPP_INFO(this->get_logger(), "cv_bridge header loaded successfully");

        // 创建发布者
        pub_ = this->create_publisher<sensor_msgs::msg::Image>("env_check/image", 10);

        // 定时器：每秒发布一次测试图像
        timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&EnvCheckNode::timer_callback, this));

        RCLCPP_INFO(this->get_logger(), "节点启动成功，等待发布测试图像...");
    }

private:
    void timer_callback()
    {
        // 生成一张 640x480 的纯色测试图（无需摄像头）
        cv::Mat test_img(480, 640, CV_8UC3, cv::Scalar(0, 255, 0));
        cv::putText(test_img, "ROS2+OpenCV OK", cv::Point(50, 240),
                    cv::FONT_HERSHEY_SIMPLEX, 1.5, cv::Scalar(255, 255, 255), 3);

        // 关键验证点：cv_bridge 转换
        auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", test_img).toImageMsg();
        msg->header.stamp = this->now();
        msg->header.frame_id = "env_check_frame";

        pub_->publish(*msg);
        RCLCPP_INFO(this->get_logger(), "✅ 测试图像发布成功 (640x480 bgr8)");
    }

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EnvCheckNode>());
    rclcpp::shutdown();
    return 0;
}