#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <filesystem>
#include <memory>
#include <string>

class CameraViewer : public rclcpp::Node{
public:
    CameraViewer() : rclcpp::Node("camera_viewer"){
        use_gui_ = declare_parameter<bool>("use_gui", true);
        save_dir_ = declare_parameter<std::string>("save_dir", "");
        save_period_ = declare_parameter<double>("save_period", 2.0);
        last_save_time_ = 0.0;

        if (!save_dir_.empty()){
            std::filesystem::create_directories(save_dir_);
        }

        sub_ = create_subscription<sensor_msgs::msg::Image>(
            "/camera/image_raw", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::Image::ConstSharedPtr msg){
                this->onImage(msg);
            });
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
    bool use_gui_ = true;
    std::string save_dir_;
    double save_period_ = 2.0;
    double last_save_time_ = 0.0;
    int frame_count_ = 0;
    double fps_ = 0.0;
    bool first_frame_ = true;
    rclcpp::Time last_fps_time_;

    void onImage(const sensor_msgs::msg::Image::ConstSharedPtr &msg){
        cv_bridge::CvImagePtr cv_ptr;
        try{
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        }catch(cv_bridge::Exception &e){
            RCLCPP_ERROR(get_logger(), "cv_bridge exception: %s", e.what());
            return;
        }
        const cv::Mat & frame = cv_ptr->image.clone();
        const double stamp = rclcpp::Time(msg->header.stamp).seconds();

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                             "Mat: %dx%d channels=%d, depth=%d",
                             frame.cols, frame.rows, frame.channels(), frame.depth());

        // 统计帧率
        ++frame_count_;
        const rclcpp::Time now = this->now();
        if (first_frame_){
            last_fps_time_ = now;
            first_frame_ = false;
        }
        const double elapsed = (now - last_fps_time_).seconds();
        if (elapsed >= 1.0){
            fps_ = frame_count_ / elapsed;
            frame_count_ = 0;
            last_fps_time_ = now;
        }

        // hud,画面显示数据
        const std::string hud = cv::format("%dx%d %.1f FPS t=%.2fs", frame.cols, frame.rows, fps_, stamp);
        cv::putText(frame, hud, cv::Point(12, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7,
                    cv::Scalar(0, 0, 0), 4);
        cv::putText(frame, hud, cv::Point(12, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7,
                    cv::Scalar(0, 255, 0), 1);

        // 显示图像
        if (use_gui_){
            cv::imshow("camera_viewer", frame);
            if (cv::waitKey(1) == 'q'){
                rclcpp::shutdown();
            }
        }

        // 保存图像
        double now_sec = this->now().seconds();
        if (!save_dir_.empty() && now_sec - last_save_time_ >= save_period_){
            last_save_time_ = now_sec;

            double stamp_ms = msg->header.stamp.sec * 1000.0
                            + msg->header.stamp.nanosec / 1e6;
            const std::string path = save_dir_ + "/frame_"
                + std::to_string(static_cast<long long>(stamp_ms)) + ".png";
            if (cv::imwrite(path, frame)){
                RCLCPP_INFO(get_logger(), "Saved image to %s", path.c_str());
            } else {
                RCLCPP_ERROR(get_logger(), "Failed to save image to %s", path.c_str());
            }
        }
    }
};

int main(int argc, char **argv){
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CameraViewer>());
    rclcpp::shutdown();

    return 0;
}
