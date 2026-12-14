#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <robomini_interfaces/msg/vision_to_gimbal.hpp>
#include <robomini_interfaces/msg/gimbal_to_vision.hpp>
#include "rune_vision/geometry.hpp"
#include <sensor_msgs/image_encodings.hpp>


#include <memory>

#include <cmath>
#include <vector>
#include <algorithm>

class RuneVision : public rclcpp::Node
{
public:
  RuneVision() : Node("rune_vision")
    {
        debug_pub = create_publisher<sensor_msgs::msg::Image>("/rune_vision/debug_image", 2);
        image_sub_ = create_subscription<sensor_msgs::msg::Image>(
            "/camera/image_raw",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::Image::ConstSharedPtr msg) {onImage(msg);});
        info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/camera_info", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { onInfo(msg); });
        gimbal_pub = create_publisher<robomini_interfaces::msg::VisionToGimbal>("/vision_to_gimbal", 10);
        gimbal_sub_ = create_subscription<robomini_interfaces::msg::GimbalToVision>(
            "/gimbal_to_vision", 10,
            [this](const robomini_interfaces::msg::GimbalToVision::SharedPtr msg) { onGimbal(msg); });
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub;
    rclcpp::Subscription<robomini_interfaces::msg::GimbalToVision>::SharedPtr gimbal_sub_;
    rclcpp::Publisher<robomini_interfaces::msg::VisionToGimbal>::SharedPtr gimbal_pub;

    struct GimbalState
    {
        double yaw{0}, pitch{0}, yaw_vel{0}, pitch_vel{0};
        double bullet_speed{12.0};
        rv::Q4 q{};   // w,x,y,z（IMU 四元数）
    };
    GimbalState gimbal_;
    std::vector<cv::Point2f> pending_bars;   // 4 条灯条中心（按 group 排序顺序）

    void onImage(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
    {
        cv_bridge::CvImagePtr cv_ptr;
        try
        {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        }
        catch (cv_bridge::Exception & e)
        {
            RCLCPP_ERROR(get_logger(), "cv_bridge exception: %s", e.what());
            return;
        }

        if (!K.ok()){fallback(cv_ptr->image.size());}   // CameraInfo 未到先用 HFOV 估算

        cv::Mat hsv;
        cv::cvtColor(cv_ptr->image, hsv, cv::COLOR_BGR2HSV);

        cv::Mat mask;
        cv::inRange(hsv, cv::Scalar(95, 100, 150), cv::Scalar(119, 255, 255), mask);

        const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5,5));
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        struct Bar{cv::Point2f c; float w{0}, h{0}, area{0};};

        std::vector<Bar> bars;
        int kept = 0;
        for (const auto & c : contours)
        {
            const double area = cv::contourArea(c);
            if (area < 20.0 ||area > 600.0){continue;}

            const cv::RotatedRect rr = cv::minAreaRect(c);
            float w = rr.size.width;
            float h = rr.size.height;
            if (w < h){std::swap(w, h);}
            const double aspect = w / std::max(h, 1e-3F);
            if (aspect < 1.4 || aspect > 8.0){continue;}

            ++kept;
            bars.push_back({rr.center, w, h, static_cast<float>(area)});
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "blob center=(%.1f,%.1f) size=%.1fx%.1f aspect=%.2f area=%.0f", rr.center.x, rr.center.y, w, h, aspect, area);
        }

        std::vector<int> label(bars.size(), -1);
        int cluster_count = 0;
        for (size_t i = 0; i < bars.size(); ++i)
        {
            if (label[i] >= 0){continue;}
            label[i] = cluster_count;
            std::vector<std::size_t> stack{i};
            while (!stack.empty())
            {
                const std::size_t cur = stack.back();
                stack.pop_back();
                for (std::size_t j = 0; j < bars.size(); ++j)
                {
                    if (label[j] >= 0){continue;}
                    const double d = std::hypot(bars[cur].c.x - bars[j].c.x, bars[cur].c.y - bars[j].c.y);
                    if (d <= 70.0){label[j] = cluster_count; stack.push_back(j);}
                }
            }
            ++cluster_count;
        }

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "候选灯条 %d 条(原始轮廓%zu个)", kept, contours.size());

        cv::Mat out = cv_ptr->image.clone();

        pending_bars.clear();
        for (int k = 0;k<cluster_count;++k)
        {

            std::vector<Bar> group;
            for (size_t i = 0; i < bars.size(); ++i)
            {
                if (label[i] == k){group.push_back(bars[i]);}
            }
            if (group.size() < 2){continue;}

            cv::Point2f center(0,0);
            for (const auto & b : group){center += b.c;}
            center *= 1.0F / static_cast<float>(group.size());
            std::sort(group.begin(), group.end(), [&center](const Bar & a, const Bar & b){
                return std::atan2(-(a.c.y - center.y), a.c.x - center.x) < std::atan2(-(b.c.y - center.y), b.c.x - center.x);
            });

            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "plate %d: %zu 条灯条 @ (%.0f,%.0f) -> %s", k, group.size(), center.x, center.y, group.size() == 4 ? "PENDING" : "ACTIVE/其他");

            const bool pending = (group.size() == 4);
            if (pending)
            {
                pending_bars.clear();
                for (const auto & b : group){pending_bars.push_back(b.c);}   // group 已按中心角排序
            }
            const cv::Scalar color = pending ? cv::Scalar(0,255,255) : cv::Scalar(160,160,160);

            float x0 = 1e9F, y0 = 1e9F, x1 = -1e9F, y1 = -1e9F;
            for (const auto & b : group)
            {
                x0 = std::min(x0, b.c.x -  35.0F);
                y0 = std::min(y0, b.c.y - 35.0F);
                x1 = std::max(x1, b.c.x + 35.0F);
                y1 = std::max(y1, b.c.y + 35.0F);
            }

            // x0 = c.x - 35 在灯条靠近图像边缘时可能为负，x1 = c.x + 35 可能超出宽高,改成下面写法可使画框完整
            x0 = std::max(0.0F, std::min(x0, static_cast<float>(out.cols - 1)));
            y0 = std::max(0.0F, std::min(y0, static_cast<float>(out.rows - 1)));
            x1 = std::max(0.0F, std::min(x1, static_cast<float>(out.cols - 1)));
            y1 = std::max(0.0F, std::min(y1, static_cast<float>(out.rows - 1)));

            cv::rectangle(out, cv::Rect((int)x0, (int)y0, (int)(x1 - x0), (int)(y1 - y0)), color, 2);
            cv::drawMarker(out, center, color, cv::MARKER_CROSS, 12, 1);
            cv::putText(out, pending ? "PENDING-4" : ("ACTIVE" + std::to_string(group.size())), cv::Point((int)x0, (int)y0 - 6), cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 1);
            for (const auto & b : group)
            {
                cv::circle(out, b.c, 3, cv::Scalar(0,255,0), -1);
            }
        }

        computeAndPublishAim();

        cv_bridge::CvImage debug(msg->header, sensor_msgs::image_encodings::BGR8, out);
        debug_pub->publish(*debug.toImageMsg());
    }

    struct Intrinsics
    {
        double fx{0}, fy{0}, cx{0}, cy{0};
        bool ok() const {return fx > 1 && fy > 1;}
    };

    Intrinsics K;

    void onInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg)
    {
        K.fx = msg->k[0];
        K.fy = msg->k[4];
        K.cx = msg->k[2];
        K.cy = msg->k[5];
    }

    //CameraInfo 还没到时用HFOV估算（HFOV = 60度，宽1280）
    void fallback(const cv::Size & size)
    {
        const double HFOV = 60.0 * rv::kPi / 180.0;
        K.fx = K.fy = (size.width / 2.0) / std::tan(HFOV / 2.0);
        K.cx = size.width / 2.0;
        K.cy = size.height / 2.0;
    }

    bool solvePnP(const std::vector<cv::Point2f> & bars_ccw, const Intrinsics & K, cv::Vec3d * tvec)
    {
        if (bars_ccw.size() != 4 || !K.ok()){return false;}

        const float a = 0.0475F;
        std::vector<cv::Point3f> obj{{a, 0, 0}, {0, a, 0}, {-a, 0, 0}, {0, -a, 0}};

        const cv::Mat Kmat = (cv::Mat_<double>(3,3) << K.fx, 0, K.cx, 0, K.fy, K.cy, 0, 0, 1);
        cv::Mat rvec, t;
        if (!cv::solvePnP(obj, bars_ccw, Kmat, cv::Mat(), rvec, t, false, cv::SOLVEPNP_ITERATIVE)){return false;}

        *tvec = cv::Vec3d(t.at<double>(0), t.at<double>(1), t.at<double>(2));
        return true;
    }

    void onGimbal(const robomini_interfaces::msg::GimbalToVision::SharedPtr & msg)
    {
        gimbal_.yaw = msg->yaw;
        gimbal_.pitch = msg->pitch;
        gimbal_.yaw_vel = msg->yaw_vel;
        gimbal_.pitch_vel = msg->pitch_vel;
        gimbal_.bullet_speed = msg->bullet_speed;
        gimbal_.q = {msg->q[0], msg->q[1], msg->q[2], msg->q[3]};   // 顺序 w,x,y,z
    }

    // PnP -> 相机系 -> 世界系 -> 弹道解算 -> 发布云台指令
    void computeAndPublishAim()
    {
        if (pending_bars.size() != 4){return;}

        const rv::V3 cam = rv::cameraPosition(gimbal_.yaw, gimbal_.pitch);

        cv::Vec3d tvec;
        if (!solvePnP(pending_bars, K, &tvec)){return;}

        const rv::V3 p_world = rv::opticalToWorld({tvec[0], tvec[1], tvec[2]}, cam, gimbal_.q);

        const double v = gimbal_.bullet_speed > 1.0 ? gimbal_.bullet_speed : 12.0;
        const rv::Aim aim = rv::solveAimIterative(p_world, v, gimbal_.yaw, gimbal_.pitch);

        // 由当前朝向到目标所需的相对转角（仅用于显示/日志，不下发）
        double dyaw = aim.yaw - gimbal_.yaw;
        while (dyaw >  rv::kPi) dyaw -= 2.0 * rv::kPi;   // 归一化到 [-π, π]
        while (dyaw < -rv::kPi) dyaw += 2.0 * rv::kPi;
        const double dpitch = aim.pitch - gimbal_.pitch;

        robomini_interfaces::msg::VisionToGimbal cmd;
        cmd.mode = 1;   // 控制云台，不开火
        cmd.yaw = aim.yaw;    // 仍发绝对角（接口约定）
        cmd.pitch = aim.pitch;
        gimbal_pub->publish(cmd);

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
            "world=(%.3f, %.3f, %.3f) abs yaw=%.2f pitch=%.2f | delta yaw=%.2f pitch=%.2f deg",
            p_world.x, p_world.y, p_world.z, rv::rad2deg(aim.yaw), rv::rad2deg(aim.pitch),
            rv::rad2deg(dyaw), rv::rad2deg(dpitch));
    }

};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RuneVision>());
    rclcpp::shutdown();
    return 0;
}
