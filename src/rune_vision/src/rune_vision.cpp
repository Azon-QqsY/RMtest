#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <robomini_interfaces/msg/vision_to_gimbal.hpp>
#include <robomini_interfaces/msg/gimbal_to_vision.hpp>
#include "rune_vision/geometry.hpp"
#include "rune_vision/tracker.hpp"
#include <robomini_interfaces/msg/score_board.hpp>
#include <sensor_msgs/image_encodings.hpp>


#include <memory>

#include <cmath>
#include <vector>
#include <algorithm>

namespace {
constexpr double kLatency = 0.02;      // 一帧处理/发布延迟（s）
constexpr double kFireAngle = 0.06;    // 允许开火的瞄准误差（rad，约 3.4°）
}  // namespace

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
        // 只用来打日志看阶段进度，不参与瞄准
        score_sub_ = create_subscription<robomini_interfaces::msg::ScoreBoard>(
            "/score", 10,
            [this](const robomini_interfaces::msg::ScoreBoard::SharedPtr msg) { onScore(msg); });
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub;
    rclcpp::Subscription<robomini_interfaces::msg::GimbalToVision>::SharedPtr gimbal_sub_;
    rclcpp::Publisher<robomini_interfaces::msg::VisionToGimbal>::SharedPtr gimbal_pub;
    rclcpp::Subscription<robomini_interfaces::msg::ScoreBoard>::SharedPtr score_sub_;
    rv::RuneTracker tracker_;
    bool have_prev_pose_{false};
    cv::Mat prev_rvec_, prev_tvec_;
    rv::Aim last_aim_{};
    bool have_aim_{false};
    double last_pending_time_{-1.0};
    bool track_{true};
    bool fire_{true};
    bool debug_window_{false};
    int last_hits_[4] = {-1, -1, -1, -1};

    struct GimbalState
    {
        double yaw{0}, pitch{0}, yaw_vel{0}, pitch_vel{0};
        double bullet_speed{12.0};
        rv::Q4 q{};   // w,x,y,z（IMU 四元数）
    };
    GimbalState gimbal_;
    std::vector<cv::Point2f> pending_bars;   // 4 条灯条中心（按 group 排序顺序）

    struct Bar { cv::Point2f c; float w{0}, h{0}, area{0}; };

    // 按颜色阈值提取候选灯条并聚类；聚类半径随灯条宽度自适应
    std::vector<std::vector<Bar>> detectGroups(const cv::Mat & hsv,
                                               const std::vector<cv::Scalar> & lows,
                                               const std::vector<cv::Scalar> & highs)
    {
        cv::Mat mask;
        for (std::size_t i = 0; i < lows.size(); ++i)
        {
            cv::Mat m;
            cv::inRange(hsv, lows[i], highs[i], m);
            mask = mask.empty() ? m : (mask | m);
        }
        const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        std::vector<Bar> bars;
        for (const auto & c : contours)
        {
            const double area = cv::contourArea(c);
            if (area < 12.0 || area > 1500.0) { continue; }
            const cv::RotatedRect rr = cv::minAreaRect(c);
            float w = rr.size.width, h = rr.size.height;
            if (w < h) { std::swap(w, h); }
            const double aspect = w / std::max(h, 1e-3F);
            if (aspect < 1.3 || aspect > 8.5) { continue; }
            bars.push_back({rr.center, w, h, static_cast<float>(area)});
        }

        std::vector<int> label(bars.size(), -1);
        int cluster_count = 0;
        for (std::size_t i = 0; i < bars.size(); ++i)
        {
            if (label[i] >= 0) { continue; }
            label[i] = cluster_count;
            std::vector<std::size_t> stack{i};
            while (!stack.empty())
            {
                const std::size_t cur = stack.back();
                stack.pop_back();
                for (std::size_t j = 0; j < bars.size(); ++j)
                {
                    if (label[j] >= 0) { continue; }
                    const double d = std::hypot(bars[cur].c.x - bars[j].c.x, bars[cur].c.y - bars[j].c.y);
                    const double reach = std::max(70.0, 4.0 * std::max(bars[cur].w, bars[j].w));
                    if (d <= reach) { label[j] = cluster_count; stack.push_back(j); }
                }
            }
            ++cluster_count;
        }

        std::vector<std::vector<Bar>> groups(cluster_count);
        for (std::size_t i = 0; i < bars.size(); ++i) { groups[label[i]].push_back(bars[i]); }
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000, "候选灯条 %zu 条(原始轮廓%zu个)",
                             bars.size(), contours.size());
        return groups;
    }

    bool hasUsableGroup(const std::vector<std::vector<Bar>> & groups) const
    {
        for (const auto & g : groups) { if (g.size() >= 2) { return true; } }
        return false;
    }

    // 按中心角排序（视觉 CCW），返回组中心
    static void sortBars(std::vector<Bar> & group, cv::Point2f & center)
    {
        center = cv::Point2f(0, 0);
        for (const auto & b : group) { center += b.c; }
        center *= 1.0F / static_cast<float>(group.size());
        std::sort(group.begin(), group.end(), [&center](const Bar & a, const Bar & b) {
            return std::atan2(-(a.c.y - center.y), a.c.x - center.x) <
                   std::atan2(-(b.c.y - center.y), b.c.x - center.x);
        });
    }

    // 4 条灯条是否围成方块：四角间隔 ~90°、到中心距离一致
    static bool isSquare(const std::vector<Bar> & g, const cv::Point2f & center)
    {
        if (g.size() != 4) { return false; }
        float rmin = 1e9F, rmax = 0.0F;
        std::vector<float> ang;
        for (const auto & b : g)
        {
            const float dx = b.c.x - center.x, dy = b.c.y - center.y;
            const float r = std::hypot(dx, dy);
            rmin = std::min(rmin, r);
            rmax = std::max(rmax, r);
            float a = std::atan2(-dy, dx);
            if (a < 0) { a += 2.0F * static_cast<float>(rv::kPi); }
            ang.push_back(a);
        }
        if (rmin < 1e-3F || rmax > 1.35F * rmin) { return false; }
        std::sort(ang.begin(), ang.end());
        for (int i = 0; i < 4; ++i)
        {
            const float d = (i < 3) ? (ang[i + 1] - ang[i])
                                    : (ang[0] + 2.0F * static_cast<float>(rv::kPi) - ang[3]);
            if (d < 1.047F || d > 2.094F) { return false; }   // 60° ~ 120°
        }
        return true;
    }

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

        // 灯效颜色：蓝方 H∈[95,119]；红方 H∈[0,10]∪[170,179]。先试蓝，蓝方找不到再试红。
        std::vector<std::vector<Bar>> groups =
            detectGroups(hsv, {cv::Scalar(95, 100, 150)}, {cv::Scalar(119, 255, 255)});
        if (!hasUsableGroup(groups))
        {
            groups = detectGroups(hsv, {cv::Scalar(0, 100, 150), cv::Scalar(170, 100, 150)},
                                  {cv::Scalar(10, 255, 255), cv::Scalar(179, 255, 255)});
        }

        cv::Mat out = cv_ptr->image.clone();
        pending_bars.clear();
        for (const auto & group : groups)
        {
            if (group.size() < 2) { continue; }
            cv::Point2f center;
            std::vector<Bar> sorted = group;
            sortBars(sorted, center);

            // 待激活 = 4 条灯条且真围成方块；已激活 = 2 条（tangential）
            const bool pending = (sorted.size() == 4) && isSquare(sorted, center);
            const bool active = (sorted.size() == 2);
            if (!pending && !active) { continue; }

            if (pending)
            {
                pending_bars.clear();
                for (const auto & b : sorted) { pending_bars.push_back(b.c); }
            }

            const cv::Scalar color = pending ? cv::Scalar(0, 255, 255) : cv::Scalar(160, 160, 160);
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "plate: %zu 灯条 @ (%.0f,%.0f) -> %s",
                                 sorted.size(), center.x, center.y, pending ? "PENDING" : "ACTIVE");

            float x0 = 1e9F, y0 = 1e9F, x1 = -1e9F, y1 = -1e9F;
            for (const auto & b : sorted)
            {
                x0 = std::min(x0, b.c.x - 35.0F);
                y0 = std::min(y0, b.c.y - 35.0F);
                x1 = std::max(x1, b.c.x + 35.0F);
                y1 = std::max(y1, b.c.y + 35.0F);
            }
            x0 = std::max(0.0F, std::min(x0, static_cast<float>(out.cols - 1)));
            y0 = std::max(0.0F, std::min(y0, static_cast<float>(out.rows - 1)));
            x1 = std::max(0.0F, std::min(x1, static_cast<float>(out.cols - 1)));
            y1 = std::max(0.0F, std::min(y1, static_cast<float>(out.rows - 1)));

            cv::rectangle(out, cv::Rect((int)x0, (int)y0, (int)(x1 - x0), (int)(y1 - y0)), color, 2);
            cv::drawMarker(out, center, color, cv::MARKER_CROSS, 12, 1);
            cv::putText(out, pending ? "PENDING" : "ACTIVE", cv::Point((int)x0, (int)y0 - 6),
                        cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 1);
            for (const auto & b : sorted)
            {
                cv::circle(out, b.c, 3, cv::Scalar(0, 255, 0), -1);
            }
        }

        computeAndPublishAim(msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9);

        // 把算出来的瞄准角写进调试画面（第 3 题视频里要看得到）
        {
            const std::string line = cv::format("aim yaw=%+.2f pitch=%+.2f deg  omega=%+.2f  %s",
                rv::rad2deg(last_aim_.yaw), rv::rad2deg(last_aim_.pitch), tracker_.omega(),
                fire_ ? "fire" : "aim");
            cv::putText(out, line, cv::Point(10, out.rows - 14), cv::FONT_HERSHEY_SIMPLEX,
                        0.7, cv::Scalar(0, 255, 0), 2);
        }
        cv_bridge::CvImage debug(msg->header, sensor_msgs::image_encodings::BGR8, out);
        debug_pub->publish(*debug.toImageMsg());
        if (debug_window_)
        {
            cv::imshow("rune_vision", out);
            cv::waitKey(1);
        }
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
        if (bars_ccw.size() != 4 || !K.ok()) { return false; }

        const float a = 0.0475F;
        std::vector<cv::Point3f> obj{{a, 0, 0}, {0, a, 0}, {-a, 0, 0}, {0, -a, 0}};
        const cv::Mat Kmat = (cv::Mat_<double>(3, 3) << K.fx, 0, K.cx, 0, K.fy, K.cy, 0, 0, 1);

        // 平面 4 点有镜像解：用 IPPE 把两个解都算出来，按重投影误差 + 与上一帧的连续性选
        std::vector<cv::Mat> rvecs, tvecs;
        const int n = cv::solvePnPGeneric(obj, bars_ccw, Kmat, cv::Mat(), rvecs, tvecs,
                                          false, cv::SOLVEPNP_IPPE);
        if (n <= 0)
        {
            cv::Mat rvec, t;
            if (!cv::solvePnP(obj, bars_ccw, Kmat, cv::Mat(), rvec, t, false, cv::SOLVEPNP_ITERATIVE))
            {
                return false;
            }
            rvecs = {rvec};
            tvecs = {t};
        }

        int best = -1;
        double best_reproj = 1e18;
        double best_tz = 0.0;
        for (std::size_t i = 0; i < tvecs.size(); ++i)
        {
            const double z = tvecs[i].at<double>(2);
            if (z <= 0.05) { continue; }
            std::vector<cv::Point2f> proj;
            cv::projectPoints(obj, rvecs[i], tvecs[i], Kmat, cv::Mat(), proj);
            double reproj = 0.0;
            for (std::size_t j = 0; j < proj.size(); ++j) { reproj += cv::norm(proj[j] - bars_ccw[j]); }
            reproj /= static_cast<double>(proj.size());

            // 两个解的重投影误差很接近时，选与上一帧平移更连续的那个
            if (best >= 0 && std::fabs(reproj - best_reproj) < 1.0 && have_prev_pose_)
            {
                const double z_prev = prev_tvec_.at<double>(2);
                if (std::fabs(z - z_prev) < std::fabs(best_tz - z_prev))
                {
                    best = static_cast<int>(i);
                    best_reproj = reproj;
                    best_tz = z;
                }
            }
            else if (reproj < best_reproj)
            {
                best = static_cast<int>(i);
                best_reproj = reproj;
                best_tz = z;
            }
        }
        if (best < 0) { return false; }

        *tvec = cv::Vec3d(tvecs[best].at<double>(0), tvecs[best].at<double>(1),
                          tvecs[best].at<double>(2));
        prev_rvec_ = rvecs[best].clone();
        prev_tvec_ = tvecs[best].clone();
        have_prev_pose_ = true;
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

    // PnP -> 相机系 -> 世界系 -> 角速度拟合 -> 提前量预测 -> 弹道解算 -> 发布云台指令
    void computeAndPublishAim(double stamp_sec)
    {
        const double v = gimbal_.bullet_speed > 1.0 ? gimbal_.bullet_speed : 12.0;

        // 第 1 题：不跟踪待激活靶，云台固定看向轮毂中心，让两种灯效都在画面里
        if (!track_)
        {
            const rv::V3 hub{rv::RuneTracker::kHubX, -0.116, rv::RuneTracker::kHubZ};
            last_aim_ = rv::solveAimIterative(hub, v, gimbal_.yaw, gimbal_.pitch);
            have_aim_ = true;
            robomini_interfaces::msg::VisionToGimbal cmd;
            cmd.mode = 1;
            cmd.yaw = last_aim_.yaw;
            cmd.pitch = last_aim_.pitch;
            gimbal_pub->publish(cmd);
            return;
        }

        const bool pending_seen = (pending_bars.size() == 4);
        bool tracked = false;
        if (pending_seen)
        {
            const rv::V3 cam = rv::cameraPosition(gimbal_.yaw, gimbal_.pitch);
            cv::Vec3d tvec;
            if (solvePnP(pending_bars, K, &tvec))
            {
                const rv::V3 p_world = rv::opticalToWorld({tvec[0], tvec[1], tvec[2]}, cam, gimbal_.q);
                tracker_.add(p_world, stamp_sec);
                tracked = true;
            }
        }
        if (!pending_seen && tracker_.have() && stamp_sec - tracker_.last_time() > 0.5)
        {
            tracker_.reset();
        }

        if (pending_seen)
        {
            last_pending_time_ = stamp_sec;
        }
        // 找不到待激活靶时，把云台转回轮毂中心，让整轮靶都进视野再找
        // 一开始或找不到待激活靶时，都把云台转向轮毂中心，让整轮靶进视野再找
        // （首次启动时云台可能停在低处，最上面的靶会被画面切掉）
        const bool searching = !pending_seen &&
                               (last_pending_time_ < 0.0 || stamp_sec - last_pending_time_ > 0.5);
        if (searching)
        {
            const rv::V3 hub{rv::RuneTracker::kHubX, -0.116, rv::RuneTracker::kHubZ};
            last_aim_ = rv::solveAimIterative(hub, v, gimbal_.yaw, gimbal_.pitch);
            have_aim_ = true;
        }

        const bool locked = tracked && tracker_.ok();
        if (locked)
        {
            // 飞行时间取决于到预测点的距离，所以预测和弹道交替迭代几轮
            rv::V3 p_pred = tracker_.predict(0.0);
            double t_fly = 0.0;
            for (int i = 0; i < 3; ++i)
            {
                const rv::Aim rough = rv::solveAimIterative(p_pred, v, gimbal_.yaw, gimbal_.pitch);
                const rv::V3 muzzle = rv::muzzlePosition(rough.yaw, rough.pitch);
                t_fly = std::hypot(std::hypot(p_pred.x - muzzle.x, p_pred.y - muzzle.y),
                                   p_pred.z - muzzle.z) / v;
                p_pred = tracker_.predict(t_fly + kLatency);
            }
            last_aim_ = rv::solveAimIterative(p_pred, v, gimbal_.yaw, gimbal_.pitch);
            have_aim_ = true;
        }

        robomini_interfaces::msg::VisionToGimbal cmd;
        if (have_aim_)
        {
            cmd.yaw = last_aim_.yaw;
            cmd.pitch = last_aim_.pitch;
            double dyaw = last_aim_.yaw - gimbal_.yaw;
            while (dyaw >  rv::kPi) dyaw -= 2.0 * rv::kPi;
            while (dyaw < -rv::kPi) dyaw += 2.0 * rv::kPi;
            const double dpitch = last_aim_.pitch - gimbal_.pitch;
            const bool aligned = std::fabs(dyaw) < kFireAngle && std::fabs(dpitch) < kFireAngle;
            // 瞄准收敛了才允许开火：mode=2 = 控制云台且开火
            cmd.mode = (fire_ && locked && aligned) ? 2 : 1;

            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                "omega=%+.2f rad/s  aim=(%.2f, %.2f) deg  err=(%.2f, %.2f) deg  %s",
                tracker_.omega(), rv::rad2deg(last_aim_.yaw), rv::rad2deg(last_aim_.pitch),
                rv::rad2deg(dyaw), rv::rad2deg(dpitch), cmd.mode == 2 ? "FIRE" : "aim");
        }
        else
        {
            cmd.mode = 0;
        }
        gimbal_pub->publish(cmd);
    }

    void onScore(const robomini_interfaces::msg::ScoreBoard::SharedPtr msg)
    {
        bool changed = false;
        for (int i = 0; i < 4; ++i)
        {
            if (msg->mode_hits[i] != last_hits_[i]) { changed = true; }
        }
        if (!changed) { return; }
        for (int i = 0; i < 4; ++i) { last_hits_[i] = msg->mode_hits[i]; }
        RCLCPP_INFO(get_logger(), "命中计数: fixed=%d random_fixed=%d small=%d big=%d  total=%d",
                    msg->mode_hits[0], msg->mode_hits[1], msg->mode_hits[2], msg->mode_hits[3],
                    msg->total);
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RuneVision>());
    rclcpp::shutdown();
    return 0;
}
