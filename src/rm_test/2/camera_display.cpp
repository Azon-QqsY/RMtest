// camera_display.cpp
//
// 2027 机甲杯中期考核 · 算法方向 · 第 2 题（10 分）
// 「调用相机并实时显示相机画面」
//
// 这条链路对应课件 0001 的五次交接：
//   段 1  仿真相机拍下一帧          —— 由 robomini_sim 提供（Gazebo 里的 camera 传感器）
//   段 2  桥接到 ROS 2 话题         —— 由 robomini_sim 提供（ros_gz_bridge，/camera/image_raw）
//   段 3  本节点接上话题            —— create_subscription + 回调 + spin
//   段 4  消息换成 cv::Mat          —— cv_bridge::toCvShare(msg, "bgr8")
//   段 5  矩阵画进窗口              —— cv::imshow + cv::waitKey
//
// 运行：
//   source /opt/ros/jazzy/setup.bash
//   source ~/robomini_sim/ros2_ws/install/setup.bash     # 起仿真那一侧
//   ros2 launch robomini_sim sim.launch.py
//   source ~/rm_test/install/setup.bash                  # 起本节点这一侧
//   ros2 run rm_test camera_display_node
//
// 参数：
//   -p image_topic:=/camera/image_raw   订阅的话题名
//   -p window_name:=robomini camera     OpenCV 窗口名
//   -p max_frames:=0                    收满 N 帧后自动退出（0 = 一直跑，调试/自检用）
//   -p save_frame_path:=/tmp/frame.png  把第一帧存成图片（无 GUI 时的取证用，留空不存）
//   -p record_path:=/tmp/demo.mp4       同时把显示的帧录成 mp4（留空不录）
//   -p record_fps:=30                   录制帧率，按实测出帧率设置才接近实时

#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

class CameraDisplayNode : public rclcpp::Node
{
public:
  CameraDisplayNode() : Node("camera_display_node")
  {
    image_topic_ = this->declare_parameter<std::string>("image_topic", "/camera/image_raw");
    window_name_ = this->declare_parameter<std::string>("window_name", "robomini camera");
    max_frames_ = this->declare_parameter<int>("max_frames", 0);
    save_frame_path_ = this->declare_parameter<std::string>("save_frame_path", "");
    record_path_ = this->declare_parameter<std::string>("record_path", "");
    // 录制帧率：默认 30，接近仿真相机在本机的实测出帧率；按实测值调才能让视频接近实时
    record_fps_ = this->declare_parameter<double>("record_fps", 30.0);

    // 段 3：接上话题。
    // QoS 用传感器数据档（best effort）+ 只留最后一帧：相机以几十 Hz 不停发，
    // 处理慢的时候丢旧帧，而不是把 2.7 MB 一帧的数据越积越多、画面越来越滞后。
    const rclcpp::QoS qos = rclcpp::SensorDataQoS().keep_last(1);
    subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
      image_topic_, qos,
      std::bind(&CameraDisplayNode::on_image, this, std::placeholders::_1));

    // 段 5 的前置：窗口要在收帧之前建好，否则第一帧会被丢在窗口创建之前。
    cv::namedWindow(window_name_, cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);
    cv::resizeWindow(window_name_, 1280, 720);

    // 看门狗：5 秒还没收到第一帧，就把最可能的四件事按顺序提示一遍。
    // 这条链路的典型故障不是报错，而是「话题在、回调不进」——静默等待最难查。
    watchdog_ = this->create_wall_timer(std::chrono::seconds(5), [this]() {
      if (received_any_ || watchdog_fired_) {
        return;
      }
      watchdog_fired_ = true;
      RCLCPP_WARN(
        get_logger(),
        "5 秒内一帧都没收到，按顺序查：1) 仿真起了吗（ros2 launch robomini_sim sim.launch.py）；"
        "2) 话题对吗（ros2 topic list | grep camera；ros2 topic hz /camera/image_raw）；"
        "3) 本终端 source 工作空间了吗；4) 有图形会话吗（DISPLAY=%s）。",
        std::getenv("DISPLAY") ? std::getenv("DISPLAY") : "(未设置)");
    });

    last_stats_time_ = std::chrono::steady_clock::now();
    RCLCPP_INFO(
      get_logger(), "订阅 %s，窗口「%s」已打开；按 q 或 Esc 退出。",
      image_topic_.c_str(), window_name_.c_str());
    if (max_frames_ > 0) {
      RCLCPP_INFO(get_logger(), "自检模式：收满 %d 帧后自动退出。", max_frames_);
    }
    if (!record_path_.empty()) {
      RCLCPP_INFO(get_logger(), "同时录制到 %s（内容与窗口一致）", record_path_.c_str());
    }
  }

public:
  void close_writer()
  {
    if (writer_.isOpened()) {
      writer_.release();
    }
  }

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    // 第一帧把元信息打出来：宽高、编码、行步长。
    // 这三个数不对，后面看到的画面就不可能对——先证明「收对了」，再谈显示。
    if (!meta_logged_) {
      meta_logged_ = true;
      RCLCPP_INFO(
        get_logger(),
        "首帧：%ux%u  encoding=%s  step=%u  (ROS 2 侧) → 转换为 bgr8",
        msg->width, msg->height, msg->encoding.c_str(), msg->step);
    }

    // 段 4：sensor_msgs/Image → cv::Mat。
    // 仿真侧发布的编码是 rgb8（Gazebo 的 R8G8B8），这里声明要 bgr8，
    // cv_bridge 会顺手做一次 rgb→bgr 的颜色通道对调；不声明就等于把红蓝画反。
    cv::Mat frame;
    try {
      frame = cv_bridge::toCvShare(msg, "bgr8")->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *this->get_clock(), 2000, "cv_bridge 转换失败：%s", e.what());
      return;
    }
    if (frame.empty()) {
      return;
    }

    received_any_ = true;
    ++frame_count_;

    // 段 5：画进窗口。
    // 注意这里没有 cv::waitKey 之外的阻塞调用：整条链路每来一帧就重画一次，
    // 窗口才是「实时」的；只 imshow 一次或不刷新，看到的就是一张静止的旧图。
    cv::imshow(window_name_, frame);

    // waitKey(1) 有两个作用：让 HighGUI 处理窗口事件并重绘，同时把按键取出来。
    // 少了这一句，窗口会白屏/不刷新——这是这道题最常见的失败点。
    const int key = cv::waitKey(1);
    if (key == 'q' || key == 27) {
      RCLCPP_INFO(get_logger(), "收到退出键，关闭窗口。");
      rclcpp::shutdown();
      return;
    }

    if (!save_frame_path_.empty() && !frame_saved_) {
      frame_saved_ = true;
      if (cv::imwrite(save_frame_path_, frame)) {
        RCLCPP_INFO(get_logger(), "首帧已存到 %s", save_frame_path_.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "首帧保存失败：%s", save_frame_path_.c_str());
      }
    }

    write_video(frame);

    // 每秒统计一次实际显示帧率，写进窗口标题与终端日志。
    report_stats();

    if (max_frames_ > 0 && frame_count_ >= max_frames_) {
      RCLCPP_INFO(get_logger(), "自检模式：已显示 %ld 帧，退出。", frame_count_);
      rclcpp::shutdown();
    }
  }

  // 可选：把窗口里显示的同一帧写进 mp4，方便直接交「展示视频」。
  // 交考核时仍建议额外录一段带窗口的屏幕录像——评审看的是「屏幕上真的在动」。
  void write_video(const cv::Mat & frame)
  {
    if (record_path_.empty()) {
      return;
    }
    if (!writer_.isOpened()) {
      writer_.open(
        record_path_, cv::VideoWriter::fourcc('m', 'p', '4', 'v'), record_fps_,
        cv::Size(frame.cols, frame.rows));
      if (!writer_.isOpened()) {
        RCLCPP_ERROR(get_logger(), "无法打开录制文件 %s，后续不再录制。", record_path_.c_str());
        record_path_.clear();
        return;
      }
    }
    writer_.write(frame);
  }

  void report_stats()
  {
    const auto now_tp = std::chrono::steady_clock::now();
    const double elapsed =
      std::chrono::duration<double>(now_tp - last_stats_time_).count();
    if (elapsed < 1.0) {
      return;
    }
    const long frames_in_window = frame_count_ - last_frame_count_;
    const double fps = static_cast<double>(frames_in_window) / elapsed;

    cv::setWindowTitle(
      window_name_,
      "robomini camera — " + std::to_string(static_cast<int>(fps)) + " fps");
    RCLCPP_INFO(
      get_logger(), "显示中：%.1f fps（本秒 %ld 帧，累计 %ld 帧）",
      fps, frames_in_window, frame_count_);

    last_stats_time_ = now_tp;
    last_frame_count_ = frame_count_;
  }

  std::string image_topic_;
  std::string window_name_;
  std::string save_frame_path_;
  std::string record_path_;
  double record_fps_ = 30.0;
  int max_frames_ = 0;

  long frame_count_ = 0;
  long last_frame_count_ = 0;
  bool meta_logged_ = false;
  bool frame_saved_ = false;
  bool received_any_ = false;
  bool watchdog_fired_ = false;
  std::chrono::steady_clock::time_point last_stats_time_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  cv::VideoWriter writer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<CameraDisplayNode>();
    rclcpp::spin(node);
    node->close_writer();
  }
  // 窗口是操作系统资源，节点退出时主动收掉，免得留下一个空窗口。
  cv::destroyAllWindows();
  rclcpp::shutdown();
  return 0;
}
