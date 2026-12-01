# RMtest：机甲杯中期考核（算法方向）

2027 年机甲杯机器人对抗赛 · 中期考核 · 算法方向的 ROS 2 工程。
当前完成：**第 2 题「调用相机并实时显示相机画面」（10 分）**，跑在社团的 `robomini_sim` 仿真上。

![实时画面](src/rm_test/2/docs/task2-screenshot.png)

## 仓库结构

```
RMtest/
├── src/rm_test/                 # ROS 2 包（ament_cmake）
│   ├── 2/                       # 第 2 题的全部产出
│   │   ├── camera_display.cpp   #   订阅相机 + cv_bridge + 实时显示
│   │   ├── docs/                #   技术文档、首帧、窗口截图、演示视频、运行日志
│   │   └── scripts/             #   start_task2.sh（起仿真 → 等话题 → 开窗口）
│   ├── image_node.cpp           # 环境检查节点（发一张合成图，不碰相机）
│   ├── CMakeLists.txt
│   └── package.xml
├── README.md
└── robomini_sim/                # 仿真源码副本，带 COLCON_IGNORE，不参与 colcon 构建
```

> 仓库根目录就是 colcon 工作空间，构建产物落在根下的 `build/`、`install/`、`log/`（已 gitignore）。

## 环境依赖

| 依赖 | 版本 / 说明 |
| --- | --- |
| Ubuntu | 24.04 |
| ROS 2 | Jazzy（`/opt/ros/jazzy`） |
| Gazebo | Harmonic（gz-sim 8） |
| ROS 包 | `ros-jazzy-cv-bridge`、`ros-jazzy-image-transport` |
| 其他 | `libopencv-dev`、`cmake ≥ 3.8`、`g++` |

```bash
sudo apt install ros-jazzy-cv-bridge ros-jazzy-image-transport libopencv-dev
```

仿真用社团的 `robomini_sim`（上游 `github.com/tianze-dev/robomini_sim`）。本仓库里那份
`robomini_sim/` 只是源码副本，带 `COLCON_IGNORE` 不参与构建——**用之前要先单独编一次**：

```bash
cd robomini_sim
bash scripts/build.sh              # 编 Gazebo 系统插件 + ROS 2 工作区
source ros2_ws/install/setup.bash
```

## 构建

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash        # 新开终端也要 source 这一次
```

## 运行

**最快：一条命令**（自动按需重编、起仿真、等话题、开窗口；按 `q` / `Esc` 退出时把仿真一起收掉）

```bash
./src/rm_test/2/scripts/start_task2.sh
```

带参数照常传：

```bash
./src/rm_test/2/scripts/start_task2.sh --ros-args -p record_path:=/tmp/demo.mp4
```

**手动：两个终端**

```bash
# 终端 A：仿真（相机话题由它发布）
source /opt/ros/jazzy/setup.bash
source robomini_sim/ros2_ws/install/setup.bash
ros2 launch robomini_sim sim.launch.py

# 终端 B：显示
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run rm_test camera_display_node
```

必须先起仿真：`/camera/image_raw` 是仿真侧发布的话题，仿真不起，这个节点只会一直等
（5 秒后会打印一条按顺序的排查提示）。

## 节点参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `image_topic` | `/camera/image_raw` | 订阅的图像话题 |
| `window_name` | `robomini camera` | OpenCV 窗口名 |
| `max_frames` | `0` | 收满 N 帧后自动退出，`0` 表示一直跑（自检用） |
| `save_frame_path` | 空 | 把第一帧存成图片 |
| `record_path` | 空 | 把显示的帧同时录成 mp4 |
| `record_fps` | `30.0` | 录制帧率，按实测出帧率设置才接近实时 |

## 预期输出

```
[INFO] [camera_display_node]: 订阅 /camera/image_raw，窗口「robomini camera」已打开；按 q 或 Esc 退出。
[INFO] [camera_display_node]: 首帧：1280x720  encoding=rgb8  step=3840  (ROS 2 侧) → 转换为 bgr8
[INFO] [camera_display_node]: 显示中：30.1 fps（本秒 31 帧，累计 31 帧）
```

## 排错（按顺序查）

| 现象 | 先查什么 |
| --- | --- |
| 窗口不出现 | 有没有图形会话（`echo $DISPLAY`）；纯 SSH 里跑不出窗口 |
| 窗口白屏 / 不刷新 | 少了 `cv::waitKey(1)` |
| 窗口在、一直没画面 | 仿真起了吗：`ros2 topic hz /camera/image_raw` |
| 话题有数、回调不进 | 话题名 / 类型 / QoS 有一项对不上（`ros2 topic info -v`） |
| `Package not found` | 新终端没 `source install/setup.bash` |
| 改了代码没生效 | 没重新 `colcon build`（脚本会按源码新旧自动重编） |
| 颜色红蓝对调 | 转换时声明的编码与实际（`rgb8`）不符 |

## 文档与素材

- [docs/任务2-技术说明.md](src/rm_test/2/docs/任务2-技术说明.md)：链路五段、QoS 与编码决策、实测数据、排错表
- [docs/task2-first-frame.png](src/rm_test/2/docs/task2-first-frame.png)：节点实际收到的第一帧（1280×720）
- [docs/task2-demo.mp4](src/rm_test/2/docs/task2-demo.mp4)：300 帧 / 10 秒演示视频
- [docs/task2-run-log.txt](src/rm_test/2/docs/task2-run-log.txt)：一次完整运行的终端输出

## 协作约定

- 不直接在 `main` 上改：从最新 `main` 切分支（如 `feat/task2-camera-display`），推送后开 PR；
- 每个人的节点单独一个可执行文件，别改别人已有的源文件；
- 提交前先 `git pull`，别 force push。
