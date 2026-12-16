# RMtest：机甲杯中期考核（算法方向）

2027 年机甲杯机器人对抗赛 · 中期考核 · 算法方向的 ROS 2 工程，跑在社团的 `robomini_sim` 仿真上。

| 包 | 对应题目 | 说明 |
| --- | --- | --- |
| `src/camera_viewer` | 第 2 题「调用相机并实时显示」 | 订阅 `/camera/image_raw`，`cv_bridge` 转 `cv::Mat`，窗口显示；也可无头存图 |
| `src/rune_vision` | 第 1、3 题 | 识别待激活/已激活靶、解算位姿与弹道，向 `/vision_to_gimbal` 发云台目标 |

## 仓库结构

```
RMtest/
├── src/camera_viewer/      # 第 2 题：调相机 + 实时显示
├── src/rune_vision/        # 第 1、3 题：识别 + 位姿 + 弹道
├── robomini_sim/           # 仿真源码副本（COLCON_IGNORE，不参与 colcon 构建）
└── README.md
```

> 仓库根目录即 colcon 工作空间，构建产物落在根下 `build/`、`install/`、`log/`（已 gitignore）。

## 环境依赖

| 依赖 | 版本 / 说明 |
| --- | --- |
| Ubuntu | 24.04 |
| ROS 2 | Jazzy（`/opt/ros/jazzy`） |
| Gazebo | Harmonic（gz-sim 8） |
| ROS 包 | `ros-jazzy-cv-bridge`、`ros-jazzy-image-transport` |
| 其他 | `libopencv-dev`、`cmake ≥ 3.16`、`g++` |

```bash
sudo apt install ros-jazzy-cv-bridge ros-jazzy-image-transport libopencv-dev
```

仿真用社团的 `robomini_sim`（上游 `github.com/tianze-dev/robomini_sim`）。本仓库里那份
`robomini_sim/` 是源码副本，带 `COLCON_IGNORE` 不参与构建，**用之前要先单独编一次**：

```bash
cd robomini_sim
bash scripts/build.sh
source ros2_ws/install/setup.bash
```

`rune_vision` 依赖仿真工作空间里的 `robomini_interfaces`，编译前记得先 source 它。

## 构建

```bash
source /opt/ros/jazzy/setup.bash
source robomini_sim/ros2_ws/install/setup.bash     # 提供 robomini_interfaces
colcon build
source install/setup.bash
```

## 运行

**先起仿真**（相机与云台接口都在仿真侧）：

```bash
source /opt/ros/jazzy/setup.bash
source robomini_sim/ros2_ws/install/setup.bash
ros2 launch robomini_sim sim.launch.py
```

**第 2 题：看相机画面**

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run camera_viewer camera_viewer
```

窗口标题 `camera_viewer`，画面左上角叠加了分辨率与帧率；按 `q` 退出。
需要无头存图时（比如纯 SSH）：

```bash
ros2 run camera_viewer camera_viewer --ros-args -p use_gui:=false -p save_dir:=/tmp/frames -p save_period:=2.0
```

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `use_gui` | `true` | 是否开窗口 |
| `save_dir` | 空 | 存图目录，空表示不存 |
| `save_period` | `2.0` | 每隔多少秒存一张 PNG |

也可以走 launch（带 `use_sim_time`）：

```bash
ros2 launch camera_viewer camera_viewer.launch.py
```

**第 3 题：识别 + 位姿 + 转角**

```bash
source /opt/ros/jazzy/setup.bash
source robomini_sim/ros2_ws/install/setup.bash
source install/setup.bash
ros2 run rune_vision rune_vision
```

它会识别蓝色待激活靶（4 条亮灯条），`solvePnP` 解出世界坐标，按弹道算云台目标角并发布 `/vision_to_gimbal`
（`mode=1`：只瞄准、不开火），调试画面在 `/rune_vision/debug_image`。

> 若 `ros2 run` 报 `No executable found`，说明该版本的 `src/rune_vision/CMakeLists.txt` 还没加
> `install(TARGETS rune_vision DESTINATION lib/${PROJECT_NAME})`（`launch` 同理要
> `install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})`）。

## 排错（按顺序查）

| 现象 | 先查什么 |
| --- | --- |
| 窗口不出现 | 有没有图形会话（`echo $DISPLAY`）；纯 SSH 里跑不出窗口 |
| 窗口在、一直没画面 | 仿真起了吗：`ros2 topic hz /camera/image_raw` |
| 话题有数、回调不进 | 话题名 / 类型 / QoS 有一项对不上（`ros2 topic info -v`） |
| `Package not found` | 新终端没 `source install/setup.bash` |
| `No executable found` | 该包的 `install(TARGETS …)` 没写 |
| 改了代码没生效 | 没重新 `colcon build` |
| `rune_vision` 编不过 | 没 source 仿真的 `robomini_interfaces` |
| 识别不到靶 | 只看蓝方灯效（HSV `H 95–119`）；`side:=red` 需另调阈值 |

## 协作约定

- 不直接在 `main` 上改：从最新 `main` 切分支，推送后开 PR；
- 提交前先 `git pull`，别 force push；
- 每个人的节点单独一个可执行文件，别改别人已有的源文件。
