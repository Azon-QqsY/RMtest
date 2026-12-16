# RMtest：机甲杯中期考核（算法方向）

2027 年机甲杯机器人对抗赛 · 中期考核 · 算法方向的 ROS 2 工程，跑在社团的 `robomini_sim` 仿真上。

| 包 | 对应题目 | 说明 |
| --- | --- | --- |
| `src/camera_viewer` | 第 2 题「调用相机并实时显示」 | 订阅 `/camera/image_raw`，`cv_bridge` 转 `cv::Mat`，窗口显示；也可无头存图 |
| `src/rune_vision` | 第 1、3、4 题 | 识别待激活/已激活靶、解算位姿与弹道，逐阶段击打能量机关 |

## 仓库结构

```
RMtest/
├── src/camera_viewer/      # 第 2 题：调相机 + 实时显示
├── src/rune_vision/        # 第 1、3、4 题：识别 + 位姿 + 弹道 + 击打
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

**一键跑第 3/4 题（推荐）**

```bash
./scripts/start_task4.sh               # 起仿真 + 相机窗口 + rune_vision
./scripts/start_task4.sh --no-camera   # 不开相机窗口，纯看日志
./scripts/start_task4.sh --no-sim      # 复用已在跑的仿真
```

脚本会检查是否需要重新编译、按需起无头仿真、等 `/camera/image_raw` 就绪，再跑 `rune_vision`；
按 `Ctrl+C` 退出时把这次起的仿真和相机窗口一起收掉。桌面快捷方式「机甲杯 第4题 击打」跑的就是它
（`~/桌面/机甲杯-第4题击打.desktop`）。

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

**题 1–4 的切换菜单**

```bash
python3 scripts/test_menu.py
```

四个按钮对应四道题：题 1 灯效识别（`track:=false fire:=false`，云台看轮毂中心，画出 PENDING/ACTIVE）、
题 2 相机显示（`camera_viewer`）、题 3 位姿+转角（`fire:=false`，画面叠加 aim 角）、题 4 逐阶段击打。
仿真只起一次，相机窗口常驻；切换题目只替换算法节点（rune_vision），相机窗口不会关。
桌面的「RMtest 检测」快捷方式跑的就是它。

`rune_vision` 的三个参数：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `track` | `true` | `false` = 不跟踪，云台固定看向轮毂中心（题 1） |
| `fire` | `true` | `false` = 只瞄准不开火（题 3） |
| `debug_window` | `false` | `true` = 弹出标注画面窗口 |

**第 3、4 题：识别 + 位姿 + 转角 + 逐阶段击打**

```bash
source /opt/ros/jazzy/setup.bash
source robomini_sim/ros2_ws/install/setup.bash
source install/setup.bash
ros2 run rune_vision rune_vision
```

它会识别蓝色待激活靶（4 条亮灯条），`solvePnP` 解出世界坐标，按弹道算云台目标角；
瞄准收敛后自动开火（`mode=2`），逐阶段打完 fixed → random_fixed → small → big。
调试画面在 `/rune_vision/debug_image`。

第 4 题的实现要点：

- **旋转提前量**：`tracker.cpp` 对连续几帧 PnP 世界坐标做最小二乘，拟合靶心绕轮毂轴的角速度 ω，
  再按「到预测点的距离 / 弹速」迭代出飞行时间，把瞄准点往前推 `ω·t_fly`（小机关 ω≈1.05 rad/s，
  大机关最高约 2 rad/s；不提前一个靶宽就会打空）；
- **开火条件**：待激活靶可见、ω 拟合可信、瞄准误差 < 3.4° 才置 `mode=2`，否则 `mode=1` 只跟随；
- **找不到靶时回中**：0.5 s 没看到 4 灯条就把云台转回轮毂中心，让整轮靶进视野再找；
- **阶段进度**：订阅 `/score`，命中计数变化时打日志（fixed / random_fixed / small / big）。

实测（本机，`control_mode=auto`）：开局约 17 s 内依次完成 fixed、random_fixed、small、big 四个阶段
（每个阶段 5 发，5+5+5+5），日志里能看到 `命中计数: fixed=5 random_fixed=5 small=5 big=5`；之后按
sim 的规则在 small/big 间循环。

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
| 识别不到靶 | 看 `/rune_vision/debug_image`；蓝方阈值找不到时会自动换红方阈值 |

## 文档

完整技术说明（四题实现、实测数据、排错）：[docs/技术文档.md](docs/技术文档.md)

## 协作约定

- 不直接在 `main` 上改：从最新 `main` 切分支，推送后开 PR；
- 提交前先 `git pull`，别 force push；
- 每个人的节点单独一个可执行文件，别改别人已有的源文件。
