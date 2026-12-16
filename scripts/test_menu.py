#!/usr/bin/env python3
"""RMtest 检测菜单：点按钮切换第 1/2/3/4 题。

- 题 1：rune_vision 只识别灯效并标注（云台固定看向轮毂中心，不跟踪、不开火）
- 题 2：camera_viewer 实时相机画面
- 题 3：rune_vision 跟踪待激活靶、算 PnP 位姿与瞄准角（不开火），画面叠加角度
- 题 4：rune_vision 逐阶段击打（瞄准收敛即开火）

仿真只起一次，再点其他题会切掉当前节点、换成对应节点；关窗口时收掉自己起的仿真。
"""

import atexit
import os
import signal
import subprocess
import sys
import time
import tkinter as tk

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROS_SETUP = "/opt/ros/jazzy/setup.bash"
SIM_SETUP = os.path.expanduser("~/robomini_sim/ros2_ws/install/setup.bash")
WS_SETUP = os.path.join(ROOT, "install", "setup.bash")
CAMERA_TOPIC = "/camera/image_raw"

TASKS = {
    1: ("题1 灯效识别", ["ros2", "run", "rune_vision", "rune_vision", "--ros-args",
                       "-p", "track:=false", "-p", "fire:=false", "-p", "debug_window:=true"]),
    2: ("题2 相机显示", ["ros2", "run", "camera_viewer", "camera_viewer"]),
    3: ("题3 位姿+转角", ["ros2", "run", "rune_vision", "rune_vision", "--ros-args",
                       "-p", "fire:=false", "-p", "debug_window:=true"]),
    4: ("题4 逐阶段击打", ["ros2", "run", "rune_vision", "rune_vision", "--ros-args",
                       "-p", "debug_window:=true"]),
}


def load_env():
    script = (
        f"source {ROS_SETUP} >/dev/null 2>&1; "
        f"source {SIM_SETUP} >/dev/null 2>&1; "
        f"source {WS_SETUP} >/dev/null 2>&1; env -0"
    )
    out = subprocess.check_output(["bash", "-c", script])
    env = {}
    for item in out.split(b"\0"):
        if b"=" in item:
            key, value = item.split(b"=", 1)
            env[key.decode()] = value.decode(errors="replace")
    return env


def topic_ready(env, timeout=6):
    """话题在列表里还不够：仿真被杀过以后残留的桥接节点也会挂出这个话题，但没数据。
    所以再 echo 一帧确认真的在出图。"""
    try:
        res = subprocess.run(["ros2", "topic", "list"], env=env,
                             capture_output=True, text=True, timeout=timeout)
        if CAMERA_TOPIC not in res.stdout.split():
            return False
        res = subprocess.run(["ros2", "topic", "echo", CAMERA_TOPIC, "--once", "--field", "width"],
                             env=env, capture_output=True, text=True, timeout=timeout)
        return res.returncode == 0 and res.stdout.strip() != ""
    except Exception:
        return False


class Menu:
    def __init__(self):
        self.env = load_env()
        self.sim_proc = None       # 只有本程序起的仿真才负责收
        self.task_proc = None      # 当前运行的 rune_vision（题 1/3/4）
        self.cam_proc = None       # 常驻相机窗口（题 2），切题不关
        self.task = None

        self.root = tk.Tk()
        self.root.title("RMtest 检测")
        self.root.geometry("420x300")
        self.root.resizable(False, False)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        title = tk.Label(self.root, text="点一道题开始（相机窗口常驻，切换只换算法节点）",
                         font=("Sans", 10))
        title.pack(pady=(10, 6))

        grid = tk.Frame(self.root)
        grid.pack()
        for n in (1, 2, 3, 4):
            btn = tk.Button(grid, text=TASKS[n][0], width=16, height=2,
                            command=lambda k=n: self.launch(k))
            btn.grid(row=(n - 1) // 2, column=(n - 1) % 2, padx=6, pady=6)

        self.status = tk.Label(self.root, text="就绪", fg="#333", wraplength=390)
        self.status.pack(pady=(4, 0))

        self.score = tk.Label(self.root, text="", fg="#0a6", wraplength=390)
        self.score.pack(pady=(2, 0))

        tk.Button(self.root, text="停止", width=10, command=self.stop_task).pack(pady=8)

        atexit.register(self.shutdown)
        self.root.after(1000, self.poll)

    # ---------------- 仿真 ----------------
    def sim_alive(self):
        return self.sim_proc is not None and self.sim_proc.poll() is None

    def start_sim(self):
        log = open("/tmp/robomini_sim.log", "w")
        self.sim_proc = subprocess.Popen(
            ["ros2", "launch", "robomini_sim", "sim.launch.py"],
            env=self.env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        deadline = time.time() + 45
        while time.time() < deadline:
            if topic_ready(self.env, 4):
                return True
            if self.sim_proc.poll() is not None:
                return False
            time.sleep(1)
        return False

    # ---------------- 任务 ----------------
    def stop_task(self):
        p = self.task_proc
        if p is not None and p.poll() is None:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
        self.task_proc = None
        self.task = None
        try:
            self.status.config(text="已停止（相机和仿真保留）")
        except tk.TclError:
            pass

    def ensure_camera(self):
        """相机窗口常驻：没有就起一个，已经开着就不动。"""
        if self.cam_proc is not None and self.cam_proc.poll() is None:
            return
        log = open("/tmp/camera_viewer.log", "w")
        self.cam_proc = subprocess.Popen(
            ["ros2", "run", "camera_viewer", "camera_viewer"],
            env=self.env, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)

    def stop_fire(self):
        # 切走之前把开火模式清掉，避免云台停在上一次的目标上
        try:
            subprocess.run(
                ["ros2", "topic", "pub", "--once", "/vision_to_gimbal",
                 "robomini_interfaces/msg/VisionToGimbal",
                 "{mode: 0, yaw: 0.0, yaw_vel: 0.0, yaw_acc: 0.0, "
                 "pitch: 0.0, pitch_vel: 0.0, pitch_acc: 0.0}"],
                env=self.env, capture_output=True, timeout=5)
        except Exception:
            pass

    def launch(self, n):
        # 只替换算法节点（rune_vision），永远不动相机窗口
        prev = self.task
        self.stop_task()
        if prev in (1, 3, 4):
            self.stop_fire()

        if not (self.sim_alive() or topic_ready(self.env)):
            self.status.config(text="启动仿真（最多 45 秒）…")
            self.root.update_idletasks()
            if not self.start_sim():
                self.status.config(text="仿真没起来，看 /tmp/robomini_sim.log")
                return

        self.ensure_camera()

        if n == 2:
            self.status.config(text=f"正在运行：{TASKS[2][0]}")
            self.score.config(text="")
            return

        log = open(f"/tmp/rmtest_task{n}.log", "w")
        self.task_proc = subprocess.Popen(
            TASKS[n][1], env=self.env, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        self.task = n
        self.status.config(text=f"正在运行：{TASKS[n][0]}")
        self.score.config(text="")

    # ---------------- 轮询 ----------------
    def poll(self):
        try:
            if self.task is not None:
                try:
                    with open(f"/tmp/rmtest_task{self.task}.log") as f:
                        lines = [l for l in f if "命中计数" in l]
                    if lines:
                        self.score.config(text=lines[-1].strip().split("] ")[-1])
                    if self.task_proc is not None and self.task_proc.poll() is not None:
                        self.status.config(text=f"任务已退出，看 /tmp/rmtest_task{self.task}.log")
                        self.task = None
                except OSError:
                    pass
            self.root.after(1000, self.poll)
        except tk.TclError:
            # 窗口已经关掉，轮询直接停
            pass

    # ---------------- 退出 ----------------
    def shutdown(self):
        self.stop_task()
        if self.cam_proc is not None and self.cam_proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.cam_proc.pid), signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                self.cam_proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(self.cam_proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
        self.cam_proc = None
        if self.sim_alive():
            try:
                os.killpg(os.getpgid(self.sim_proc.pid), signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                self.sim_proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(self.sim_proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
        self.sim_proc = None

    def on_close(self):
        self.shutdown()
        self.root.destroy()


if __name__ == "__main__":
    Menu().root.mainloop()
