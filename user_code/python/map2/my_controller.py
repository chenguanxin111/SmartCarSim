"""Map 2 Python user controller template for SmartCarSim (zero opencv-python dependency)."""

from __future__ import annotations

import json
from pathlib import Path

from mini_ros import ControllerBase, Image, NodeHandle, Odometry, StringMsg, Twist


class MyController(ControllerBase):
    name = "MyController_map2"

    def init(self, nh: NodeHandle) -> None:
        self._load_params()
        self.cmd_pub = nh.advertise("/cmd_vel", 8)
        self.voice_pub = nh.advertise("/voice/announce", 4)
        self.debug_pub = nh.advertise("/debug/image", 2)  # 可选：回传调试图像到仿真右下小窗

        nh.subscribe("/camera/image_raw", self.on_image, 2)
        nh.subscribe("/odom", self.on_odom, 4)
        self.reset()

    def _load_params(self) -> None:
        self.example_speed = 0.10
        params_path = Path(__file__).resolve().parent / "params.json"
        if params_path.is_file():
            try:
                cfg = json.loads(params_path.read_text(encoding="utf-8"))
                self.example_speed = float(cfg.get("example_speed", self.example_speed))
                print(f"[MyController_map2.py] Loaded params: {params_path}")
            except Exception as exc:
                print(f"[MyController_map2.py] Failed to parse params.json: {exc}")

    def reset(self) -> None:
        """仿真端连接或按 [R] 重置时会自动调用本方法；请在此复位用户自定义状态与缓存。"""
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.odom_vx = 0.0
        self.odom_wz = 0.0
        self.frame_count = 0
        self._state_text = "READY"

    def on_odom(self, msg: Odometry) -> None:
        self.odom_x = msg.pose.x
        self.odom_y = msg.pose.y
        self.odom_yaw = msg.pose.yaw
        self.odom_vx = msg.twist.linear_x
        self.odom_wz = msg.twist.angular_z

    def on_image(self, msg: Image) -> None:
        if msg.data is None or msg.width == 0 or msg.height == 0:
            return

        self.frame_count += 1
        cmd = Twist(linear_x=self.example_speed, angular_z=0.0)
        self.cmd_pub.publish(cmd)
        self._state_text = "MAP2_TEMPLATE"

    def get_state_text(self) -> str:
        return self._state_text
