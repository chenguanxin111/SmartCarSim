"""Lightweight cross-platform Mini-ROS TCP client SDK for SmartCarSim (zero ROS/cv2 dependency)."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import signal
import socket
import struct
import threading
import time
from typing import Any, Callable, Dict, Optional, Type

try:
    import numpy as np  # type: ignore
except ImportError:
    np = None  # Graceful fallback to raw bytes when NumPy is absent

FRAME_MAGIC = 0x53435331
HEADER_STRUCT = struct.Struct("<IHHII")

MSG_CAMERA_IMAGE = 1
MSG_ODOM = 2
MSG_SIM_RESET = 3
MSG_CMD_VEL = 4
MSG_VOICE_ANNOUNCE = 5
MSG_DEBUG_IMAGE = 6
MSG_CLIENT_HELLO = 7
MSG_CLIENT_TELEMETRY = 8


@dataclass
class Header:
    seq: int = 0
    stamp: float = 0.0
    frame_id: str = ""


@dataclass
class Twist:
    linear_x: float = 0.0
    linear_y: float = 0.0
    angular_z: float = 0.0


@dataclass
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


@dataclass
class Odometry:
    header: Header = field(default_factory=Header)
    pose: Pose2D = field(default_factory=Pose2D)
    twist: Twist = field(default_factory=Twist)


@dataclass
class Image:
    header: Header = field(default_factory=Header)
    width: int = 0
    height: int = 0
    encoding: str = "bgr8"
    data: Any = None  # np.ndarray (H, W, 3) uint8 if numpy installed, else bytes


@dataclass
class StringMsg:
    data: str = ""


def _pack_string(s: str) -> bytes:
    b = s.encode("utf-8")
    return struct.pack("<I", len(b)) + b


def _unpack_bytes_field(buf: memoryview, offset: int) -> tuple[bytes, int]:
    (length,) = struct.unpack_from("<I", buf, offset)
    offset += 4
    if offset + length > len(buf):
        raise ValueError("Truncated payload field")
    return bytes(buf[offset:offset + length]), offset + length


def _decode_camera_image(payload: bytes) -> Image:
    mv = memoryview(payload)
    seq, stamp, width, height = struct.unpack_from("<IdII", mv, 0)
    enc_bytes, off = _unpack_bytes_field(mv, 20)
    raw_bytes, _ = _unpack_bytes_field(mv, off)
    encoding = enc_bytes.decode("utf-8", errors="replace")
    if np is not None:
        arr = np.frombuffer(raw_bytes, dtype=np.uint8).reshape((height, width, 3)).copy()
        img_data: Any = arr
    else:
        img_data = raw_bytes
    return Image(
        header=Header(seq=seq, stamp=stamp, frame_id="camera_frame"),
        width=width,
        height=height,
        encoding=encoding,
        data=img_data,
    )


def _decode_odom(payload: bytes) -> Odometry:
    seq, stamp, x, y, yaw, vx, vy, wz = struct.unpack("<Iddddddd", payload)
    return Odometry(
        header=Header(seq=seq, stamp=stamp, frame_id="odom"),
        pose=Pose2D(x=x, y=y, yaw=yaw),
        twist=Twist(linear_x=vx, linear_y=vy, angular_z=wz),
    )


def _decode_sim_reset(payload: bytes) -> tuple[int, int, int]:
    return struct.unpack("<III", payload)


def _encode_cmd_vel(msg: Twist) -> bytes:
    return struct.pack("<ddd", float(msg.linear_x), float(msg.linear_y), float(msg.angular_z))


def _encode_voice(msg: StringMsg | str) -> bytes:
    text = msg.data if isinstance(msg, StringMsg) else str(msg)
    return _pack_string(text)


def _encode_debug_image(msg: Any) -> bytes:
    if isinstance(msg, Image):
        width, height, encoding, data = msg.width, msg.height, msg.encoding or "bgr8", msg.data
    else:
        # Assume numpy ndarray (H, W, 3) uint8
        arr = msg
        if np is not None and isinstance(arr, np.ndarray):
            if arr.ndim != 3 or arr.shape[2] != 3:
                raise ValueError("Debug image ndarray must have shape (H, W, 3) BGR uint8")
            height, width = int(arr.shape[0]), int(arr.shape[1])
            encoding = "bgr8"
            data = np.ascontiguousarray(arr, dtype=np.uint8).tobytes()
        else:
            raise TypeError("Unsupported debug image type")

    if np is not None and isinstance(data, np.ndarray):
        raw = np.ascontiguousarray(data, dtype=np.uint8).tobytes()
    else:
        raw = bytes(data)

    return struct.pack("<II", width, height) + _pack_string(encoding) + struct.pack("<I", len(raw)) + raw


class Publisher:
    def __init__(self, send_fn: Callable[[int, bytes], None], topic: str) -> None:
        self._send_fn = send_fn
        self._topic = topic

    def publish(self, msg: Any) -> None:
        if self._topic == "/cmd_vel":
            self._send_fn(MSG_CMD_VEL, _encode_cmd_vel(msg))
        elif self._topic == "/voice/announce":
            self._send_fn(MSG_VOICE_ANNOUNCE, _encode_voice(msg))
        elif self._topic == "/debug/image":
            self._send_fn(MSG_DEBUG_IMAGE, _encode_debug_image(msg))
        else:
            raise ValueError(f"Unsupported publish topic: {self._topic}")


class NodeHandle:
    def __init__(self, send_fn: Callable[[int, bytes], None]) -> None:
        self._send_fn = send_fn
        self._subs: Dict[str, list[Callable[[Any], None]]] = {}

    def advertise(self, topic: str, _queue_size: int = 4) -> Publisher:
        return Publisher(self._send_fn, topic)

    def subscribe(self, topic: str, cb: Callable[[Any], None], _queue_size: int = 4) -> None:
        self._subs.setdefault(topic, []).append(cb)

    def _dispatch(self, topic: str, msg: Any) -> None:
        for cb in self._subs.get(topic, []):
            cb(msg)


class ControllerBase:
    name: str = "MyController"

    def init(self, nh: NodeHandle) -> None:
        raise NotImplementedError

    def reset(self) -> None:
        pass

    def get_state_text(self) -> str:
        return "RUNNING"


class _TcpClient:
    def __init__(self, host: str, port: int, name: str, lang: str = "Python") -> None:
        self.host = host
        self.port = port
        self.name = name
        self.lang = lang

        self._running = False
        self._connected = False
        self._sock: Optional[socket.socket] = None
        self._send_lock = threading.Lock()
        self._in_cond = threading.Condition()
        self._resets: deque[tuple[int, int, int]] = deque()
        self._latest_odom: Optional[Odometry] = None
        self._latest_img: Optional[Image] = None
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._running = True
        self._thread = threading.Thread(target=self._io_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        with self._in_cond:
            self._in_cond.notify_all()
        self._close_sock()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def is_connected(self) -> bool:
        return self._connected

    def wait_event(self, timeout_s: float = 0.03) -> None:
        with self._in_cond:
            if not self._resets and self._latest_odom is None and self._latest_img is None:
                self._in_cond.wait(timeout=timeout_s)

    def pop_reset(self) -> Optional[tuple[int, int, int]]:
        with self._in_cond:
            if self._resets:
                return self._resets.popleft()
            return None

    def pop_latest_odom(self) -> Optional[Odometry]:
        with self._in_cond:
            m = self._latest_odom
            self._latest_odom = None
            return m

    def pop_latest_image(self) -> Optional[Image]:
        with self._in_cond:
            m = self._latest_img
            self._latest_img = None
            return m

    def send_packet(self, msg_type: int, payload: bytes) -> bool:
        hdr = HEADER_STRUCT.pack(FRAME_MAGIC, msg_type, 0, len(payload), 0)
        with self._send_lock:
            if self._sock is None or not self._connected:
                return False
            try:
                self._sock.sendall(hdr + payload)
                return True
            except OSError:
                self._close_sock()
                return False

    def _close_sock(self) -> None:
        s = self._sock
        self._sock = None
        self._connected = False
        if s is not None:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                s.close()
            except OSError:
                pass

    def _recv_exact(self, sock: socket.socket, n: int) -> Optional[bytes]:
        buf = bytearray()
        while len(buf) < n and self._running:
            try:
                chunk = sock.recv(n - len(buf))
                if not chunk:
                    return None
                buf.extend(chunk)
            except socket.timeout:
                continue
            except OSError:
                return None
        return bytes(buf) if len(buf) == n else None

    def _io_loop(self) -> None:
        while self._running:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(2.0)
            try:
                s.connect((self.host, self.port))
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                s.settimeout(0.25)
            except OSError:
                s.close()
                time.sleep(0.3)
                continue

            with self._send_lock:
                self._sock = s
                self._connected = True
            print(f"[mini_ros.py] Connected to {self.host}:{self.port}")

            hello = _pack_string(self.name) + _pack_string(self.lang)
            self.send_packet(MSG_CLIENT_HELLO, hello)

            while self._running and self._connected:
                hdr_bytes = self._recv_exact(s, HEADER_STRUCT.size)
                if hdr_bytes is None:
                    break
                magic, msg_type, _flags, payload_size, _res = HEADER_STRUCT.unpack(hdr_bytes)
                if magic != FRAME_MAGIC or payload_size > 16 * 1024 * 1024:
                    break
                payload = self._recv_exact(s, payload_size) if payload_size > 0 else b""
                if payload is None:
                    break

                try:
                    if msg_type == MSG_CAMERA_IMAGE:
                        img = _decode_camera_image(payload)
                        with self._in_cond:
                            self._latest_img = img
                            self._in_cond.notify()
                    elif msg_type == MSG_ODOM:
                        odom = _decode_odom(payload)
                        with self._in_cond:
                            self._latest_odom = odom
                            self._in_cond.notify()
                    elif msg_type == MSG_SIM_RESET:
                        rst = _decode_sim_reset(payload)
                        with self._in_cond:
                            self._latest_img = None
                            self._latest_odom = None
                            self._resets.append(rst)
                            self._in_cond.notify()
                except Exception as exc:
                    print(f"[mini_ros.py] Decode error on msg_type={msg_type}: {exc}")
                    break

            print("[mini_ros.py] Disconnected from server.")
            self._close_sock()
            if self._running:
                time.sleep(0.3)


def run_controller(controller_cls: Type[ControllerBase], host: str = "127.0.0.1", port: int = 9000) -> None:
    controller = controller_cls()
    stop_flag = {"stop": False}

    def _handle_sig(_sig: int, _frame: Any) -> None:
        stop_flag["stop"] = True

    signal.signal(signal.SIGINT, _handle_sig)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _handle_sig)

    client = _TcpClient(host, port, getattr(controller, "name", "MyController"), "Python")
    nh = NodeHandle(client.send_packet)
    controller.init(nh)
    controller.reset()

    client.start()
    print(f"[PythonController] Connecting to {host}:{port} ({controller.name})...")
    last_tel = time.monotonic()

    try:
        while not stop_flag["stop"]:
            client.wait_event(0.03)

            while True:
                rst = client.pop_reset()
                if rst is None:
                    break
                reset_id, seed, map_id = rst
                controller.reset()
                print(f"[PythonController] Reset triggered by simulator (reset_id={reset_id}, seed={seed}, map={map_id})")

            odom = client.pop_latest_odom()
            if odom is not None:
                nh._dispatch("/odom", odom)

            img = client.pop_latest_image()
            if img is not None:
                t0 = time.perf_counter()
                nh._dispatch("/camera/image_raw", img)
                compute_ms = (time.perf_counter() - t0) * 1000.0
                state_bytes = _pack_string(controller.get_state_text())
                client.send_packet(MSG_CLIENT_TELEMETRY, struct.pack("<d", compute_ms) + state_bytes)
                last_tel = time.monotonic()
            else:
                now = time.monotonic()
                if client.is_connected() and (now - last_tel) >= 0.5:
                    state_bytes = _pack_string(controller.get_state_text())
                    client.send_packet(MSG_CLIENT_TELEMETRY, struct.pack("<d", 0.0) + state_bytes)
                    last_tel = now
    finally:
        client.stop()
        print("[PythonController] Exited.")
