#!/usr/bin/env python3
"""SO-101 follower WebSocket control server.

Run this on the Ubuntu machine that is physically connected to the SO-101 follower arm.
The server receives leader joint targets over WebSocket (through Tailscale private network)
and forwards safe, rate-limited commands to LeRobot's SO-101 follower driver.
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import http.server
import json
import logging
import math
import signal
import socketserver
import threading
import time
from dataclasses import dataclass, field
from typing import Any

import websockets
from websockets.exceptions import ConnectionClosed

try:
    import cv2
    import numpy as np
except ImportError:  # pragma: no cover - only needed when --camera is used
    cv2 = None
    np = None

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig


LOGGER = logging.getLogger("ws_follower_server")


@dataclass
class SharedState:
    """Shared control state synchronized between websocket handler and control loop."""

    lock: asyncio.Lock = field(default_factory=asyncio.Lock)
    has_client: bool = False
    client_name: str | None = None
    target_action: dict[str, float] = field(default_factory=dict)
    last_target_ts: float = 0.0
    last_sent_action: dict[str, float] = field(default_factory=dict)
    recv_count: int = 0


class MJPEGStreamServer:
    """Serve the follower camera as an MJPEG stream over HTTP.

    View it in a browser with e.g. http://<tailscale-host>:8790/stream .
    A dedicated thread captures frames from OpenCV; each HTTP client gets its
    own multipart/x-mixed-replace response, so multiple viewers work at once.
    """

    def __init__(self, camera_index: int = 0, port: int = 8790, width: int = 640, height: int = 480, auto_white_balance: bool = False, gamma: float = 1.0, auto_brightness_correction: bool = False):
        if cv2 is None:
            raise RuntimeError("opencv-python (cv2) is required for --camera; run `pip install opencv-python` first")
        self.cap = cv2.VideoCapture(camera_index)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera index {camera_index}")
        self.port = port
        self._frame: bytes | None = None
        self._lock = threading.Lock()
        # Auto white balance settings
        self.auto_white_balance = auto_white_balance
        self.gamma = gamma
        self.auto_brightness_correction = auto_brightness_correction
        
        # Precompute gamma LUT once
        if gamma != 1.0:
            self.gamma_lut = np.array(
                [(255.0 * (i / 255.0) ** (1.0 / gamma)) for i in range(256)],
                dtype=np.uint8,
            )
        else:
            self.gamma_lut = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._produce, name="mjpeg-producer", daemon=True)

    def start(self) -> None:
        handler = self._make_handler()
        self.httpd = socketserver.ThreadingTCPServer(("0.0.0.0", self.port), handler)
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, name="mjpeg-httpd", daemon=True).start()
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        with contextlib.suppress(Exception):
            self.httpd.shutdown()
        with contextlib.suppress(Exception):
            self.httpd.server_close()
        if self.cap is not None:
            self.cap.release()

    def _produce(self) -> None:
        interval = 1.0 / 15.0  # ~15 fps is plenty for teleop monitoring
        
        # Precompute gamma lookup table (256 values) if needed
        lut_gamma = None
        if self.gamma != 1.0 and self.gamma > 0:
            lut_gamma = np.empty(256, dtype=np.uint8)
            for i in range(256):
                lut_gamma[i] = int(min(max(255 * ((i / 255.0) ** self.gamma), 0), 255)) if i > 0 else 0
        
        while not self._stop.is_set():
            t0 = time.perf_counter()
            ok, frame = self.cap.read()
            if ok and frame is not None:
                # Keep the frame in BGR all the way through: cv2.VideoCapture
                # returns BGR and cv2.imencode assumes BGR input. Converting to
                # RGB here would swap red/blue channels in the JPEG output.
                img = frame
                
                # Apply auto white balance (Gray World) if enabled
                if self.auto_white_balance:
                    img = self._apply_auto_white_balance(img)
                
                # Apply gamma correction to fix contrast
                if lut_gamma is not None:
                    img = cv2.LUT(img, lut_gamma)
                
                # Encode as JPEG
                jpeg = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 75])[1].tobytes()
                with self._lock:
                    self._frame = jpeg
            
            dt = time.perf_counter() - t0
            if dt < interval:
                self._stop.wait(interval - dt)
    
    def _apply_auto_white_balance(self, img_bgr: np.ndarray) -> np.ndarray:
        """Apply Gray World auto white balance + HSV brightness correction.

        Operates on BGR images (OpenCV convention). The Gray World scaling is
        symmetric in channel order; only the HSV conversion must match.
        """

        # Step 1: Calculate average color across the image (Gray World assumption)
        avg_b = np.mean(img_bgr[:,:,0].astype(np.float32))
        avg_g = np.mean(img_bgr[:,:,1].astype(np.float32))
        avg_r = np.mean(img_bgr[:,:,2].astype(np.float32))
        
        # Avoid division by zero
        if avg_r < 1.0 or avg_g < 1.0 or avg_b < 1.0:
            return img_bgr
        
        # Gray World: white = average of R, G, B channels
        avg_color = np.mean([avg_r, avg_g, avg_b])
        
        k_r = avg_color / avg_r
        k_g = avg_color / avg_g  
        k_b = avg_color / avg_b
        
        # Apply white balance scaling (BGR order)
        wb_bgr = img_bgr.astype(np.float32) * [k_b, k_g, k_r]
        wb_bgr = np.clip(wb_bgr, 0, 255).astype(np.uint8)
        
        # Step 2: Optional HSV-based brightness correction for dark images
        if self.auto_brightness_correction:
            hsv = cv2.cvtColor(wb_bgr, cv2.COLOR_BGR2HSV)[:, :, :].astype(np.float32)
            
            # Calculate average Value channel
            avg_val = np.mean(hsv[:,:,2])
            
            # Brightness adjustment factors (similar to HSVValueAutoWhiteBalance)
            if avg_val < 30:
                factor = 1.5  # Very dark → brighten more
                hsv[:,:,2] = hsv[:,:,2] * factor
                hsv[:,:,2] = np.clip(hsv[:,:,2], 0, 255)
            elif avg_val < 60:
                factor = 1.2
                hsv[:,:,2] = hsv[:,:,2] * factor
                hsv[:,:,2] = np.clip(hsv[:,:,2], 0, 255)
            
            wb_bgr = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR)
        
        return wb_bgr

    def _make_handler(self):
        outer = self

        class Handler(http.server.BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, fmt: str, *args) -> None:  # silence per-request logging
                LOGGER.debug("mjpeg httpd: " + fmt, *args)

            def _send_frame(self) -> bool:
                with outer._lock:
                    frame = outer._frame
                if frame is None:
                    return False
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
                return True

            def do_GET(self) -> None:
                if self.path not in ("/stream", "/", ""):
                    self.send_response(404)
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while not outer._stop.is_set():
                        if not self._send_frame():
                            outer._stop.wait(0.1)
                            continue
                        outer._stop.wait(1.0 / 15.0)
                except (BrokenPipeError, ConnectionResetError):
                    pass

        return Handler


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="SO-101 Follower WebSocket Server")
    parser.add_argument("--host", default="0.0.0.0", help="WebSocket bind host")
    parser.add_argument("--port", type=int, default=8787, help="WebSocket bind port")
    parser.add_argument("--token", default="", help="Optional shared token for handshake auth")
    parser.add_argument("--robot-port", required=True, help="Follower serial port, e.g. /dev/ttyACM0")
    parser.add_argument("--robot-id", required=True, help="Follower calibration id")
    parser.add_argument("--fps", type=float, default=60.0, help="Control loop frequency")
    parser.add_argument(
        "--stale-timeout",
        type=float,
        default=0.5,
        help="If no control packet received for this many seconds, hold current pose",
    )
    parser.add_argument(
        "--max-delta-per-step",
        type=float,
        default=3.0,
        help="Max per-joint delta per control packet (degree step, gripper in percent)",
    )
    parser.add_argument(
        "--joint-abs-limit",
        type=float,
        default=180.0,
        help="Absolute limit for non-gripper joints in degrees",
    )
    parser.add_argument("--gripper-min", type=float, default=0.0, help="Gripper lower bound")
    parser.add_argument("--gripper-max", type=float, default=100.0, help="Gripper upper bound")
    parser.add_argument(
        "--calibrate-on-connect",
        action="store_true",
        help="Allow LeRobot to run calibration checks/prompts on connect",
    )
    parser.add_argument(
        "--connect-retries",
        type=int,
        default=3,
        help="How many times to retry robot.connect() before giving up (transient USB glitches)",
    )
    parser.add_argument(
        "--retry-delay",
        type=float,
        default=2.0,
        help="Base delay between connect retries in seconds (grows with attempt number)",
    )
    parser.add_argument(
        "--camera",
        action="store_true",
        help="Stream the follower camera as MJPEG over HTTP (view at http://<host>:8790/stream)",
    )
    parser.add_argument("--mjpeg-port", type=int, default=8790, help="HTTP port for the MJPEG stream")
    parser.add_argument("--log-level", default="INFO", help="DEBUG/INFO/WARNING/ERROR")
    return parser.parse_args()


def to_float(value: Any) -> float:
    num = float(value)
    if not math.isfinite(num):
        raise ValueError("value must be finite")
    return num


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def normalize_action_keys(raw_action: dict[str, Any], action_keys: list[str]) -> dict[str, Any]:
    """Map incoming keys to follower action schema.

    Accept both `<joint>` and `<joint>.pos` formats.
    """
    alias_to_key: dict[str, str] = {}
    for key in action_keys:
        alias_to_key[key] = key
        if key.endswith(".pos"):
            alias_to_key[key.removesuffix(".pos")] = key

    normalized: dict[str, Any] = {}
    for in_key, value in raw_action.items():
        mapped = alias_to_key.get(in_key)
        if mapped is not None:
            normalized[mapped] = value

    return normalized


def sanitize_action(
    raw_action: dict[str, Any],
    action_keys: list[str],
    base_action: dict[str, float],
    max_delta_per_step: float,
    joint_abs_limit: float,
    gripper_min: float,
    gripper_max: float,
) -> dict[str, float]:
    """Validate and bound incoming action payload.

    - Accept only known action keys
    - Clamp absolute range for each joint
    - Apply per-step delta limit to avoid sudden jumps
    """
    if not isinstance(raw_action, dict):
        raise ValueError("action must be a JSON object")

    raw_action = normalize_action_keys(raw_action, action_keys)
    if not raw_action:
        raise ValueError("empty or incompatible action payload")

    out = dict(base_action)
    for key in action_keys:
        if key in raw_action:
            value = to_float(raw_action[key])
        else:
            # On startup, a client packet can arrive before the control loop has populated
            # a full base action. In that case, keep zero for missing joints.
            value = out.get(key, 0.0)

        if key == "gripper.pos":
            value = clamp(value, gripper_min, gripper_max)
        else:
            value = clamp(value, -joint_abs_limit, joint_abs_limit)

        ref = out.get(key, value)
        value = clamp(value, ref - max_delta_per_step, ref + max_delta_per_step)
        out[key] = value

    return out


async def ws_handler(
    websocket: websockets.ServerConnection,
    state: SharedState,
    action_keys: list[str],
    args: argparse.Namespace,
):
    """Accept one active client and ingest control packets."""
    async with state.lock:
        if state.has_client:
            await websocket.close(code=1013, reason="another client already connected")
            return
        state.has_client = True

    client = f"{websocket.remote_address}"
    LOGGER.info("client connected: %s", client)

    try:
        hello_text = await asyncio.wait_for(websocket.recv(), timeout=5.0)
        hello = json.loads(hello_text)
        if not isinstance(hello, dict) or hello.get("type") != "hello":
            raise ValueError("first packet must be a hello message")

        provided_token = str(hello.get("token", ""))
        if args.token and provided_token != args.token:
            raise ValueError("invalid token")

        leader_name = str(hello.get("leader_id", "unknown_leader"))
        async with state.lock:
            state.client_name = leader_name

        await websocket.send(
            json.dumps(
                {
                    "type": "hello_ack",
                    "server_time": time.time(),
                    "expected_action_keys": action_keys,
                    "stale_timeout_s": args.stale_timeout,
                },
                separators=(",", ":"),
            )
        )

        async for message in websocket:
            packet = json.loads(message)
            if not isinstance(packet, dict):
                continue

            msg_type = packet.get("type")
            if msg_type == "ping":
                await websocket.send(json.dumps({"type": "pong", "t": time.time()}))
                continue
            if msg_type != "control":
                continue

            raw_action = packet.get("action")
            now = time.time()
            async with state.lock:
                base_action = state.target_action or state.last_sent_action
                safe_action = sanitize_action(
                    raw_action=raw_action,
                    action_keys=action_keys,
                    base_action=base_action,
                    max_delta_per_step=args.max_delta_per_step,
                    joint_abs_limit=args.joint_abs_limit,
                    gripper_min=args.gripper_min,
                    gripper_max=args.gripper_max,
                )
                state.target_action = safe_action
                state.last_target_ts = now
                state.recv_count += 1

    except (ConnectionClosed, asyncio.CancelledError):
        LOGGER.info("client disconnected: %s", client)
        raise
    except Exception as exc:
        LOGGER.warning("client %s closed due to error: %s", client, exc)
        try:
            await websocket.close(code=1008, reason=str(exc))
        except Exception:
            pass
    finally:
        async with state.lock:
            state.has_client = False
            state.client_name = None
            state.last_target_ts = 0.0


async def control_loop(robot: SO101Follower, state: SharedState, args: argparse.Namespace):
    """Forward current target action to follower in fixed frequency loop."""
    period = 1.0 / args.fps

    # Use current robot pose as first safe command base. Fall back to zeros if the
    # read fails (e.g. missing calibration on this machine), so the server can still
    # start and accept client commands instead of crashing at startup.
    try:
        obs = robot.get_observation()
        current = {k: float(obs[k]) for k in robot.action_features}
        LOGGER.info("initialized control base from current pose: %s", current)
    except Exception as exc:
        LOGGER.warning(
            "could not read initial observation (%s); starting with zeros. "
            "Check that the calibration file exists on this machine.",
            exc,
        )
        current = {k: 0.0 for k in robot.action_features}

    async with state.lock:
        state.last_sent_action = dict(current)
        if not state.target_action:
            state.target_action = dict(current)

    LOGGER.info("control loop started at %.1f Hz", args.fps)
    last_diag_t = time.perf_counter()

    while True:
        t0 = time.perf_counter()
        now = time.time()

        async with state.lock:
            if state.last_target_ts == 0.0:
                goal = dict(state.last_sent_action)
            elif now - state.last_target_ts > args.stale_timeout:
                goal = dict(state.last_sent_action)
            else:
                goal = dict(state.target_action)

        try:
            sent = robot.send_action(goal)
        except Exception as exc:
            LOGGER.exception("send_action failed: %s", exc)
            await asyncio.sleep(period)
            continue

        moved = False
        for key, val in sent.items():
            prev = state.last_sent_action.get(key, val)
            if abs(float(val) - float(prev)) > 1e-3:
                moved = True
                break

        async with state.lock:
            state.last_sent_action = {k: float(v) for k, v in sent.items()}
            recv_count = state.recv_count
            last_target_age = (now - state.last_target_ts) if state.last_target_ts else float("inf")

        t_now = time.perf_counter()
        if t_now - last_diag_t >= 2.0:
            if math.isfinite(last_target_age):
                LOGGER.info(
                    "control alive: recv=%d, target_age=%.3fs, moved=%s",
                    recv_count,
                    last_target_age,
                    moved,
                )
            else:
                LOGGER.info("control alive: recv=%d, target_age=none, moved=%s", recv_count, moved)
            last_diag_t = t_now

        dt = time.perf_counter() - t0
        await asyncio.sleep(max(0.0, period - dt))


async def async_main(args: argparse.Namespace):
    logging.basicConfig(
        level=getattr(logging, args.log_level.upper(), logging.INFO),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )

    robot = SO101Follower(
        SO101FollowerConfig(
            port=args.robot_port,
            id=args.robot_id,
            use_degrees=True,
        )
    )

    LOGGER.info("connecting follower robot on %s", args.robot_port)

    mjpeg = None
    if args.camera:
        try:
            mjpeg = MJPEGStreamServer(port=args.mjpeg_port)
            mjpeg.start()
            LOGGER.info(
                "camera stream available at http://e806-hoi.taile11061.ts.net:%d/stream (or 127.0.0.1:%d on the server)",
                args.mjpeg_port,
                args.mjpeg_port,
            )
        except Exception as exc:
            LOGGER.error("could not start camera stream: %s", exc)

    max_attempts = max(1, args.connect_retries)
    last_exc: Exception | None = None
    for attempt in range(1, max_attempts + 1):
        try:
            robot.connect(calibrate=args.calibrate_on_connect)
            if attempt > 1:
                LOGGER.info("follower connected on attempt %d/%d", attempt, max_attempts)
            last_exc = None
            break
        except Exception as exc:
            last_exc = exc
            LOGGER.warning(
                "connect attempt %d/%d failed: %s",
                attempt,
                max_attempts,
                exc,
            )
            # Release any partially-open serial port before retrying. Use
            # disable_torque=False because the bus may be unresponsive right now,
            # and a torque write would just time out / fail again.
            try:
                robot.bus.disconnect(disable_torque=False)
            except Exception:
                pass
            if attempt < max_attempts:
                delay = args.retry_delay * attempt
                LOGGER.info("retrying in %.1fs ...", delay)
                await asyncio.sleep(delay)
    if last_exc is not None:
        raise SystemExit(
            f"failed to connect follower after {max_attempts} attempts: {last_exc}\n"
            "Hint: check the USB cable / power, try a different USB port or hub, "
            "and make sure no other process (e.g. lerobot teleop) is using this arm."
        )

    state = SharedState()
    action_keys = list(robot.action_features)
    stop_event = asyncio.Event()

    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop_event.set)

    control_task = asyncio.create_task(control_loop(robot, state, args), name="control_loop")

    def _on_control_done(task: asyncio.Task):
        if task.cancelled():
            return
        exc = task.exception()
        if exc is not None:
            LOGGER.exception("control loop crashed", exc_info=exc)
            stop_event.set()

    control_task.add_done_callback(_on_control_done)

    try:
        async with websockets.serve(
            lambda ws: ws_handler(ws, state, action_keys, args),
            args.host,
            args.port,
            ping_interval=10,
            ping_timeout=10,
            max_size=2**20,
        ):
            LOGGER.info("WebSocket server listening on ws://%s:%s", args.host, args.port)
            await stop_event.wait()
    finally:
        control_task.cancel()
        with contextlib.suppress(Exception):
            await control_task
        if mjpeg is not None:
            mjpeg.close()
        robot.disconnect()
        LOGGER.info("server stopped")


def main():
    args = parse_args()
    asyncio.run(async_main(args))


if __name__ == "__main__":
    import contextlib

    main()
