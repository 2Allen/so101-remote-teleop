#!/usr/bin/env python3
"""SO-101 WebSocket Recording Server.

Runs on e806-hoi (follower arm + camera machine).
Accepts teleop actions from ws_leader_client.py over WebSocket, drives the SO-101 follower,
and records LeRobotDataset frames for imitation learning.

Protocol: identical to ws_follower_server.py (hello/hello_ack/control/ping),
so that ws_leader_client.py works unchanged.

Episode management via HTTP on --http-port (default 8791):
  POST /episode/start   - begin recording a new episode
  POST /episode/stop    - save current episode
  GET  /status          - JSON status (recording?, frames, episodes)
  GET  /frame.png       - latest camera frame as PNG

Usage:
  python ws_record_server.py \
    --robot-port /dev/ttyACM0 \
    --robot-id my_follower_arm \
    --camera-index 0 \
    --port 8788 \
    --http-port 8791 \
    --fps 30.0 \
    --dataset-root ~/datasets/grasp_arm_20250718 \
    --repo-id grasp_arm_v1 \
    --task "Pick up the object" \
    --token secret
"""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import numpy as np
import websockets
from websockets.exceptions import ConnectionClosed

LOGGER = logging.getLogger("ws_record_server")


# ---------------------------------------------------------------------------
# Action sanitization (same logic as ws_follower_server.py)
# ---------------------------------------------------------------------------

def to_float(value: Any) -> float:
    num = float(value)
    if not math.isfinite(num):
        raise ValueError(f"non-finite value: {value!r}")
    return num


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def normalize_action_keys(raw_action: dict[str, Any], action_keys: list[str]) -> dict[str, float]:
    """Accept both `joint` and `joint.pos` keys; only known keys pass through."""
    normalized: dict[str, float] = {}
    for key, value in raw_action.items():
        base_key = key.removesuffix(".pos")
        target_key = f"{base_key}.pos" if f"{base_key}.pos" in action_keys else base_key
        if target_key in action_keys:
            normalized[target_key] = to_float(value)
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
    """Clamp raw teleop action to safe bounds.

    Returns a dict with exactly the keys in `action_keys`.
    - Gripper keys clamped to [gripper_min, gripper_max]
    - Joint keys clamped to [-joint_abs_limit, +joint_abs_limit]
    - All values delta-clamped relative to base_action (last sent or current)
    """
    normalized = normalize_action_keys(raw_action, action_keys)
    out: dict[str, float] = {}

    for key in action_keys:
        value = normalized.get(key, 0.0)

        # Absolute range clamp
        if "gripper" in key:
            value = clamp(value, gripper_min, gripper_max)
        else:
            value = clamp(value, -joint_abs_limit, joint_abs_limit)

        # Delta clamp relative to base (last known position)
        ref = base_action.get(key, value)
        delta = value - ref
        if max_delta_per_step > 0:
            delta = clamp(delta, -max_delta_per_step, max_delta_per_step)
        value = ref + delta

        out[key] = value

    return out


# ---------------------------------------------------------------------------
# Shared state between WS handler and robot loop
# ---------------------------------------------------------------------------

class ServerState:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        # Latest action from leader (updated by WS handler)
        self.target_action: dict[str, float] | None = None
        self.last_target_ts: float = 0.0
        self.recv_count: int = 0

        # Robot / dataset state (set after init)
        self.robot = None
        self.dataset = None
        self.action_keys: list[str] = []
        self.base_action: dict[str, float] = {}

        # Episode management
        self.recording: bool = False
        self.episode_frame_count: int = 0
        self.total_episodes_saved: int = 0
        self.dataset_finalized: bool = False

        # Latest camera frame (for /frame.png)
        self.last_frame: np.ndarray | None = None
        self.frame_lock = threading.Lock()

    def get_latest_action(self, stale_timeout_s: float) -> dict[str, float] | None:
        """Return the latest target action if it's fresh enough."""
        if self.target_action is None:
            return None
        age = time.time() - self.last_target_ts
        if age > stale_timeout_s:
            return None  # too stale, hold position
        return self.target_action


# ---------------------------------------------------------------------------
# WebSocket handler (protocol-compatible with ws_leader_client.py)
# ---------------------------------------------------------------------------

async def ws_handler(websocket, state: ServerState):
    args = state.args
    LOGGER.info("WS client connected from %s", websocket.remote_address)

    try:
        # --- Handshake: expect hello packet within 5 seconds ---
        raw = await asyncio.wait_for(websocket.recv(), timeout=5.0)
        msg = json.loads(raw)
        if not isinstance(msg, dict) or msg.get("type") != "hello":
            await websocket.close(1008, f"expected hello, got {msg.get('type')}")
            return

        # Token check
        if args.token and msg.get("token") != args.token:
            await websocket.close(1008, "invalid token")
            return

        leader_id = msg.get("leader_id", "unknown")
        LOGGER.info("Hello from leader '%s'", leader_id)

        # Reply hello_ack (client expects type == "hello_ack")
        ack = {
            "type": "hello_ack",
            "server_time": time.time(),
            "expected_action_keys": state.action_keys,
            "stale_timeout_s": args.stale_timeout,
        }
        await websocket.send(json.dumps(ack, separators=(",", ":")))

        # --- Main loop: receive control/ping packets ---
        while True:
            raw = await websocket.recv()
            msg = json.loads(raw)
            mtype = msg.get("type")

            if mtype == "ping":
                await websocket.send(json.dumps({"type": "pong", "t": time.time()}))
                continue

            if mtype == "control":
                action_raw = msg.get("action", {})
                try:
                    state.target_action = normalize_action_keys(action_raw, state.action_keys)
                    state.last_target_ts = time.time()
                    state.recv_count += 1
                except (ValueError, KeyError) as e:
                    LOGGER.warning("Bad action packet: %s", e)
                continue

            if mtype == "stop":
                LOGGER.info("Leader requested stop")
                break

            # Unknown type: ignore
    except ConnectionClosed:
        raise
    except asyncio.TimeoutError:
        await websocket.close(1008, "hello timeout")
    except Exception as e:
        LOGGER.error("WS handler error: %s", e)
        try:
            await websocket.close(1008, str(e))
        except Exception:
            pass

    finally:
        state.target_action = None
        LOGGER.info("WS client disconnected")


async def run_ws_server(state: ServerState):
    args = state.args
    async with websockets.serve(ws_handler, args.host, args.port):
        LOGGER.info("WebSocket server listening on ws://%s:%d", args.host, args.port)
        await asyncio.Future()  # run forever


# ---------------------------------------------------------------------------
# HTTP handler for episode management + monitoring
# ---------------------------------------------------------------------------

class EpisodeHTTPHandler(BaseHTTPRequestHandler):
    state: ServerState = None  # set by factory

    def log_message(self, fmt, *args):
        LOGGER.info("HTTP: " + fmt, *args)

    def _send_json(self, obj: dict, code: int = 200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/status":
            s = self.state
            resp = {
                "recording": s.recording,
                "episode_frames": s.episode_frame_count,
                "total_episodes": s.total_episodes_saved,
                "dataset_finalized": s.dataset_finalized,
                "ws_connected": s.target_action is not None or (time.time() - s.last_target_ts) < 2.0,
                "last_target_age_s": time.time() - s.last_target_ts if s.last_target_ts else None,
                # Live joint state for ACT deploy: grasp_agent reads this as observation.state
                "state": {k: v for k, v in s.base_action.items()},
                "action_keys": s.action_keys,
            }
            self._send_json(resp)

        elif self.path == "/frame.png":
            with self.state.frame_lock:
                frame = self.state.last_frame
            if frame is None:
                self.send_response(404)
                self.end_headers()
                return
            # Encode as PNG using cv2
            import cv2
            ok, buf = cv2.imencode(".png", cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
            if not ok:
                self.send_response(500)
                self.end_headers()
                return
            data = buf.tobytes()
            self.send_response(200)
            self.send_header("Content-Type", "image/png")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        else:
            self._send_json({"error": "not found"}, 404)

    def do_POST(self):
        s = self.state

        if self.path == "/episode/start":
            if s.dataset_finalized:
                self._send_json({"error": "dataset already finalized, restart server"}, 400)
                return
            if s.recording:
                self._send_json({"error": "already recording an episode"})
                return
            # Reset frame counter for new episode
            s.episode_frame_count = 0
            s.recording = True
            LOGGER.info("Episode started")
            self._send_json({"ok": True, "episode_frames": 0})

        elif self.path == "/episode/stop":
            if not s.recording:
                self._send_json({"error": "not currently recording"}, 400)
                return
            if s.episode_frame_count < 10:
                # Too short, discard
                s.recording = False
                LOGGER.warning("Episode too short (%d frames), discarded", s.episode_frame_count)
                self._send_json({"ok": True, "discarded": True, "frames": s.episode_frame_count})
                return
            s.dataset.save_episode()
            s.total_episodes_saved += 1
            s.recording = False
            n = s.episode_frame_count
            s.episode_frame_count = 0
            LOGGER.info("Episode saved (%d frames, total: %d)", n, s.total_episodes_saved)
            self._send_json({"ok": True, "frames": n, "total_episodes": s.total_episodes_saved})

        elif self.path == "/dataset/finalize":
            if not s.dataset_finalized:
                s.dataset.finalize()
                s.dataset_finalized = True
                LOGGER.info("Dataset finalized")
            self._send_json({"ok": True, "finalized": True})

        else:
            self._send_json({"error": "not found"}, 404)


def make_http_server(state: ServerState, port: int) -> ThreadingHTTPServer:
    handler_cls = type("BoundHandler", (EpisodeHTTPHandler,), {"state": state})
    server = ThreadingHTTPServer(("0.0.0.0", port), handler_cls)
    return server


# ---------------------------------------------------------------------------
# Robot + Dataset initialization
# ---------------------------------------------------------------------------

def init_robot_and_dataset(args: argparse.Namespace, state: ServerState):
    """Create SO101Follower with camera, connect it, and create the dataset."""
    from lerobot.cameras.opencv.configuration_opencv import OpenCVCameraConfig
    from lerobot.datasets.utils import combine_feature_dicts, hw_to_dataset_features
    from lerobot.robots.so_follower import SO101FollowerConfig, SOFollower

    # Camera config (width/height required: lerobot 0.4.x defaults them to None,
    # and SOFollower builds dataset features from these values)
    camera_config = {
        "front": OpenCVCameraConfig(
            index_or_path=args.camera_index,
            width=args.camera_width,
            height=args.camera_height,
        )
    }

    # Robot config (use_degrees=True matches leader client default)
    robot_config = SO101FollowerConfig(
        port=args.robot_port,
        id=args.robot_id,
        use_degrees=True,
        cameras=camera_config,
        calibration_dir=Path(args.calibration_dir).expanduser() if args.calibration_dir else None,
    )

    robot = SOFollower(robot_config)
    LOGGER.info("Connecting robot on %s (id=%s)...", args.robot_port, args.robot_id)
    robot.connect(calibrate=False)
    state.robot = robot

    # Get action keys from the follower's motors
    motor_names = list(robot.bus.motors.keys())  # e.g. ["shoulder_pan", "shoulder_lift", ...]
    action_keys = [f"{m}.pos" for m in motor_names]
    state.action_keys = action_keys

    # Initialize base_action to current position (for delta clamping)
    obs = robot.get_observation()
    state.base_action = {k: float(v) for k, v in obs.items() if isinstance(v, (int, float))}
    LOGGER.info("Action keys: %s", action_keys)

    # Build dataset features using lerobot 0.4.x API
    OBS_STR = "observation"
    ACTION = "action"
    use_videos = args.use_videos

    obs_features = robot.observation_features  # {motor.pos: float, cam_key: (H,W,C)}
    act_features = robot.action_features        # {motor.pos: float}

    dataset_features = combine_feature_dicts(
        hw_to_dataset_features(obs_features, prefix=OBS_STR, use_video=use_videos),
        hw_to_dataset_features(act_features, prefix=ACTION, use_video=False),
    )
    LOGGER.info("Dataset features: %s", list(dataset_features.keys()))

    # Create dataset
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    root = Path(args.dataset_root).expanduser()
    root.mkdir(parents=True, exist_ok=True)

    dataset = LeRobotDataset.create(
        repo_id=args.repo_id,
        fps=args.fps,
        features=dataset_features,
        root=root,
        robot_type=robot.name,
        use_videos=use_videos,
    )
    state.dataset = dataset
    LOGGER.info("Dataset created at %s (repo_id=%s)", root, args.repo_id)

    # Store image shape for frame building
    state.image_shape = obs_features.get("front", (480, 640, 3))


# ---------------------------------------------------------------------------
# Main control + recording loop (runs in main thread at --fps Hz)
# ---------------------------------------------------------------------------

def record_loop(state: ServerState):
    """Synchronous 30fps robot control + dataset recording loop."""
    args = state.args
    period = 1.0 / args.fps
    OBS_STR = "observation"
    ACTION = "action"

    from lerobot.datasets.utils import build_dataset_frame

    LOGGER.info("Record loop started at %.0f Hz (stale_timeout=%.2fs)", args.fps, args.stale_timeout)

    # Wait briefly for WS client to connect and send first action
    time.sleep(1.0)

    frame_idx = 0
    while True:
        t0 = time.perf_counter()

        # Get robot observation (includes camera image + joint positions)
        obs = state.robot.get_observation()

        # Store latest frame for /frame.png endpoint
        if "front" in obs and isinstance(obs["front"], np.ndarray):
            with state.frame_lock:
                state.last_frame = obs["front"]

        # Get target action from WS (or hold position)
        ws_action = state.get_latest_action(args.stale_timeout)

        if ws_action is not None:
            # Use teleop action as target, update base for next delta clamp
            target = sanitize_action(
                raw_action=ws_action,
                action_keys=state.action_keys,
                base_action=state.base_action,
                max_delta_per_step=args.max_delta_per_step,
                joint_abs_limit=args.joint_abs_limit,
                gripper_min=args.gripper_min,
                gripper_max=args.gripper_max,
            )
        else:
            # No fresh teleop input — hold current position (send obs as target)
            target = {k: v for k, v in state.base_action.items() if k in state.action_keys}

        # Send action to robot (returns actually-sent action after clipping)
        sent_action = state.robot.send_action(target)

        # Update base_action to the sent values (for next delta clamp)
        for key in state.action_keys:
            if key in sent_action:
                state.base_action[key] = float(sent_action[key])

        # --- Record frame if episode is active ---
        if state.recording and not state.dataset_finalized:
            # Observation frame: joint positions + camera image
            obs_dict_for_frame = dict(obs)  # {motor.pos: val, "front": ndarray}
            observation_frame = build_dataset_frame(state.dataset.features, obs_dict_for_frame, prefix=OBS_STR)

            # Action frame: the action we sent (in .pos format matching feature names)
            action_frame = build_dataset_frame(state.dataset.features, sent_action, prefix=ACTION)

            frame = {**observation_frame, **action_frame, "task": args.task}
            state.dataset.add_frame(frame)
            state.episode_frame_count += 1
            frame_idx += 1

        # Periodic status log
        if frame_idx > 0 and frame_idx % int(args.fps * 5) == 0:
            LOGGER.info(
                "frame=%d, recording=%s, ep_frames=%d, ws_age=%.2fs",
                frame_idx, state.recording, state.episode_frame_count,
                time.time() - state.last_target_ts if state.last_target_ts else -1,
            )

        # Maintain timing
        elapsed = time.perf_counter() - t0
        sleep_time = period - elapsed
        if sleep_time > 0:
            time.sleep(sleep_time)


# ---------------------------------------------------------------------------
# Argument parsing & main
# ---------------------------------------------------------------------------

def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="SO-101 WebSocket Recording Server")

    # Robot / camera
    parser.add_argument("--robot-port", required=True, help="Follower serial port (e.g. /dev/ttyACM0)")
    parser.add_argument("--robot-id", required=True, help="Follower calibration id")
    parser.add_argument("--calibration-dir", default=None,
                        help="Directory containing <robot-id>.json (default: lerobot HF cache; on e806 use ~/so101/so_follower)")
    parser.add_argument("--camera-index", type=int, default=0, help="Camera index or path")
    parser.add_argument("--camera-width", type=int, default=640, help="Camera width (must match actual capture)")
    parser.add_argument("--camera-height", type=int, default=480, help="Camera height (must match actual capture)")

    # Network
    parser.add_argument("--host", default="0.0.0.0", help="WS bind host")
    parser.add_argument("--port", type=int, default=8788, help="WebSocket port for leader client")
    parser.add_argument("--http-port", type=int, default=8791, help="HTTP port for episode management")
    parser.add_argument("--token", default="", help="Shared token (must match --token on leader client)")

    # Recording parameters
    parser.add_argument("--fps", type=float, default=30.0, help="Control + recording frequency")
    parser.add_argument("--task", required=True, help="Task description for dataset (e.g. 'Pick up the red cube')")
    parser.add_argument("--repo-id", required=True, help="HuggingFace-style repo id (also used as folder name)")
    parser.add_argument("--dataset-root", default=None, help="Dataset root directory (default: ~/datasets/<repo_id>)")
    parser.add_argument("--use-videos", action=argparse.BooleanOptionalAction, default=True,
                        help="Use video encoding for images (default: true; pass --no-use-videos for per-frame images)")

    # Safety limits
    parser.add_argument("--stale-timeout", type=float, default=0.5, help="Seconds before WS action is considered stale")
    parser.add_argument("--max-delta-per-step", type=float, default=3.0, help="Max joint delta per step (degrees)")
    parser.add_argument("--joint-abs-limit", type=float, default=180.0, help="Absolute joint limit (degrees)")
    parser.add_argument("--gripper-min", type=float, default=0.0, help="Gripper min position")
    parser.add_argument("--gripper-max", type=float, default=100.0, help="Gripper max position (percent closed)")

    # Logging
    parser.add_argument("--log-level", default="INFO", help="DEBUG/INFO/WARNING/ERROR")
    return parser.parse_args()


def main():
    args = parse_args()
    logging.basicConfig(
        level=getattr(logging, args.log_level.upper(), logging.INFO),
        format="%(asctime)s %(levelname)-8s %(name)s: %(message)s",
    )

    # Default dataset root
    if args.dataset_root is None:
        args.dataset_root = str(Path.home() / "datasets" / args.repo_id)

    state = ServerState(args)

    # 1. Initialize robot + dataset (blocking, on main thread)
    init_robot_and_dataset(args, state)

    # 2. Start HTTP server in a daemon thread
    http_server = make_http_server(state, args.http_port)
    http_thread = threading.Thread(target=http_server.serve_forever, daemon=True)
    http_thread.start()
    LOGGER.info("HTTP episode management on :%d", args.http_port)

    # 3. Start WebSocket server in a background thread (asyncio loop)
    ws_loop = asyncio.new_event_loop()
    ws_thread = threading.Thread(
        target=lambda: ws_loop.run_until_complete(run_ws_server(state)),
        daemon=True,
    )
    ws_thread.start()

    # 4. Run the record loop in the main thread (blocking, 30fps)
    try:
        record_loop(state)
    except KeyboardInterrupt:
        LOGGER.info("Ctrl+C received — finalizing dataset...")
    finally:
        # Cleanup
        if state.recording and state.episode_frame_count >= 10:
            state.dataset.save_episode()
            state.total_episodes_saved += 1
            LOGGER.info("Auto-saved last episode (%d frames)", state.episode_frame_count)
        try:
            state.dataset.finalize()
            LOGGER.info("Dataset finalized.")
        except Exception as e:
            LOGGER.warning("finalize error: %s", e)
        state.robot.disconnect()
        http_server.shutdown()


if __name__ == "__main__":
    main()
