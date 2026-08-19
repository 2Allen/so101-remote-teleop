#!/usr/bin/env python3
"""SO-101 leader WebSocket streaming client.

Run this on the local Mac machine that is physically connected to the SO-101 leader arm.
The client reads leader joints through LeRobot and streams them to a remote follower server.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import math
import time
from typing import Any

import websockets
from websockets.exceptions import ConnectionClosed

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig


LOGGER = logging.getLogger("ws_leader_client")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="SO-101 Leader WebSocket Client")
    parser.add_argument(
        "--server-url",
        default="ws://127.0.0.1:8787",
        help="Server URL, e.g. ws://100.101.102.103:8787",
    )
    parser.add_argument("--token", default="", help="Optional shared token")
    parser.add_argument("--teleop-port", required=True, help="Leader serial port")
    parser.add_argument("--teleop-id", required=True, help="Leader calibration id")
    parser.add_argument("--fps", type=float, default=60.0, help="Action streaming frequency")
    parser.add_argument(
        "--reconnect-interval",
        type=float,
        default=2.0,
        help="Reconnect wait seconds when server is unavailable",
    )
    parser.add_argument(
        "--calibrate-on-connect",
        action="store_true",
        help="Allow LeRobot to run calibration checks/prompts on connect",
    )
    parser.add_argument("--log-level", default="INFO", help="DEBUG/INFO/WARNING/ERROR")
    return parser.parse_args()


def to_finite_float(value: Any) -> float:
    num = float(value)
    if not math.isfinite(num):
        raise ValueError("non-finite action value")
    return num


async def stream_once(
    websocket: websockets.ClientConnection,
    leader: SO101Leader,
    leader_id: str,
    token: str,
    fps: float,
):
    hello = {
        "type": "hello",
        "token": token,
        "leader_id": leader_id,
        "hz": fps,
        "ts": time.time(),
    }
    await websocket.send(json.dumps(hello, separators=(",", ":")))

    ack_raw = await asyncio.wait_for(websocket.recv(), timeout=5.0)
    ack = json.loads(ack_raw)
    if not isinstance(ack, dict) or ack.get("type") != "hello_ack":
        raise RuntimeError("server did not return hello_ack")

    LOGGER.info("handshake ok: expected keys=%s", ack.get("expected_action_keys"))

    period = 1.0 / fps
    seq = 0
    last_stat = time.perf_counter()

    while True:
        t0 = time.perf_counter()
        action = leader.get_action()
        action = {k: to_finite_float(v) for k, v in action.items()}

        packet = {
            "type": "control",
            "seq": seq,
            "timestamp": time.time(),
            "action": action,
        }
        await websocket.send(json.dumps(packet, separators=(",", ":")))

        seq += 1
        now = time.perf_counter()
        if now - last_stat > 2.0:
            LOGGER.info("streaming %.1f Hz, seq=%d", fps, seq)
            last_stat = now

        dt = time.perf_counter() - t0
        await asyncio.sleep(max(0.0, period - dt))


async def async_main(args: argparse.Namespace):
    logging.basicConfig(
        level=getattr(logging, args.log_level.upper(), logging.INFO),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )

    leader = SO101Leader(
        SO101LeaderConfig(
            port=args.teleop_port,
            id=args.teleop_id,
            use_degrees=True,
        )
    )

    LOGGER.info("connecting leader on %s", args.teleop_port)
    leader.connect(calibrate=args.calibrate_on_connect)

    try:
        while True:
            try:
                LOGGER.info("connecting to %s", args.server_url)
                async with websockets.connect(
                    args.server_url,
                    ping_interval=10,
                    ping_timeout=10,
                    max_size=2**20,
                ) as websocket:
                    await stream_once(
                        websocket=websocket,
                        leader=leader,
                        leader_id=args.teleop_id,
                        token=args.token,
                        fps=args.fps,
                    )
            except (ConnectionClosed, OSError, RuntimeError) as exc:
                LOGGER.warning("connection dropped: %s", exc)
                await asyncio.sleep(args.reconnect_interval)
    finally:
        leader.disconnect()


def main():
    args = parse_args()
    asyncio.run(async_main(args))


if __name__ == "__main__":
    main()
