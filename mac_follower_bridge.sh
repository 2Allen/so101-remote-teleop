#!/usr/bin/env bash
# ============================================================
# 在 Mac（leader 這台）執行
# 功能：SSH tunnel + socat，建立虛擬 serial port /tmp/follower_port
#       teleoperate 時 --robot.port=/tmp/follower_port 即可
# 用法：bash mac_follower_bridge.sh <user@host> [tunnel_local_port]
#   host 用內網 IP（同 LAN）或公網 IP 皆可，只要能 SSH 進去
#   例：bash mac_follower_bridge.sh myuser@192.168.1.50
#       bash mac_follower_bridge.sh myuser@203.0.113.7 8000
# 前提：Ubuntu 端已跑 follower_proxy_ubuntu.sh（監聽 127.0.0.1:9000）
# 依賴：brew install socat
# ============================================================
set -euo pipefail

REMOTE="${1:?用法: bash mac_follower_bridge.sh <user@host> [tunnel_port]}"
TUNNEL_PORT="${2:-8000}"
LINK="/tmp/follower_port"

rm -f "$LINK"

echo "[bridge] SSH tunnel: localhost:${TUNNEL_PORT} -> ${REMOTE}:127.0.0.1:9000"
# 同時 forward RealSense monitor（Ubuntu 端 realsense_stream_server，127.0.0.1:8765）
ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 \
    -L "${TUNNEL_PORT}:127.0.0.1:9000" \
    -L "8765:127.0.0.1:8765" "$REMOTE" &
SSH_PID=$!

# 等 tunnel 起來（最多 ~5s）
for _ in $(seq 1 50); do
  nc -z 127.0.0.1 "$TUNNEL_PORT" 2>/dev/null && break
  sleep 0.1
done
nc -z 127.0.0.1 "$TUNNEL_PORT" 2>/dev/null || { echo "[bridge] SSH tunnel 沒起來，檢查 SSH/網路"; exit 1; }

socat -d "PTY,link=${LINK},raw" "TCP:127.0.0.1:${TUNNEL_PORT}" &
SOCAT_PID=$!
trap 'kill $SSH_PID $SOCAT_PID 2>/dev/null || true' EXIT INT TERM

echo "[bridge] 虛擬 serial port 就緒：${LINK}（Ctrl+C 停止；若殘留可用 pkill -f 'L ${TUNNEL_PORT}:'）"

# ---- 監督循環：socat 被遠端 reset/斷線時自動重啟，不讓整條 bridge 死掉 ----
while kill -0 "$SOCAT_PID" 2>/dev/null; do
  wait "$SOCAT_PID" || true
  if ! kill -0 "$SSH_PID" 2>/dev/null; then break; fi   # tunnel 死了就停
  echo "[bridge] $(date '+%H:%M:%S') socat 斷線，5s 後自動重啟..."
  sleep 5
  rm -f "$LINK"
  socat -d "PTY,link=${LINK},raw" "TCP:127.0.0.1:${TUNNEL_PORT}" &
  SOCAT_PID=$!
done
