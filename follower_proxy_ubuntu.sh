#!/usr/bin/env bash
# ============================================================
# 在 Ubuntu 機器（follower 旁邊）執行
# 功能：把 follower 的 USB serial port 橋接成 TCP
#       （只監聽 127.0.0.1，不會暴露到網路；搭配 Mac 端 SSH tunnel）
# 用法：bash follower_proxy_ubuntu.sh [serial_port] [tcp_port]
#   例：bash follower_proxy_ubuntu.sh /dev/tty.usbmodem5B790836681
#       bash follower_proxy_ubuntu.sh          # 自動找第一個 /dev/tty.usbmodem*|ttyACM*
# 依賴：sudo apt install -y socat
# ============================================================
set -euo pipefail

BAUD=1000000        # lerobot-setup-motors 設定的 STS3215 baudrate
TCP_PORT="${2:-9000}"

if [ $# -ge 1 ]; then
  PORT="$1"
else
  PORT="$(ls /dev/tty.usbmodem* /dev/ttyACM* 2>/dev/null | head -n1 || true)"
fi

if [ -z "${PORT:-}" ] || [ ! -e "$PORT" ]; then
  echo "找不到 follower port，請明確指定：bash $0 /dev/ttyXXX" >&2
  exit 1
fi

echo "[proxy] serial : $PORT (baud $BAUD)"
echo "[proxy] listen : 127.0.0.1:${TCP_PORT}（僅 localhost）"

# ---- 監督循環：socat 一死就重啟（USB 斷連/插回可自動恢復）----
# 注意：新版 socat(>=1.8) 不支援 TCP-LISTEN:<ip>:<port>，改用 bind=
cleanup() {
  local old_pid="${SOCAT_PID:-}"
  [ -n "$old_pid" ] && kill "$old_pid" 2>/dev/null || true
}
trap 'cleanup; exit 0' INT TERM EXIT

while :; do
  echo "[proxy] $(date '+%H:%M:%S') starting socat (pid will follow)"
  socat -d "TCP-LISTEN:${TCP_PORT},reuseaddr,bind=127.0.0.1" \
        "SERIAL=${PORT},b${BAUD},raw" &
  SOCAT_PID=$!
  wait "$SOCAT_PID" || true
  echo "[proxy] $(date '+%H:%M:%S') socat exited, restarting in 5s..."
  # 確保舊 listener 完全釋放，避免 Address already in use
  for _ in 1 2 3 4 5; do
    if ! ss -ltn 2>/dev/null | awk '{print $4}' | grep -q ":${TCP_PORT}$"; then break; fi
    sleep 1
  done
  # 等 USB/udev 沉澱再重開：CH340 每次 open() 會拉 DTR，邊界不穩的硬體
  # 被高頻重開（2s）會形成「越重開越掉線」死迴圈，故拉長到 5s
  sleep 5
done
