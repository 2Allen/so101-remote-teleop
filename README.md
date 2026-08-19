# SO-101 遠端遙操作系統 (Remote Teleoperation)

基於 [LeRobot](https://github.com/huggingface/lerobot) 框架的 SO-101 機械臂遠端遙操作解決方案，支援透過 Tailscale 私密網路或 SSH Tunnel 進行跨地域控制。

![Architecture](https://img.shields.io/badge/Architecture-Client%2FServer-blue)
![Python](https://img.shields.io/badge/Python-3.9+-green)
![WebSocket](https://img.shields.io/badge/Protocol-WebSocket-brightgreen)
![LeRobot](https://img.shields.io/badge/Framework-LeRobot-orange)

---

## 📋 目錄

- [架構概述](#-架構概述)
- [硬體需求](#-硬體需求)
- [系統拓撲](#-系統拓撲)
- [快速開始](#-快速開始)
  - [方式一：Tailscale WebSocket（推薦）](#方式一tailscale-websocket推薦)
  - [方式二：SSH Tunnel + Serial Bridge](#方式二ssh-tunnel--serial-bridge)
- [詳細部署指南](#-詳細部署指南)
  - [前置準備](#1-前置準備)
  - [Server 端部署（Ubuntu）](#2-server-endubuntu-部署)
  - [Client 端部署（Mac）](#3-client-endmac-部署)
  - [資料記錄模式](#4-資料記錄模式episodes-)
- [指令參數對照表](#-指令參數對照表)
- [網路與安全](#-網路與安全)
- [除錯指南](#-除錯指南)
- [檔案結構](#-檔案結構)
- [常見問題](#-常見問題)

---

## 🏗 架構概述

本系統將 SO-101 Leader（遙操手把）與 SO-101 Follower（從動機械臂）分離到不同機器，透過網路實現遠端同步操控：

```
┌─────────────────────┐              Internet / Private VPN               ┌──────────────────────┐
│   Local (Mac)       │  ◄══════════════════════════════════════════►    │  Server (Ubuntu)     │
│                     │                                                    │                      │
│  ┌─────────────┐    │                                                     │  ┌──────────────┐    │
│  │ SO-101      │    │     WebSocket (JSON + binary)                       │  │ SO-101         │    │
│  │ Leader Arm  │◄───┼──►  Client/Server   ◄──Token Auth──►               │  │ Follower Arm   │◄───┼──►
│  └─────────────┘    │                                                     │  └──────────────┘    │
│                     │                                                    │                      │
│  ws_leader_client  │         MJPEG Stream (optional)                      │  ws_follower_server  │
│                     │  ◄══════════════════►                               │  or ws_record_server │
│  [可選：相機串流]   │      http://<tailscale>:8790/stream                  │  [可選：相機串流]     │
└─────────────────────┘                                                     └──────────────────────┘
      (操控端)                                                                  (被控端)
```

### 核心特性

| 特性 | 說明 |
|------|------|
| **低延遲同步** | 60 FPS 高頻動作傳輸，Tailscale UDP Hole Punching 最小化延遲 |
| **安全防護** | Token 驗證、關節絕對值限幅、單步變化率限制、逾時保護 |
| **自動重連** | Client 端斷線自動重試，Server 端 stale timeout 保持姿勢 |
| **數據記錄** | 內建 episode 管理，支援模仿學習資料集建立 |
| **即時影像** | 可選 MJPEG 串流，瀏覽器即可查看 Follower 相機畫面 |

---

## 📦 硬體需求

| 項目 | 規格 |
|------|------|
| **Leader 機械臂** | SO-101 ×1（配備 6× STS3215 電機） |
| **Follower 機械臂** | SO-101 ×1（配備 6× STS3215 電機） |
| **操控端電腦** | macOS（或任何可接 USB 的機器） |
| **被控端電腦** | Ubuntu Linux（推薦 20.04+） |
| **網路** | Tailscale VPN 或 SSH Tunnel 連結兩台機器 |
| **相機（可選）** | USB Realsense / UVC 相容攝影機 ×1 |

---

## 🌐 系統拓撲

### 方式一：Tailscale WebSocket（推薦）

最適合兩台機器能透過 Tailscale 直接互通的情境。

```
[Mac - Leader] ──USB──► SO-101 Leader
                          │
                     ws_leader_client.py
                          │
                     Tailscale UDP/TCP
                          │
                     ws_follower_server.py
                          │
                    Ubuntu - Follower
                          │
[瀏覽器 ◄── MJPEG]      ▼                       SO-101 Follower ──USB──► [Ubuntu]
                        即時影像串流
```

**優點：**
- 設定簡單，不需 SSH 權限
- Tailscale 自動處理 NAT traversal
- 內建 MagicDNS 支援

**缺點：**
- 兩台機器必須在同一個 Tailnet
- 依賴 Tailscale 網路品質

### 方式二：SSH Tunnel + Serial Bridge

適合僅能透過 SSH 連線到遠端機器的場景。

```
[Mac - Leader] ──USB──► SO-101 Leader
                          │
                     ws_leader_client.py
                          │
                SSH Tunnel (port forwarding)
                ssh -L 8788:localhost:8788
                          │
                    local loopback
                          │
                     websocket client
                          │
[Ubuntu] ◄──SSH── [Mac]                              SO-101 Follower ──USB──► [Ubuntu]
 socat serial ► TCP                                ws_follower_server.py
```

**優點：**
- 只需 SSH 權限即可
- 加密通道，安全性高
- 不依賴 Tailscale

**缺點：**
- 需要 SSH 憑證/密碼
- Serial port 橋接增加複雜度
- 延遲略高於原生 TCP

---

## 🚀 快速開始

### 方式一：Tailscale WebSocket（推薦）

#### Step 1: 前置準備（兩台機器都要執行）

```bash
# 1. 啟用 conda 環境
conda activate so101

# 2. 安裝必要套件
pip install websockets opencv-python numpy

# 3. 確認 Tailscale 連線正常
tailscale status
```

#### Step 2: Server 端（Ubuntu）啟動

```bash
cd ~/so101/remote-teleop

python ws_follower_server.py \
  --host 0.0.0.0 \
  --port 8788 \
  --robot-port /dev/ttyACM0 \
  --robot-id my_awesome_follower_arm \
  --fps 60 \
  --stale-timeout 0.5 \
  --max-delta-per-step 3.0 \
  --camera
```

#### Step 3: Client 端（Mac）啟動

```bash
cd ~/so101/remote-teleop

python ws_leader_client.py \
  --server-url ws://<ubuntu-tailscale-ip>:8788 \
  --teleop-port /dev/tty.usbmodem5B790830041 \
  --teleop-id my_awesome_leader_arm \
  --fps 60
```

#### Step 4: 驗證

1. 移動 Leader 手把，Follower 機械臂應即時跟隨
2. 在瀏覽器開啟 `http://<ubuntu-tailscale-ip>:8790/stream` 查看即時影像（若啟用 --camera）

---

### 方式二：SSH Tunnel + Serial Bridge

#### Ubuntu 端準備

```bash
# 安裝 socat
sudo apt install -y socat

cd ~/so101/remote-teleop

# 啟動 serial proxy（自動偵測 USB port）
bash follower_proxy_ubuntu.sh
```

#### Mac 端準備

```bash
# 安裝 socat
brew install socat

cd ~/so101/remote-teleop

# 建立 SSH tunnel + virtual serial port
bash mac_follower_bridge.sh allen@e806-hoi.taile11061.ts.net
```

#### 啟動主控程式

```bash
# Ubuntu 端
python ws_follower_server.py \
  --robot-port /tmp/follower_port \
  --robot-id my_awesome_follower_arm \
  --fps 60

# Mac 端
python ws_leader_client.py \
  --server-url ws://localhost:8788 \
  --teleop-port /dev/tty.usbmodem5B790830041 \
  --teleop-id my_awesome_leader_arm \
  --fps 60
```

---

## 📖 詳細部署指南

### 1. 前置準備

#### LeRobot 環境設置

```bash
# 確認環境
conda activate so101
cd ~/so101

# 驗證安裝
python -c "from lerobot.robots.so_follower import SO101Follower; print('OK')"
```

#### 串列埠確認

```bash
# 列出所有 USB serial port
lerobot-find-port

# 或手動檢查
ls -la /dev/tty.usbmodem* /dev/ttyACM*
```

#### 電機 ID 對照表

| 關節名稱 | Motor ID | Follower 齒比 | Leader 齒比 |
|----------|----------|---------------|-------------|
| shoulder_pan | 1 | 1/345 | 1/191 |
| shoulder_lift | 2 | 1/345 | 1/345 |
| elbow_flex | 3 | 1/345 | 1/191 |
| wrist_flex | 4 | 1/345 | 1/147 |
| wrist_roll | 5 | 1/345 | 1/147 |
| gripper | 6 | 1/345 | 1/147 |

#### 校準檔案位置

```bash
# macOS
~/.cache/huggingface/lerobot/calibration/teleoperators/so_leader/my_awesome_leader_arm.json

# Ubuntu
~/.cache/huggingface/lerobot/calibration/robots/so_follower/my_awesome_follower_arm.json
```

可透過環境變數覆蓋：
```bash
export HF_LEROBOT_CALIBRATION=~/my_lerobot_calibration
```

### 2. Server End (Ubuntu) 部署

#### 基本啟動

```bash
conda activate so101
cd ~/so101/remote-teleop

python ws_follower_server.py \
  --host 0.0.0.0 \              # 監聽介面，0.0.0.0 = 所有介面
  --port 8788 \                  # WebSocket 連接埠
  --robot-port /dev/ttyACM0 \    # Follower USB serial port
  --robot-id my_awesome_follower_arm \  # Follower calibration ID
  --fps 60                       # 目標更新頻率 (Hz)
```

#### 完整參數啟動（含安全限制與相機）

```bash
python ws_follower_server.py \
  --host 0.0.0.0 \              # 監聽介面，0.0.0.0 = 所有介面
  --port 8788 \                  # WebSocket 連接埠
  --token my_secret_token \      # 共享密鑰（可選，建議設定）
  --robot-port /dev/ttyACM0 \    # Follower USB serial port
  --robot-id my_awesome_follower_arm \  # Follower calibration ID
  --fps 60 \                     # 目標更新頻率 (Hz)
  --stale-timeout 0.5 \          # 逾時秒數，超過此時間無新封包則保持姿勢
  --max-delta-per-step 3.0 \     # 每步最大變化角度（度）
  --joint-abs-limit 170.0 \      # 關節絕對角度限制
  --gripper-min 0.0 \            # 夾爪最小值
  --gripper-max 1.0 \            # 夾爪最大值
  --camera \                     # 啟用 MJPEG 串流 (port 8790)
  --camera-index 0 \             # 相機索引
  --camera-width 640 \           # 串流解析度寬度
  --camera-height 480 \          # 串流解析度高度
  --log-level INFO               # 日誌等級 (DEBUG/INFO/WARNING/ERROR)
```

#### 驗證 Server 是否正常

```bash
# 檢查 WebSocket port
ss -tlnp | grep 8788

# 檢查相機畫面
curl http://localhost:8790/stream
```

### 3. Client End (Mac) 部署

#### 基本啟動

```bash
conda activate so101
cd ~/so101/remote-teleop

python ws_leader_client.py \
  --server-url ws://<ubuntu-tailscale-ip>:8788 \
  --teleop-port /dev/tty.usbmodem5B790830041 \
  --teleop-id my_awesome_leader_arm \
  --fps 60
```

#### 完整參數啟動

```bash
python ws_leader_client.py \
  --server-url ws://e806-hoi.taile11061.ts.net:8788 \  # Server WebSocket URL
  --token my_secret_token \                            # 與 Server 相同的 token
  --teleop-port /dev/tty.usbmodem5B790830041 \         # Leader USB serial port
  --teleop-id my_awesome_leader_arm \                  # Leader calibration ID
  --fps 60 \                                           # 目標更新頻率 (Hz)
  --reconnect-interval 2.0 \                           # 斷線重試間隔（秒）
  --calibrate-on-connect \                             # 連接時執行校準檢查
  --log-level INFO                                    # 日誌等級
```

### 4. 資料記錄模式 (Episodes) 📹

`ws_record_server.py` 在控制 Follower 的同時，自動記錄包含相機影像與動作標籤的 LeRobot Dataset。

#### Server 端啟動（Ubuntu）

```bash
conda activate so101
cd ~/so101/remote-teleop

python ws_record_server.py \
  --robot-port /dev/ttyACM0 \
  --robot-id my_awesome_follower_arm \
  --port 8788 \
  --http-port 8791 \
  --camera-index 0 \
  --fps 30.0 \
  --dataset-root ~/datasets/grasp_arm_20250718 \
  --repo-id grasp_arm_v1 \
  --task "Pick up the object" \
  --token my_secret_token
```

#### 管理 Episodes（透過 HTTP API）

```bash
# 開始記錄新 episode
curl -X POST http://localhost:8791/episode/start

# 停止並儲存當前 episode
curl -X POST http://localhost:8791/episode/stop

# 查看狀態（recording?、frames、episodes）
curl http://localhost:8791/status

# 取得最新一幀畫面
curl -o frame.png http://localhost:8791/frame.png
```

#### 瀏覽器介面

打開 `http://<ubuntu-tailscale-ip>:8791` 即可看到簡單的網頁控制界面。

---

## 🔧 指令參數對照表

### ws_follower_server.py（Server）

| 參數 | 預設值 | 說明 |
|------|--------|------|
| `--host` | `127.0.0.1` | WebSocket 監聽介面 |
| `--port` | `8787` | WebSocket 連接埠 |
| `--token` | `` | 共享驗證密鑰 |
| `--robot-port` | *(必填)* | Follower USB serial port |
| `--robot-id` | *(必填)* | Follower calibration ID |
| `--fps` | `60.0` | 動作更新頻率 (Hz) |
| `--stale-timeout` | `1.0` | 逾時秒數（秒） |
| `--max-delta-per-step` | `5.0` | 每步最大變化角度 |
| `--joint-abs-limit` | `170.0` | 關節絕對角度限制 |
| `--gripper-min` | `0.0` | 夾爪最小值 |
| `--gripper-max` | `1.0` | 夾爪最大值 |
| `--camera` | `False` | 啟用 MJPEG 串流 |
| `--camera-index` | `0` | 相機索引 |
| `--camera-width` | `640` | 串流寬度 |
| `--camera-height` | `480` | 串流高度 |

### ws_leader_client.py（Client）

| 參數 | 預設值 | 說明 |
|------|--------|------|
| `--server-url` | `ws://127.0.0.1:8787` | Server WebSocket URL |
| `--token` | `` | 共享驗證密鑰 |
| `--teleop-port` | *(必填)* | Leader USB serial port |
| `--teleop-id` | *(必填)* | Leader calibration ID |
| `--fps` | `60.0` | 動作更新頻率 (Hz) |
| `--reconnect-interval` | `2.0` | 斷線重試間隔（秒） |
| `--calibrate-on-connect` | `False` | 連接時校準 |

---

## 🔒 網路與安全

### Tailscale 部署建議

```bash
# 確認兩端都在同一個 Tailnet
tailscale status

# 獲取對方 Tailscale IP
tailscale ip -4

# 測試連線性（從 Mac）
ping <ubuntu-tailscale-ip>

# 測試 WebSocket port 可達
curl -i http://<ubuntu-tailscale-ip>:8790/stream
```

### SSH Tunnel 部署建議

```bash
# 一次建立多重 tunnel
ssh -N \
  -L 8788:localhost:8788 \     # WebSocket
  -L 8790:localhost:8790 \     # MJPEG 串流
  -L 8791:localhost:8791 \     # HTTP API（記錄模式）
  allen@e806-hoi.taile11061.ts.net

# macOS SSH keyless 設定
ssh-copy-id allen@e806-hoi.taile11061.ts.net
```

### Token 驗證流程

```
Client                          Server
  │                               │
  ├─ hello (含 token) ─────────► │
  │                               ├─ 驗證 token
  │                               ├─ 通過 ✓
  │◄──── hello_ack ───────────── │
  │                               │
  ├─ control (含動作) ─────────► │
  │                               ├─ 驗證 token（每次）
  │                               ├─ 通過 ✓
  │                               ├─ 安全檢查
  │                               └─ 發送到 Follower
```

**重要提醒：**
- `--token` 應使用強密碼，至少 16 個字元
- 勿在公開網路（非 Tailscale）上使用時省略 token
- Token 錯誤會被 Server 拒絕連線

---

## 🐛 除錯指南

### 無法連線 / Connection Refused

```bash
# 檢查 Server port 是否開放
ss -tlnp | grep 8788

# 檢查 Tailscale 狀態
tailscale status

# 手動測試 WebSocket
wscat -c ws://<server-ip>:8788
```

### 連線後立即斷開 / Invalid HTTP response

通常是連到 SSH port (22) 而非 WebSocket port。確認：

```bash
# Server 的 --port 應是 WebSocket port，不是 SSH port
python ws_follower_server.py --port 8788   # ✓ WebSocket

ssh user@host -p 8787                        # ✗ SSH (錯誤!)
```

### Follower 不動作 / 動作異常

```bash
# 檢查 serial port 權限
ls -la /dev/ttyACM*
sudo chmod 666 /dev/ttyACM0

# 檢查電機連線狀態
python -c "
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
config = SO101FollowerConfig.create(robot_port='/dev/ttyACM0', robot_id='my_awesome_follower_arm')
robot = SO101Follower(config)
print('Joints:', robot.get_joints())
"

# 提高 --stale-timeout 到 2.0，確認不是逾時問題
```

### 相機串流黑畫面

```bash
# 確認相機被系統識別
ls /dev/video*
v4l2-ctl --list-devices

# 手動測試相框抓圖
python -c "
import cv2
cap = cv2.VideoCapture(0)
ret, frame = cap.read()
print('OK' if ret else 'FAILED')
"

# 確認 opencv-python 已安裝
pip list | grep opencv
```

### WebSocket 頻寬不足 / 延遲過高

```bash
# 降低 fps（Server 端）
--fps 30    # 從 60 降到 30

# 壓縮相機串流（Server 端）
--camera-width 320 --camera-height 240

# Tailscale 使用 TCP relay 而非 UDP
tailscale debug --turn-off-derp-swap
```

### 日誌疑難排解

```bash
# 啟用 DEBUG 級別日誌
python ws_follower_server.py --log-level DEBUG
python ws_leader_client.py --log-level DEBUG
```

---

## 📁 檔案結構

```
remote-teleop/
├── README.md                       # 本文件
├── LICENSE                         # MIT License (建議加入)
├── requirements.txt                # Python 依賴清單
│
├── ws_follower_server.py           # Server 端：接收 WebSocket → 控制 Follower
├── ws_leader_client.py             # Client 端：讀取 Leader → 發送 WebSocket
├── ws_record_server.py             # 資料記錄模式（含 episode 管理）
│
├── follower_proxy_ubuntu.sh        # Ubuntu 端：serial ► TCP bridge (socat)
├── mac_follower_bridge.sh          # Mac 端：SSH tunnel + virtual serial port
│
└── docs/                           # 額外文件（可選擴充）
    └── troubleshooting.md
```

### 依賴關係圖

```
ws_leader_client.py ──► lerobot.teleoperators.so_leader (SO101Leader)
                         │
                         ▼
                    WebSocket client
                         │
                    ════════════ Network ════════════
                         │
                    WebSocket server
                         │
ws_follower_server.py ◄── lerobot.robots.so_follower (SO101Follower)
```

---

## ❓ 常見問題

### Q: Leader 移動但 Follower 不動？

**A:** 檢查以下順序：

1. Server 是否正常啟動且無錯誤日誌？
2. Client 是否顯示 `handshake ok`？
3. Token 是否一致？
4. Serial port 是否正確？
5. 電機是否有電力且連線正常？

### Q: Follower 動作遲緩 / 不流暢？

**A:**
- 降低更新頻率：`--fps 30`（從 60 降級）
- 確認 Tailscale UDP 路徑順暢：`tailscale ping <remote-ip>`
- 使用 `--stale-timeout 2.0` 避免頻繁 reset

### Q: 可以同時有多個 Client 連線嗎？

**A:** 目前設計只支援單一 client。多 client 需求請提 issue。

### Q: 相機串流很卡？

**A:**
```bash
# 降低解析度 + FPS
--camera --camera-width 320 --camera-height 240
```

### Q: Server 重啟後 Follower 不動了？

**A:** 這是正常行為（stale timeout）。重新連線即可。

可手動恢復：
```bash
# 在 Client 端重置動作
python -c "
from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
leader = SO101Leader(SO101LeaderConfig.create(...))
print(leader.get_action())  # 回傳 zero action 使 Follower 歸零
"
```

### Q: Tailscale 連線不穩？

**A:** 可切換到 SSH Tunnel 方式：
```bash
# Ubuntu
bash follower_proxy_ubuntu.sh

# Mac
bash mac_follower_bridge.sh allen@e806-hoi.taile11061.ts.net
```

### Q: Serial port 找不到或權限不足？

**A:** 
```bash
# 確認 port
ls -la /dev/tty.usbmodem* /dev/ttyACM*

# 臨時放權限
sudo chmod 666 /dev/ttyACM0

# 永久解法：加入 dialout group
sudo usermod -aG dialout $USER
# 然後重新登入
```

### Q: Calibration JSON 遺失？

**A:** 從 Mac 複製到 Ubuntu：
```bash
scp ~/.cache/huggingface/lerobot/calibration/robots/so_follower/my_awesome_follower_arm.json \
  allen@e806-hoi.taile11061.ts.net:~/.cache/huggingface/lerobot/calibration/robots/so_follower/
```

---

## 📄 License

MIT License - See [LICENSE](./LICENSE) file for details.

## 🙏 Acknowledgments

- [LeRobot](https://github.com/huggingface/lerobot) - Hugging Face 的模仿學習框架
- [Tailscale](https://tailscale.com/) - 私密網路解決方案
- [SO-101](https://github.com/DroidX-Robotics/SO101) - DroidX 微型機械臂

## 📬 Contact

- Issues: [GitHub Issues](https://github.com/your-org/so101-remote-teleop/issues)
- Discord: [LeRobot Community](https://discord.gg/lerobot)

---

<p align="center">
  <sub>Built with ❤️ for remote robotics research and education</sub>
</p>

