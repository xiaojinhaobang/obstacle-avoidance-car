# 2026-11-28 现场代码快照

本目录保存当天实车调试结束时两侧正在运行的代码版本，用于回溯与重建。

## 硬件

| 项 | 型号 |
|---|---|
| 上位机 | RDK X5（地瓜派），Ubuntu 22.04 + ROS 2 Humble |
| 底盘 MCU | STM32F103（MiniBalance 板），Keil MDK RVMDK 工程 |
| 雷达 | bluesea2，360°，15 Hz，以太网 `192.168.158.98`，本机 eth0 `192.168.158.15` |
| 底盘串口 | CH340 USB 串口，115200 8N1，`/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` |
| 车体 | 0.225 × 0.143 m，轮半径 33.5 mm，轮距 0.11 m，1456 counts/rev |

## STM32 侧（`stm32/stage4_zero_target_pwm/`）

当前烧录版本对应的工程。包含 `User/`、`Project/`（Keil RVMDK）、`Libraries/`（STM32 标准外设库）。
`stm32/tests/` 为 PC 端协议/控制向量测试，`stm32/*.patch` 为历代固件补丁。

`stage4_zero_target_pwm/firmware/MiniBalance.hex` 为该工程 2026-11-21 15:01 构建的可烧录固件
（与源码同批），SHA-256：

```
11c2b3bf55cbb84e65788137f5d937177ca17df490a87f6e1fa0398413d6d714
```

串口协议（11 字节帧）：`0x55 <id> 0x06 <6 字节负载> <校验和> 0xBB`，校验 = 负载 6 字节求和低 8 位。

| id | 方向 | 含义 |
|---|---|---|
| 0x09 | MCU→主机 | IMU 身份/健康状态（`56 01 ...`） |
| 0x0A | MCU→主机 | 编码器增量 `<hhBB>` left/right/seq/flags，flags 低 7 位为采样 tick |
| 0x0B | MCU→主机 | 编码器溢出（致命） |
| 0x0C | MCU→主机 | IMU 读时间元数据 `<IH>` tick_us/seq+boot |
| 0x03 / 0x04 | MCU→主机 | 加速度 / 角速度 `<hhh>` |
| 0x0D | MCU→主机 | 控制状态 `<HHBB>` accepted_count/age_ms/state/reason，使能运动前必须新鲜 |
| 0x01 | 主机→MCU | 速度指令（左右轮 mm/s，带方向） |
| 0x06 | 主机→MCU | 零速帧 |

## RDK 侧（`rdk/`）

- `console_stack/`：当前部署在 `/home/sunrise/console_stack` 的完整源码
  - `start_mapping.sh`：建图栈（桥 / EKF / RSP / slam_toolbox / 位姿转发 / rosbridge / freeze 服务 / 优先级 watcher）
  - `freeze_map.py` / `freeze_service.py`：冻结地图 → map_server + AMCL → Nav2
  - `nav_manager.py`：唯一命令发布者、20 Hz 安全门、倒车恢复、到点判定
  - `nav2_params.yaml`：Nav2 + 安全门全部参数
  - `nav_console_bt.xml`：行为树（2 Hz 重规划）
- `mapping-left-20261126/bridge/`：串口桥与协议解码（`duplex_base_bridge.py`、`command_gate.py`、
  `unified_sensor_core.py`、`timed_protocol.py`、`encoder_velocity.py`、`protocol.py`）
- `short08-PsSgVm/`：实车任务与 EKF 配置（`square_mapping.py`、`continuous_runner` 等）

## 当天关键参数

- 桥：`wheel_limit_mps 0.36`、`angular_limit_radps 0.80`、`command_timeout_s 0.28`、
  `mcu_status_timeout_s 1.0`、`max_age_s 5.0`、串口写超时 0.1 s
- 安全门：前向走廊 ±0.085 m / 停车 0.19 m；车体矩形间隙 < 0.03 m 停车；
  倒车触发 0.22 m、限速 0.10 m/s、转向 0.35 rad/s、净空目标 0.26 m、次数不限
- 到点：捕获半径 0.12 m；0.45 m 内减速；冲过头（最佳距离后回退 0.12 m）直线倒回
- 规划：Smac Hybrid DUBIN，最小转弯半径 0.10 m，`allow_unknown false`，
  cost_penalty 2.0、non_straight 3.0、change 0.5
- 控制：RPP 0.25 m/s、固定前视 0.30 m、关原地转向、碰撞预测 0.6 s
- AMCL：`update_min_d 0.05` / `update_min_a 0.10`；冻结图 `free_thresh 0.10`

## 运行流程

```bash
bash /home/sunrise/console_stack/start_mapping.sh      # 建图栈（只读，车不动）
# 控制台 http://<PC>:8123，连接 ws://<RDK>:9090
# 控制台点“冻结地图（定位导航）” → AMCL + Nav2 + nav_manager
# 点“使能”→ 点目标
```

`ops/` 目录下为当天使用的运维/诊断脚本（停止全部、热重启 Nav2、优先级、桥/定位审计等）。

## 已知限制

- 冻结地图为单视点 360° 形状，未知区不可通行（`free_thresh 0.10` 保留未知语义）
- usb 串口偶发坏帧：桥已做容错重同步（跳帧/丢弃物理超限帧），但仍依赖好的 USB 线与供电
- 底盘起步加速约 1.5 s；雷达安装高度 8.65 cm，低矮障碍在扫描平面以下时无法感知
