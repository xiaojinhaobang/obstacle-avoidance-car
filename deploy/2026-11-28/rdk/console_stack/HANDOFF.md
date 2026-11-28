# 导航控制台交接（2026-11-27 19:0x）

## 目标

控制台：雷达原地扫描建图 → 显示 `/map`、小车起点/位姿 → 点击目标 → 小车导航 →
路径上放障碍 → 停住/规划绕行 → 再挡再规划。

建图 + Nav2 + 安全链已接好；**当前因车位贴墙/桌，运动未使能**。

## 当前运行状态（板端，ROS_DOMAIN_ID=221，ROS_LOCALHOST_ONLY=1）

常驻栈（`/home/sunrise/console_stack/start_mapping.sh`，17:36 启动）：
- EKF `ekf_node`、`ekf_odom_candidate.py`、robot_state_publisher
- `slam_toolbox`（mapping，`slam_params.yaml`）
- `map_pose_relay.py`（`map->base_link` → `/amcl_pose`）
- rosbridge 9090
- 只读底盘桥 `run_bridge.py`：18:02 因 `ENCODER_STREAM_STALE` 退出，18:37 已重启；
  新报告 `/home/sunrise/console-restart-183744/bridge.json`，当前 READY、`enable_motion=false`

Nav2 栈（18:45 启动，日志 `/home/sunrise/console-nav-current/nav2.log`）：
- `controller_server`（RPP，0.08 m/s，lookahead 0.20，rotate_to_heading 开）
- `planner_server`（NavFn，allow_unknown=false，tolerance 0.25）
- `behavior_server`（只有 wait；无 spin/backup）
- `bt_navigator`（自定义最小 BT：1 Hz 重规划，无旋转/倒车恢复）
- `lifecycle_manager_navigation`：四个节点均 active
- `nav_manager.py`：`/cmd_vel_imu_commissioning` 唯一发布者，20 Hz

本机控制台：`nav_console.html` / `nav_console_web/index.html`（已同步），
`http://127.0.0.1:8123/index.html?ws=ws%3A%2F%2F192.168.137.104%3A9090&auto`
新增：使能导航 / 禁用 / 取消导航 / 急停（取消+禁用+零速），显示 `/nav/status`。

## 首次实车导航（已验证）

用户批准后，从空旷车位（前向 1.69 m、四周 0.887 m）执行 0.60 m 目标：
- 使能握手成功（桥 gate IDLE）；安全门 1.994 s 后放行；
- 12 次重规划、181 个控制器命令（峰值 0.3095 rad/s）、安全门最大 0.2685；
- 行程 0.5595 m，停在 (0.5598, −0.0167, 0.313)，距目标 0.0482 m，
  航向误差 0.313 rad（容差 0.35），Nav2 SUCCEEDED；
- 途中一次 forward/near 安全停后自行清除，终点无桥故障；
- 结束取消 + 禁用，twist≈0，桥 DISABLED。
证据 `stage4/results/2026-11-27-console-nav/drive-once-2-success.json`。
注意：终点 5 cm 与航向 0.35 rad 都接近边界；属单次验证，未测动态障碍绕行。
首次尝试因脚本误读遗留 `nav_state=CANCELED` 提前禁用（车未动），已修复为等待
本次 `goal_active/ACCEPTED`。

## 已验证（不发车）

`nav_preflight.py`（goal 0.58, 0.0，8 s，然后取消）通过：
- 收到 `/plan`；控制器 `/cmd_vel` 有输出（峰值 0.066）
- 安全门 `/cmd_vel_imu_commissioning` 只有零（峰值 0.0）
- `/odometry/filtered` 348 样本，底盘位移 0.0 m
- `nav_state` ACCEPTED → CANCELED，取消正常
证据 `stage4/results/2026-11-27-console-nav/preflight.json`。

## 当前阻塞（先处理）

车位左侧/后方真的有墙/桌贴近（用户 18:5x 现场确认）。雷达在 45°–180° 有连续
8–16 cm 回波，地图在车体范围内生成占用格；代价地图车体内有致命格，
`nav_manager` 安全门读数为 forward 0.106 m / near 0.055 m，拒绝使能。
16:09 的旧扫描四周 ≥0.8 m，说明是这次摆车后才有。

**处理**：把车推到四周（尤其左、后、前）≥40 cm 无物体的位置，别碰雷达和线缆。
然后重启整个栈（见下），重建地图，复跑预检，再决定是否使能。

## 桥的周期性失效（已定性）

两次桥退出都在启动后约 26 分钟（17:36→18:02、18:37→19:03）。第二次与 Nav2
重启/ROS 图抖动同刻：故障上下文一次读回 2255 字节（约 1.7 s 积压）但无编码器帧，
`unified_sensor_core.check` 在解析积压前按 host 到达时间判 `ENCODER_STREAM_STALE`。
随后只读串口 2.5 s 收到 50 帧编码器、序号连续、左右计数 0，硬件/固件流正常。
结论：主机/DDS 抖动导致的**失效安全停机**，不是编码器故障；桥停止发零、关串口。
19:06 已重启只读桥（`/home/sunrise/console-bridge-current/`），EKF 30 Hz。

运动前约定：先把浏览器连好、栈稳定，再使能；不要在桥运行期间启停 ROS 节点或
大量客户端。若中途桥故障，`nav_manager` 会锁存 fault、零速并取消导航。

## 启动 / 停止

```bash
# 板端，一个终端常驻（--nav 同时起 Nav2 + nav_manager）
bash /home/sunrise/console_stack/start_mapping.sh --nav

# 只起 Nav2（映射栈已在跑时）
bash /home/sunrise/console_stack/start_nav.sh /home/sunrise/console-nav-current

# 停止 Nav2（按 launch 的进程组）
pgid=$(ps -eo pgid,cmd | grep 'nav2_console.launch.py' | grep -v grep | awk '{print $1}')
kill -TERM -$pgid
```

## 安全链

- 桥 `enable_motion=false` 启动；只有 `/nav/enable true` 且安全门通过才会被
  `nav_manager` 通过参数服务打开；桥自身还会校验传感器 READY、MCU 状态新鲜。
- `nav_manager` 零速条件：未使能、急停、桥故障、雷达前向 <0.20 m、任意方向
  <0.15 m、scan 覆盖不足（<30 有效点）、scan/odom 超时、控制器命令超时。
- 急停：取消 NavigateToPose + `enable_motion=false` + 零速，并锁存直到重新使能。
- 雷达前向走廊：|y|≤0.18 m，0.03≤x<0.20 m；近距：全向 0.15 m。
- 控制台急停 = `/nav/estop` + 连发 3 次零 `/cmd_vel`。

## 关键文件

- 后端：`stage4/console_backend/`
  - `nav2_params.yaml`、`nav2_console.launch.py`
  - `nav_console_bt.xml`、`nav_console_through_poses_bt.xml`
  - `nav_manager.py`、`nav_preflight.py`
  - `start_mapping.sh [--nav]`、`start_nav.sh`
  - `run_bridge.py`、`map_pose_relay.py`、`slam_params.yaml`
- 控制台：`C:\Users\金洲毅\WorkBuddy\2026-11-14-13-47-00\nav_console.html`
  与 `nav_console_web/index.html`
- 项目记录：`CURRENT.md` 顶部

## 下一步

1. 用户把车移到四周 ≥40 cm 空旷处。
2. 重启栈（`start_mapping.sh --nav`），确认四周雷达净空 >0.3 m。
3. 复跑 `nav_preflight.py`（不发车）。
4. 先向用户报告，再决定是否 `/nav/enable true` 做首次实车点击导航。
5. 首次运动建议：短距离（0.3–0.5 m）直线目标，保持 0.08 m/s，随时急停。
