# 导航控制台后端 · 建图 + Nav2 + 安全链

目标：小车在房间内用雷达建图，控制台显示 `/map`、`/scan`、`/amcl_pose` 位姿与起点；
点击地图下发 `/goal_pose`，Nav2 规划并导航；雷达安全门与桥使能链保证不会误动。

## 启动（板端）

```bash
# 一个终端常驻；--nav 同时启动 Nav2 与 nav_manager
bash /home/sunrise/console_stack/start_mapping.sh --nav
```

- 只读底盘桥、EKF、robot_state_publisher、slam_toolbox、位姿转发、rosbridge 9090。
- `--nav` 额外启动 controller/planner/behavior/bt_navigator + lifecycle manager +
  `nav_manager.py`（`/cmd_vel_imu_commissioning` 唯一发布者）。
- **不启动雷达驱动**：`ros-lidar-observer.service` 已在跑，避免 UDP 6668 冲突。
- 桥以 `enable_motion=false` 启动；只有控制台“使能导航”经安全门检查后才打开。
- 日志目录会打印为 `OUT=/home/sunrise/console-run-XXXXXX`。

## 控制台

本机（Windows）在 `nav_console_web/` 目录起静态服务：

```bash
python -m http.server 8123 --bind 0.0.0.0
```

浏览器打开：

```
http://127.0.0.1:8123/index.html?ws=ws%3A%2F%2F192.168.137.104%3A9090
```

按钮：使能导航 / 禁用 / 取消导航 / 急停。信息栏显示 `/nav/status` 的导航状态、
前向/近距净空与安全门原因。

## 话题

| 方向 | 话题 | 来源 |
|---|---|---|
| 订阅 | `/scan` | ros-lidar-observer.service |
| 订阅 | `/map` | slam_toolbox |
| 订阅 | `/amcl_pose` | `map_pose_relay.py` |
| 订阅 | `/odometry/filtered` | EKF |
| 订阅 | `/plan` | Nav2 planner |
| 发布 | `/goal_pose` | 控制台点击 → `nav_manager` → NavigateToPose |
| 发布 | `/nav/enable` (Bool) | 控制台 → `nav_manager`（桥使能/禁用） |
| 发布 | `/nav/cancel` (Empty) | 控制台 → 取消当前导航 |
| 发布 | `/nav/estop` (Empty) | 控制台 → 急停：取消 + 禁用 + 零速 |
| 订阅 | `/nav/status` (String JSON) | `nav_manager` 状态 |

## 安全链

- `nav_manager` 是桥命令话题的唯一发布者，20 Hz；未使能/不安全时只发零。
- 零速条件：未使能、急停、桥故障、雷达前向 <0.20 m、全向 <0.15 m、
  scan 覆盖不足、scan/odom 超时、控制器命令超时。
- 桥 `enable_motion` 是运行时参数；使能还要求传感器 READY、MCU 状态新鲜。
- 急停锁存，必须重新“使能导航”才解除。

## 预检（不发车）

```bash
python3 nav_preflight.py out.json X Y [YAW_DEG] --seconds 8
# 下发一次目标，验证：有规划、控制器有输出、安全门只发零、底盘位移 0、取消正常
```

## 文件

- `nav2_params.yaml`：Nav2 参数（RPP 0.08 m/s、NavFn、footprint）
- `nav2_console.launch.py`：启动 Nav2 四节点 + lifecycle manager + nav_manager
- `nav_console_bt.xml`、`nav_console_through_poses_bt.xml`：最小 BT（无 spin/backup）
- `nav_manager.py`：目标桥接 + 雷达安全门 + 桥使能 + `/nav/status`
- `nav_preflight.py`：不发车 NavigateToPose 预检
- `start_mapping.sh [--nav]`、`start_nav.sh`
- `run_bridge.py`：长时只读桥
- `map_pose_relay.py`：`map->base_link` → `/amcl_pose`
- `slam_params.yaml`：原地建图参数
