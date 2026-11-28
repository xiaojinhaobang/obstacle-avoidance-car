# 导航控制台交接（2026-11-27 收工）

## 当前架构

- 建图阶段：`start_mapping.sh`（不含 Nav2）→ 只读桥 + EKF + robot_state_publisher +
  slam_toolbox + 位姿转发 + `map_vis_relay`(/map_live) + rosbridge + `freeze_service`。
- 冻结：控制台“冻结地图（定位导航）” → `/freeze_map` → `freeze_map.py`：
  保存 SLAM 地图 → 停 SLAM → `map_server + AMCL`（初始位姿=冻结时位姿，`update_min_d/a=0`）
  → 再启动 `nav2_console.launch.py`。地图从此固定，不再被导航改变。
- 运动链：`nav_manager.py` 是桥命令话题 `/cmd_vel_imu_commissioning` 的唯一发布者；
  雷达安全门 → 桥 `enable_motion` → MCU 命令租约。

## 收工时状态（用户已断电，SSH 不可达）

- 最后一次干净重启是 **建图-only 栈 `console-run-Y5InQc`**（桥/EKF/SLAM/relay/map_vis/
  rosbridge/freeze service），桥 `angular_limit_radps=0.55`、`wheel_limit_mps=0.36`，
  Nav2 未启、`enable_motion=false`，车不会动。
- 一个手动残留 `map_pose_relay`（pid 9728）没清掉，断电后自然消失；下次只保留 launch 的。
- 下次上电：RTC 无电池，需等 NTP 收敛（约 1–2 分钟，`robot_clock.status()` ready）再起栈。

## 今天已验证的关键结果

- **纯底盘直行**（直接发 `/cmd_vel`，不经地图/规划器）：0.26–0.34 m 行程，
  航向变化 0.5–2.4°、横向偏差 1–3 mm；稳态速度约 0.19–0.26 m/s（0.25 指令），
  起步加速约 1.5 s。→ 底盘/轮速/里程计是直的，之前的左右摆是 RPP 转向策略。
- **冻结 + AMCL**：map_server/AMCL 均 active；AMCL `update_min_d/a=0`，约 9 Hz 位姿、
  扫描过滤 0 丢帧；`map->base_link` 正常；代价图重新收到扫描。
- **地图形状与可达性**：`stage4/results/2026-11-27-console-nav/map_shape.png`，
  白=自由、灰=未知、黑=障碍、绿=从车可达；第二个失败目标其实在可达区，
  失败原因是 Smac `minimum_turning_radius=0.15`（已改 0.10）。
- 第二个目标 no-path、以及“点浅色不动”主要是：目标在墙后/未知区、或窄通道被膨胀层
  卡住、或 Smac 非完整约束凑不出弧。

## 关键参数（`nav2_params.yaml` / `start_mapping.sh`）

- RPP：`desired_linear_vel 0.25`；固定前视 `lookahead_dist 0.30`（速度自适应关闭）；
  `use_rotate_to_heading false`；`max_angular_accel 3.0`；approach 0.25/0.03。
- GoalChecker：`stateful true`、xy 0.10、yaw 0.45。
- Smac Hybrid：DUBIN、`minimum_turning_radius 0.10`、`allow_unknown true`、
  non_straight 2.0、cost 0.5、change 0.2、tolerance 0.05。
- 安全门：前向 0.20、全向 0.15、后方最小 0.20；倒车触发 0.22 / 停滞 0.45
  （需本次目标已行驶 >0.10 m）；每目标最多 2 次、累计 0.6 m；倒车速度 0.05。
- 桥：轮速 0.36、角速 **0.55**、MCU 状态超时 1.0 s、`max_age_s 5.0`
  （板端 `duplex_base_bridge.py` 上限已放宽到 6.0；`unified_sensor_core` 诊断流
  用 `max(2.5, max_age_s)`）。
- 时钟：`timed_protocol.py` 的未来时间容差 5 ms → **50 ms**（ntpd 校正不再打死桥）。

## 已知问题 / 下一步

1. 冻结地图是单视点 360° 形状，墙体后有灰色未知；物理清障后地图不会更新，
   需要重扫再冻结。点目标以 `map_shape.png` 的白色/绿色为准（控制台地图把未知
   显示成了自由，因为 `free_thresh 0.25`）。
2. 转弯速度 0.55 已写入，但**尚未实车验证**；下次冻结后先试一个 90° 左右的转弯。
3. 若 Smac 仍 no-path：可换回 NavFn（网格可达强）或换“接近方向更宽”的目标。
4. 只允许一个 `nav_manager`；多发布者会触发桥 `MULTIPLE_COMMAND_PUBLISHERS`
   并导致“enable refused”。
5. 桥的 USB 串口曾因供电/接触在行驶中重枚举（`TX_FAILURE`、dmesg 可见）：
   满电、短而固定的 USB 线、不要经 hub。
6. 起步加速约 1.5 s；若要更快，需要从电机/PWM/电池侧查，不是控制器参数能解决。

## 下次开机流程

1. 上电，等 NTP 收敛（`robot_clock.status()` ready）。
2. `bash /home/sunrise/console_stack/start_mapping.sh`（建图-only）。
3. 控制台 Ctrl+F5 → 原地扫描 → 看 `/map_live` / `map_shape` 的覆盖。
4. 点 **冻结地图（定位导航）** → 自动起 AMCL + Nav2。
5. 使能 → 点可达区目标；先验证直线、再验证转弯（0.55）。

## 证据

`stage4/results/2026-11-27-console-nav/`：
- `chassis_straight.json` / `chassis_straight2.json`：纯底盘直行
- `straight_diag*.json`：Nav2 直线（含失败）
- `map_shape.png`：地图形状 + 可达区
- `frozen_map.yaml/pgm`、`preflight*.json`、`drive-once-*`、`nav-live-*.log`
