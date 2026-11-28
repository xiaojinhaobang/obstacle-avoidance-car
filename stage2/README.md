# 阶段 2 建图候选

- IMU 暂缓期间，`wheel_odom.py` 独占串口读取 MCU `0x0A` 增量，沿用板端底盘配置的轮径、轮距和 CPR，输出 `/stage2/wheel_odom` 及 `odom → base_link`。它没有电机命令接口。
- 恢复 IMU 融合时，改用串口桥、方差适配器和 EKF，`odom → base_link` 改由 EKF 发布。两种里程计入口互斥。
- 机器人静态模型发布 `base_link → laser_link`，沿用现有位置 x=0.035m、z=0.0865m、yaw=0。用户确认安装朝向正确且变换方向已在地瓜派旧工程中验证。SLAM Toolbox 使用 `/scan`，唯一发布 `map → odom`。不得同时启动原底盘里程计 TF 或其他建图/定位节点。
- slam_candidate.yaml 复制板端原有配置；base_frame 为 `base_footprint`，经现有静态TF连接 base_link。EKF 配置是阶段1候选副本，仅改变 publish_tf。
- 雷达配置为 LDS50C-E `192.168.158.98`，UDP 端口 6543、本机端口 6668。2026-11-19 上电后恢复 eth0 临时地址 `192.168.158.15/24`，确认 `/scan` 为 15.13 Hz，详见项目 CURRENT.md。重启后复核地址。
- 板端运行 `bash /home/sunrise/stage2_mapping/run_mapping_check.sh` 可复现静止检查。脚本运行在仅本机可见的 ROS 域 91，记录报告并退出；依赖现有雷达网段、板端时间同步和可用串口。
- 在同一命令末尾加 `80` 可采集 80 秒手推地图。启动时保持静止，看到 `READY` 后再推动。退出时记录初始和结束 PGM/YAML 地图、编码器轨迹及报告。
- 2026-11-19 真实编码器加真实雷达的静止检查通过。85 帧激光按各自时间戳查到里程计变换，`map → odom → base_link → laser_link` 可查询，`/map` 为 36×68 栅格，分辨率 5 cm。报告 `/home/sunrise/stage2-map-check-6LDdjP/report.json`。下一步验证移动过程中地图能否增长与对齐。
