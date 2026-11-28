# 探测补齐结果与待确认改动

当前未进入阶段0。实车事实：config/robot_facts.yaml；未生成EKF/Nav2阶段配置。

## 依赖与复现
本机依赖：Python3、PyYAML、Windows OpenSSH。板端已有：Humble rclpy/ros2cli、tf2_tools、robot_state_publisher、joint_state_publisher、bluesea2、originbot_base、slam_toolbox、Nav2/RPP。
robot_localization安装未完成：旧包404已通过刷新现有ROS索引解决，但后续下载太慢、PC HTTPS证书不匹配，HTTP有界尝试超时；已按三次失败规则停止进一步尝试。没有更换源或关闭TLS校验。

在工作区PowerShell复现只读配置探测：
```powershell
python .connection/probe_robot_facts.py
```
经用户已确认的临时隔离实测：
```powershell
python .connection/probe_live_facts.py
python .connection/probe_tf_only.py
```
传感器脚本临时追加雷达网口IP，不更改原节点源码/配置文件；不启动导航/EKF/建图，不创建速度发布者；finally停止本次进程。

验证命令：
```powershell
python -c "import yaml; f=yaml.safe_load(open('config/robot_facts.yaml',encoding='utf-8')); print(f['snapshot_status']); print({k:v['frequency_hz'] for k,v in f['topics'].items()}); print(f['stage_gate'])"
```
正常预期：odom约20Hz、imu约98Hz、scan约15Hz，时间戳非零且递增，速度发布者0。当前stage_0_allowed必须仍为false（等待用户裁决）。
异常排查：SSH失败先检查热点/IP；串口occupied不抢占；radar unreachable检查供电/网线和192.168.158.15/24；TF缺失先检查rsp参数YAML及node info；不要用命令行长XML传robot_description；本机Humble TF订阅callback只用单参数。

## 必须由用户确认的节点/协议改动
1. 原里程计/root/imu_integration_ws/src/originbot_base/src/originbot_base.cpp内odom_publisher()的1e-9协方差：阶段0保持原节点只检查并判不合格；修改或外部适配方案另行确认。保守初始权重也不能冒充标定结果。
2. base坐标树：当前URDF以base_footprint为根；若严格使用odom->base_link，需明确由EKF唯一发布，并调整base_footprint与base_link父子关系，避免base_link双父。需要变更原URDF/启动参数，暂未实施。
3. IMU静态外参：实际frame为icm40607_link，现有URDF只有imu_link。阶段0确认完整轴向及安装位置后补变换；不能直接把现有imu_link外参当成已验证值。
4. MCU增量协议：现有宿主驱动解码左右轮速度(mm/s)，不是编码器计数增量。按用户约定需MCU增加实际编码器增量/采样序列并配套宿主解码，统一主机时间戳；保留原MCU轮速闭环。此改动需详细接口方案和单独烧录授权，暂未实施。
5. 几何初值：URDF轮径0.065m、轮距0.117m；宿主驱动轮距0.11m。阶段0需独立距离/转角参考，不能仅用/odom标定由同一编码器生成的/odom，亦不能只靠转圈同时唯一求出左右轮径与轮距。

## 后续门禁
先由用户裁决上述冲突，再确认阶段0计划；阶段0IMU判定未通过不得接入EKF。robot_localization必须在阶段1前实际安装验证。当前没有任何新增运动授权。
