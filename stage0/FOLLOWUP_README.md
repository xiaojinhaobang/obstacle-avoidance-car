# 阶段0：1456同步与重启后静止复查

1456固件已烧录，主机隔离候选目录两份YAML的CPR已同步为1456。每份修改前有`.pre-cpr1456-*`备份；逐值比较确认其他字段保持原样。原有ROS包未改。

## 复现与依赖

本地入口`.connection/cpr1456_static_ros.py`读取同目录`cpr1456_static_ros_remote.py`，通过已有SSH别名`rdkx5`执行隔离检查。依赖本地Python/OpenSSH、板端已有ROS Humble/rclpy/sensor_msgs、pyserial、PyYAML及`/root/navigation_validation/stage0`已有工具；无需新装包。

保持车体静止、串口与`/imu/data_raw`无人占用时，在工作区执行：

```powershell
python .connection/cpr1456_static_ros.py
```

入口创建临时只读订阅和有界IMU候选发布进程；5秒基线后采集10秒，不发布TF、不发送电机指令，结束时退出并释放串口。

检查本地`.connection/logs/2026-11-16-cpr1456-static-ros.json`，正常应为`pass=true`、`reader_fault=null`、时间戳严格递增、Z均值绝对值<0.02deg/s、编码器静止零计数且无缺序、`serial_owners_after`为空。本次为973条消息/97.3056Hz、Z均值-0.003306deg/s，PASS。只证明本次10秒静止窗口。

遇到串口或话题占用，不抢占进程；时钟未就绪则保留日志并核对ntpd；零偏/时序门禁失败不改阈值、不自动重刷或重估补偿。入口输出不是运动或导航验收结果。

## 找回的尺寸与剩余项

旧聊天中用户已确认驱动轮中心距11cm，整车外廓宽14.3cm、长22.5cm。候选`track_m=0.11`已经相符，无需重复量。来源和用户原文见`.connection/logs/2026-11-16-user-geometry-history.json`。

用户现已确认轮胎标称直径67mm，两份本地与主机候选配置半径均更新为0.0335m，轮距保持0.11m。旧URDF视觉参数65mm/117mm作为旧模型保留，未宣称模型已同步；不把标称尺寸当有效地面标定。物理左右通道/方向现已通过架空单轮检查并由用户确认，见`.connection/logs/2026-11-16-encoder-channel-summary.json`。有效地面几何仍待后续标定，整圈CPR实测已按用户要求跳过。仍在阶段0，未启EKF/Nav2。
