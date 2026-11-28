# 阶段0统一传感器接口

隔离候选：一个只读串口进程同时发布编码器里程计、带MCU计时的原始IMU、车体Z角速度及状态。原MCU固件、originbot_base、旧reader/观察工具、既有launch和模型均保留；没有自启服务、运动命令或TF输出。本轮未启EKF。

## 文件与依赖

- `encoder_velocity.py`：使用0A的5ms周期数计算速度，检查序号、重启和间隔；原始轮增量用于弧线积分。
- `unified_sensor_core.py`：统一0A/0B与0C/03/04解析、双时间映射、静止启动门禁、故障锁存。
- `unified_sensor_reader.py`：ROS接收入口，唯一串口所有者及输出发布者检查。
- `sensor_interfaces.yaml`：由规范事实和已验证预热bias候选生成的真实参数，含来源哈希；1456计数/圈、半径0.0335m、轮距0.11m。
- 复用`protocol.py`、`timed_protocol.py`、`robot_clock.py`、`body_yaw_math.py`。直接复用Z转换数学，原`body_yaw.py`不要与新入口同时运行。

板端独立目录：`/root/navigation_validation/stage0/unified_candidate`，现有Python3.10、ROS Humble、rclpy/nav_msgs/sensor_msgs/std_msgs、pyserial、PyYAML即可，无新增安装。

## 启动与验证

车体静止，原串口驱动及相同话题的发布者已退出时运行：

```bash
source /opt/ros/humble/setup.bash
python3 /root/navigation_validation/stage0/unified_candidate/unified_sensor_reader.py --seconds 20 --clock-timeout 30 --report /root/navigation_validation/logs/unified-manual.json --ros-args --params-file /root/navigation_validation/stage0/unified_candidate/sensor_interfaces.yaml
```

启动先等待NTP及稳定系统时钟，再检查2秒发布者发现、打开一次串口、采集3秒静止基线。20秒采集时限包括基线，不包括前面的时钟等待和发现；5..120秒有界运行，退出即关闭串口。状态为READY后才开始发布有效传感器消息，不用零值替代未就绪或故障。

工作区可用已交付的本地验证入口，自动订阅、核对并清理：

```powershell
python .connection/unified_live.py
```

报告：`.connection/logs/2026-11-16-unified-live.json`，包含唯一发布者、时间戳连续、raw/body对应、静止编码器、Z零偏及串口释放检查。新一次运行会更新该固定本地摘要；板端每次结果使用唯一前缀保留。

```bash
ros2 topic echo /stage0/status --once
ros2 topic hz /odom
ros2 topic hz /imu/data
```

以上topic命令仅在有界接收器正在运行时查看，进程结束后没有常驻发布者。

## 输出约定

| 话题 | 类型 | frame | 内容 |
|---|---|---|---|
| `/odom` | nav_msgs/msg/Odometry | odom → base_link（消息字段，不发布TF） | 编码器原始积分位姿、vx/wz，约20Hz |
| `/imu/data_raw` | sensor_msgs/msg/Imu | icm40607_link | 完整MCU计时组，补偿陀螺、原始加速度，姿态不可用，约98Hz |
| `/imu/data` | sensor_msgs/msg/Imu | base_link | 保留raw的stamp与Z，只有Z角速度有效，姿态/线加速度covariance[0]=-1 |
| `/stage0/status` | std_msgs/msg/String | — | READY/首个锁存故障、计数、零偏、时间语义与fusion_ready=false |

## 时间与协方差的实际范围

编码器速度dt仅为`ticks×0.005s`，批量到达不再改变轮速。编码器相对区间结束时间、IMU相对读取时间分别用既有HostClock在静止基线内建立最早到达偏移，再冻结；不能把0A当作带绝对MCU时间的消息，初始相位、单向传输延迟与时钟漂移不确定性仍保留。IMU时间是I2C读取开始，不是ADC内部采样时刻；不声称两路完全硬件同步。

3秒、至少30个编码器区间/200个IMU组是启动完整性策略，非精度认证。沿用Z均值<0.02deg/s、消息过期0.5秒、未来映射5ms、主机时钟跳变50ms等既有门限；缺任何一类数据、重启/缺序/溢出/上线状态不符、运行期重新失步均锁存并退出，不自动重锚掩盖故障。

未观测Odometry量与尚未知的轮速动态不确定性继续采用事实文件的1e6未知标记。vx/wz另加由单计数端点量化推导的下界：`var(vx)=(stepL²+stepR²)/(24dt²)`、`var(wz)=(stepL²+stepR²)/(6track²dt²)`；这是量化模型，不是地面打滑或轮径误差实测。IMU Z继续沿用0.02rad²/s²保守预设，不据此声称融合权重合理。

因此`fusion_ready=false`是明确范围标记；本轮完成接口验证，未完成动态协方差定权、有效地面几何或<2°导航精度认证。后续若启用融合，须单独确认有效轴的权重方案；不会暗中要求重复整圈或直线试验。

## 软件验证与异常处理

```powershell
python stage0/test_unified_sensor.py
python stage0/test_timed_protocol.py
python stage0/test_body_yaw_math.py
python .connection/unified_fixture.py
```

前三项共31项通过。虚拟串口5场景通过：正常批量数据速度不失真；编码器缺序、运行期坏包、IMU离线及重复发布者按预期拒绝，全部退出释放虚拟串口，未打开真实USB串口。

正常实车静止报告应为`pass=true`、`reader_status.fault=null`，三个传感器话题均连续，发布者仅stage0_unified_sensor_reader，body/raw的stamp及Z一致，末尾串口无人占用。若基线不静止/零偏超限，不发有效测量；串口或话题已占用则不抢占。时钟未就绪查ntpd；链路/序号错误保留报告并停止，不放宽门限或回退旧速度帧。

旧底盘驱动同时承担串口收发，不能和这个只读接收器同时占用串口。未来运动控制与融合观测共存仍需独立设计单串口收发所有权，本轮不偷偷迁移电机控制到新节点。
