# ICM-40607原始数据候选（2026-11-15）

状态：2026-11-15已获授权烧录，芯片身份、真实IMU与ROS话题验证通过；尚未做轴向/零偏标定或接入导航融合。

## 身份与连线证据
用户实物为STM32F103RCT6、YAHBOOM YB-MSA02-V1.0。板载ICM-40607已内部接线：PB10 SCL、PB11 SDA，I2C7位地址0x68（AD0下拉）。原USART3蓝牙初始化会冲突，候选已禁用；原MPU6050 PB14/PB15初始化移除。
官方证据：tmp/pdfs/imu-pins/official-read-imu.pdf，第1页原理图、第2页GPIO；用户ICM-40607.pdf DS-000240 Rev1.7第68–70、80页寄存器。

## STM32候选
firmware_work/icm40607_raw；Keil MiniBalance/STM32F103RC，工程配置未修改。
- WHO_AM_I 0x75必须返回0x38才允许写配置；识别失败不输出伪IMU样本。
- 原始传感器100Hz、加速度±2g、陀螺仪±500dps；先回读配置，再允许采样。配置不匹配、连续读失败、无新数据超时均停止IMU输出并按1秒间隔重新识别。
- GPIO开漏，ACK/时钟拉伸有界；软I2C和UART发送在主循环，原5ms控制ISR只更新时间并提交20Hz轮速快照。前台延迟时快照保留最新值，可能丢中间轮速；上板需复测频率/控制周期。
- 旧轮速帧ID0x02保留；0x03=三轴加速度、0x04=三轴角速度，均6字节signed little endian。
- 0x09每秒诊断，payload=[WHOAMI,status,address,Car_Num,gyro_cfg,accel_cfg]。status0离线/身份不匹配、1配置ready、2读错/超时、3回读不符。ready不等于标定通过。
- 为保持单一发送者，主循环改为轮询遥测，不循环刷新旧OLED界面。PID、电机、编码器实现与已验证版本字节一致；控制计时器改为初始化末尾启动。
- HEX: firmware_work/icm40607_raw/Output/MiniBalance.hex；SHA256见.connection/logs/2026-11-15-imu-artifacts.json。
- 保留旧版本firmware_work/uart2_clean/Output/MiniBalance.hex；尚未烧录新版本。

## ROS候选
本地navigation_work/imu_originbot_base；板端独立/root/imu_integration_ws，原/root/originbot-main未替换。
新launch为icm40607_raw.launch.py；加载原overlay后再source /root/imu_integration_ws/install/setup.bash。
启动：ros2 launch originbot_base icm40607_raw.launch.py
底盘命令隔离到/cmd_vel_imu_commissioning；不要发布该话题。pub_odom=false，不产生重复TF。
发布/imu/data_raw，frame_id=icm40607_link，尚未确认安装轴向/外参，因此不广播此frame的TF或用于导航。
仅接收新鲜的加速度+角速度配对；不发送旧协议的“IMU校准成功”命令。无姿态输出，orientation_covariance[0]=-1；协方差暂为原工程预设值，不是实测噪声。
原默认use_imu=false保留；只有新launch显式use_imu=true、imu_raw_mode=true、量程2g/500dps。

## 验证范围
- Keil全量编译0错69警告；最终增量0错3警告（旧文件末尾换行等）。第一次沙箱启动ARMCC失败，授权范围内重试工具执行后通过。
- ROS独立包colcon通过，系统库mtime超前导致Clock skew警告；不改板上时钟，实际新二进制虚拟串口测试通过。
- 8项C逻辑测试：signed打包/校验、错ID无配置写/无数据、读失败+恢复、dataready超时、配置回读错、无效样本过滤、wheel快照/IRQ、计时回绕。实际GPIO/I2C电气行为被mock，不代表实物通信/时序通过。
- ROS虚拟串口：gyro单独不发布、过期加速度拒绝、坏校验拒绝，6条有效消息。测试[-1g,+0.5g,+1g]和约-90deg/s换算正确，无姿态标志正确，节点退出0。
证据：.connection/logs/2026-11-15-imu-host-tests.log、2026-11-15-imu-ros-pty.json；固件build日志在firmware_work/icm40607_build_logs。

## 下一步与回退
需单独获得新HEX烧录授权、接好ST-Link，静止读取WHOAMI/车型/原始数据；不发运动命令。确认样本率、静止重力/零偏、人工转动时Z轴符号/角度后才考虑融合与低速转角控制。
不能把代码支持或模拟测试当作硬件已启用，更不能声称90度转向问题已修复。

## 本次实物结果
WHOAMI0x38、status1；raw约98.52Hz，wheel20.005Hz，ROS实物最终复测975条/10秒、未知帧错误0、退出0。测试完成节点已停止。
诊断当前Car_Num=4无效（差速应0），原程序落入大履带参数；这是后续必须修复的问题，本次未改车型。
详细证据.connection/logs/2026-11-15-imu-hardware-raw.json、2026-11-15-imu-final-live.json。

## 静止零偏补偿（2026-11-15）
30秒2942组静止数据得到gyro零偏[0.006691033825095071,-0.013402887740289334,0.004186739074685753]rad/s。
使用同一overlay下 `ros2 launch originbot_base icm40607_calibrated.launch.py` 加载实测参数。原icm40607_raw入口仍不扣零偏；默认原导航不受影响。
独立20秒复测Z残余约0.00165deg/s，轮速全0、退出0；不代表长期漂移或转角已经准确。
未补偿加速度重力、未标定加速度尺度、未确认外参/轴向，不接入导航控制。温度/安装改变后应重新静止采样验证。
