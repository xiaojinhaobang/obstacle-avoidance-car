# 阶段0：IMU相对计时候选交付

状态：已烧录Verify OK；再次重新上电后IMU恢复，计时链路与Z零偏已通过本轮60秒实车静止验证。左右转角比例/TF/地面标定未通过，阶段0整体尚未验收。仅修复IMU记录/候选IMU话题时间链路，不修改原里程计节点，不启用EKF，不融合线加速度，不发送电机命令。

## 文件与依赖

Windows工作区：`C:/Users/金洲毅/Documents/ChatGPT/ros小车`。

- `firmware_work/stage0_imu_timed/`：完整Keil候选，Target `MiniBalance`；唯一修改的MCU源码为`User/HARDWARE/usartx/usartx.c`。完整差异`firmware_work/stage0_imu_timed.patch`。
- `stage0/timed_protocol.py`：组配对、序号/启动/回绕检查、MCU时间解算、主控ROS时间映射及角度积分。
- `stage0/timed_yaw_observe.py`：只读接收与可选`--ros` IMU发布；真实串口独占、话题发布权检查；不发布odom、TF或速度命令。不能和原串口驱动同时运行。
- `stage0/timed_candidate_facts.yaml`：从规范快照派生的独立候选，选择已通过独立复验的预热零偏；未更改原ROS补偿或规范快照中的原零偏。
- `stage0/test_timed_protocol.py`、`stage0/timed_pty_test.py`、`firmware_work/tests/imu_timed_host.c`：协议/时间映射、ROS虚拟串口、MCU实际函数host验证。

Windows依赖：现有Python3/PyYAML及Keil/ARMCC，`D:/Keil51/Keil5 C51/UV4/UV4.exe`。
板端依赖：已实测ROS Humble、Python3.10、rclpy、sensor_msgs、pyserial、PyYAML；C host测试用gcc。无新增安装；robot_localization本次不需要，仍未进入EKF阶段。

## 协议与计时含义

帧格式沿用`55 ID 06 payload[6] sum(payload)%256 BB`。每组依序发送`0C`元信息、`03`加速度、`04`角速度。
`0C`载荷为uint32 LE相对读取时刻us、uint16 LE标记：低15位为seq，高位为MCU启动后第一组标记。boot标记不会在序号自然回绕时重现。原`0A/0B/09`不变。

复用原TIM5（72MHz计时器时钟、PSC=71、ARR=4999）及现有5ms计数，IRQ短临界区只读`CNT/UIF`获得1us分辨率相对时刻，不修改TIM5配置或控制ISR。元信息取于I2C读取数据前；这是MCU读取时刻，不宣称是芯片ADC内部采样时刻。TIM5中断被长时间屏蔽导致漏周期的风险仍需实车验证。

主控用初始化阶段的最小到达偏移建立单调时间原点，再映射主控系统时钟生成ROS header.stamp；积分只用相邻MCU时刻差。每组dt实测，禁止按固定100Hz补样。偏移在READY后冻结，初始单向传输偏移未知；没有温度/振荡器漂移补偿，不承诺绝对时钟同步精度。

门禁：真实MCU组间隔必须`0<dt<50ms`；样本映射年龄>500ms、未来映射超5ms、主控墙钟跳变超50ms、组缺失/丢序号/重启都拒绝。后两项为明确的本候选时钟保护策略，不是传感器规格。host接收间隔单独记录，不再冒充采样间隔。

## 已完成验证与复现命令

工作区PowerShell：
```powershell
python stage0/test_protocol.py
python stage0/test_timed_protocol.py
python -m py_compile stage0/timed_protocol.py stage0/timed_yaw_observe.py stage0/timed_pty_test.py
```
预期分别13项、14项`OK`，语法检查无输出。

板端root shell，以下测试只访问PTY：
```bash
source /opt/ros/humble/setup.bash
cd /root/navigation_validation
gcc -std=c99 -Wall -Wextra -Werror firmware_work/tests/imu_timed_host.c -o /tmp/imu_timed_host
/tmp/imu_timed_host
ROS_DOMAIN_ID=217 python3 stage0/timed_pty_test.py --facts logs/2026-11-16-warm-bias-candidate-facts.yaml --report logs/2026-11-16-timed-pty.json
```
预期8项C `PASS`；6个PTY `passed=true`，每项`serial_bytes_written=0`、`real_hardware_accessed=false`。正常/延迟两项fault=null，ROS时间戳按MCU测得的10ms测试间隔递增；丢包/重启/过期/旧格式各为预期拒绝。

实测延迟案例最大接收间隔160.800ms，正确识别积压后生成递增ROS时间戳并完成积分；这只是合成输入软件验证，不是实车转角精度验收。

证据：`.connection/logs/2026-11-16-timed-pty.json`、`timed-pty-2026-11-16/`各场景原始报告、`2026-11-16-imu-timed-host.log`、`2026-11-16-timed-candidate-identity.json`。
Keil全量构建0错误69警告：`firmware_work/stage0_imu_timed_build_logs/MiniBalance-MiniBalance-rebuild.log`。
候选HEX SHA256：`e43f11c13fa0298df4be1288b3a97ce006c716547e2c802b656e972c4719e41a`。

## 实车启动入口（新的烧录另行确认后才执行）

当前实车固件仍是`stage0_encoder_delta`，没有0C；新接收器会明确拒绝旧格式，不应现在用真实串口尝试跑通。
新候选烧录并确认身份恢复后，先保持静止，确认无人占串口、没有其他IMU发布者：
```bash
source /opt/ros/humble/setup.bash
fuser /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
python3 /root/navigation_validation/stage0/timed_yaw_observe.py --facts /root/navigation_validation/stage0/timed_candidate_facts.yaml --output-prefix /root/navigation_validation/logs/2026-11-16-timed-static01 --seconds 60 --ros
```
fuser正常应无占用PID；本次先5秒静止检查，随后60秒采集。预期READY_ZERO、fault=null、无数据序号/计时/新鲜度故障、发布频率接近本轮实测值；新固件频率必须重新测量，不能沿用旧98Hz作验收结论。

验证命令：
```bash
python3 -c 'import json; d=json.load(open("/root/navigation_validation/logs/2026-11-16-timed-static01-result.json")); print({k:d[k] for k in ["state","fault","angle_z_deg","published_imu","max_host_arrival_gap_s","max_mapped_age_s"]})'
```
手动转向必须用户准备好、收到READY后才开始，使用新输出前缀；不要在后台记录结束后转动。操作完成可用同前缀`-stop`文件提前结束观察，再保存参考端点。没有电机运动授权。

## 异常与回退

`NO_IMU_TIME_METADATA`：实际运行固件不是本候选或配对帧缺失，检查新HEX/元信息，不回退假定100Hz。
`MCU_IMU_READ_INTERVAL_INVALID`/`IMU_SEQUENCE_GAP`：检查原始chunk、seq、tick，不能扩大门限或补猜角度。
`STALE`/`CLOCK_STEP`/`DRIFT_OR_FUTURE`：数据过期或时间映射不可靠，停止该轮记录，保留日志；不自动重锚原点掩盖故障。
烧录后WHOAMI=0/status0：当前已知热复位恢复问题尚未解决；请用户完整断电上电后只读检查，不能自动反复刷写/复位。
串口占用或IMU同话题已有发布者：拒绝运行，先确认实际拥有者，不抢占或杀未知进程。

原固件`firmware_work/stage0_encoder_delta/Output/MiniBalance.hex`及原接收器均保留；回退烧录也须明确授权。MCU timer/控制/PWM源码未修改，但真实IRQ时序、ADC读取延迟、角度比例、TF及地面标定未验收，阶段0仍不能PASS，不能接EKF。

## 最新实车状态
计时固件已获授权并烧录，Keil Verify OK；5秒诊断WHOAMI=0/status0，无IMU/计时元信息，增量100帧。静止60秒验证未执行，先请用户完整冷启动后再检查，不反复刷写。证据.connection/logs/2026-11-16-timed-flash-result.json。上文“未烧录/烧录另行确认”保留为交付时历史门禁，本次授权已满足；后续任何新版本仍另确认。

## 最新恢复与静止验证（覆盖前述离线状态）
16:33:03重新上电后身份0x38/status1、0C元信息恢复。随后60秒5870条真实ROS IMU、97.848Hz，stamp递增，observer fault=null；host实际89.021ms积压未中断积分，MCU组间约9.154–20.748ms。Z残余-0.00551752deg/s通过0.02门限；积分漂移约-0.32968度/60秒，不作为odom漂移结果。原始编码器计数均0、序号连续。证据.connection/logs/2026-11-16-timed-static02-summary.json。X/Y偏置不在当前Z融合验收范围，未宣称三轴通过。观察进程已退出，下一步用户准备后才做新版手动左右转，不用旧host-dt观察器；不发电机命令、不启EKF。

## 纯角度诊断与开机日期跳变
2026-11-16右转记录在动作前因2000年->2026年日期跳变退出；RTC仍2000年、系统未报告NTP同步，根因尚未处理。不要把故障前-0.227度当转角。
只测人工角度时可用新增--angle-only：相对MCU计时+主控monotonic校验，不发布任何ROS消息/时间戳；与--ros互斥。原--ros墙钟门禁不变。此模式不是ROS时钟同步修复，也不能据此进入EKF。
用户准备好后才运行（新的输出前缀）：
```bash
python3 -u /root/navigation_validation/stage0/timed_yaw_observe.py --facts /root/navigation_validation/stage0/timed_candidate_facts.yaml --output-prefix /root/navigation_validation/logs/2026-11-16-angle-right02 --seconds 180 --angle-only
```
预期READY_ZERO后再提示人工转动；停止后result中angle_only=true、published_imu=0、fault=null。seq/配对/MCU间隔/过期/monotonic漂移检查保留，异常仍停止，不补样。
模拟测试.connection/logs/2026-11-16-angle-clock-pty.json三项通过；复现源.connection/angle_clock_pty_check_source.py。候选在实车尚未用本模式完成转角验证。

## 右转只测角度实车结果
angle-right02完整记录到-89.94244764度，fault=null、discard0，序号连续且MCU间隔门禁通过；右转负号和本次人工90度参考基本检查PASS。人工参考不确定度未量测，不作为导航<2度认证，不据单次结果收紧权重或改比例。原始/终点/总结见.connection/logs/2026-11-16-angle-right02-{result,endpoint,summary}.json。只测角度不代表ROS时钟/TF/整体阶段0通过；观察已停止。
