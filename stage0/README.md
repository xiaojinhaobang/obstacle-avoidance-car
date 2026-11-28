# 阶段0：IMU计时候选软件验证PASS，未烧录

最新计时修复交付见stage0/TIMED_README.md；相对采样计时、8项MCU逻辑/6项ROS PTY验证通过，尚未烧录。下文旧版本记录保留作历史。

当前判定：协议、MCU队列、SE(2)、URDF单元检查及4项ROS虚拟串口场景通过。2026-11-15用户授权继续时间戳排查后修复初始化门禁；2026-11-16用户授权烧录，Keil日志已确认Programming Done / Verify OK / Application running。原ROS包与URDF未替换，未发运动指令，阶段0整体尚未通过。

## 完整文件与用途
- `firmware_work/stage0_encoder_delta/`：完整Keil候选工程，`Output/MiniBalance.hex`已于2026-11-16授权下载并校验；原`firmware_work/icm40607_diff`保留为回退版本。
- `firmware_work/stage0_encoder_delta.patch`：相对已验证固件的完整差异；仅控制ISR提交增量与UART帧构造改变，电机PID/PWM/编码器底层驱动保持原样。
- `stage0/protocol.py`：11字节帧解析、signed LE16增量、序号/重启/时序门禁、SE(2)精确弧线积分。
- `stage0/reader.py`：只读串口ROS接收节点；没有串口write路径或速度订阅；旧速度协议不回退推算，新协议缺失会FAIL。
- `stage0/imu_validate.py`：静止/转动检查，输出可接入/不可接入及阈值来源；外参未验证或缺少转动证据时不可接入。
- `stage0/calibrate_ground.py`：用独立距离/真实转角和增量记录反算尺度与有效轮距；未物理验证计数/圈会拒绝输出轮径，不以odom标定自己。
- `stage0/robot_stage0.urdf`：base_link为根的候选树，反向保留base_footprint已存在的0.0285m固定偏移；不伪造icm40607_link外参。
- `stage0/test_protocol.py`：13项协议/SE(2)/URDF及初始化时序测试。
- `config/robot_facts.yaml`：实时快照与候选初值；候选不得当作实测标定结果。
- `stage0/validation_status.json`：本次构建、测试和禁止激活状态。

## 协议（2026-11-16已烧录，实车验收待完成）
`55 ID 06 payload[6] checksum BB`，校验为payload六字节和的低8位。
ID0A payload：左增量int16LE、右增量int16LE、uint8序号、flags；flags低7位为实际累计的5ms采样tick数，bit7为本次MCU启动首包。ID0B为计数/周期溢出故障。原IMU03/04及诊断09保留。
前台延迟时累计增量与tick，不用“最新值覆盖”丢计数；超过可表示范围明确报错。下位机不生成ROS时间戳。
主控以接收时刻打时间戳并比较MCU周期。实测发送间隔50.873ms，启动缓存导致相邻读取间隔13.645ms（两包延迟45.689ms与8.467ms），触发原时序门禁。修复为先连续验证3个有效间隔，再建立odom原点；此前增量不积分，报告保留initialization_frames和excluded_initialization_counts。运行期序号、重启及0.5<host_dt/MCU_dt<2门禁保持不变，故障锁存。3个间隔是初始化策略，不是传感器精度指标。
启动时必须静止，看到ENCODER_TIMEBASE_READY后才能开始后续获准测试；初始化之前的运动不计入轨迹。当前时间戳是主控接收时间，尚未证明真实硬件采样时刻精度，不能宣称完成传感器时钟同步。

## 依赖
Windows：Python3、PyYAML、OpenSSH、已配置Keil/ARMCC。
板端：ROS Humble、rclpy、nav_msgs、sensor_msgs、std_msgs、geometry_msgs、tf2_ros、PyYAML、pyserial；已在当前系统使用。`robot_localization`仍未安装，它不用于本次阶段0候选，不允许进入阶段1。

## 可运行的离线检查
工作区PowerShell：
```powershell
python stage0/test_protocol.py
python -m py_compile stage0/protocol.py stage0/reader.py stage0/imu_validate.py stage0/calibrate_ground.py
```
预期：`Ran 13 tests ... OK`，语法检查无输出。
实际MCU队列逻辑测试源码：`firmware_work/tests/encoder_delta_host.c`；记录：`.connection/logs/2026-11-15-stage0-mcu-host-tests.log`，预期5项PASS。

ROS虚拟串口复现（不连接真实电机）：
```powershell
python .connection/stage0_reader_pty_test.py
python .connection/stage0_normal_test.py
python .connection/stage0_reboot_test.py
python .connection/stage0_runtime_timing_test.py
```
预期四项passed=true、serial_bytes_written=0、real_hardware_accessed=false。正常流latched_fault=null；丢包、MCU重启、运行期时间异常分别锁存对应首错，属于预期拒绝。各脚本将记录写入本地.connection/logs/2026-11-15-stage0-reader-*.json；板端/tmp/stage0_pty_reader.log只保留最后一项。测试必须串行执行。

## 只读启动命令（需串口独占且没有同话题发布者）
候选暂存板端`/root/navigation_validation/stage0`，不是现有ROS包的替换。
```bash
source /opt/ros/humble/setup.bash
cd /root/navigation_validation
mkdir -p logs
python3 stage0/reader.py --facts config/robot_facts.yaml --seconds 60 --report logs/stationary60.json
```
此命令不发布TF，也不发送电机命令。新固件应产生ID0A；若报告NO_INCREMENT_PROTOCOL，应检查实际固件、串口和接线，不回退伪增量。采集期间静止至READY；运动测试仍需另行明确授权。

## 验证节点入口（不生成运动）
```bash
python3 stage0/imu_validate.py --facts config/robot_facts.yaml --mode stationary --seconds 60 --output logs/imu_stationary.json
```
预期判据：偏置每轴<0.02deg/s（用户要求）、时间戳连续、静止odom不漂；RMS0.5deg/s、重力轴5deg、转动比例±20%是明示的初筛策略，不是传感器实测规格或精度验收标准。缺IMU->base TF、外参未验证或转动测试未做，输出必须是`不可接入`，不得进EKF。

## 地面标定入口与阻塞
`python3 stage0/calibrate_ground.py --help`列出完整输入接口。需要独立的直线距离、CW/CCW真实转角和对应增量记录；不是让用户填写机器人未知参数。
用户已接受MG513XP28霍尔版厂家标称1456计数/圈并跳过实测；1456固件已烧录，主机两份隔离候选配置已同步，详见ENCODER_README.md与FOLLOWUP_README.md。该值不是物理标定，轮径/轮距仍待地面标定。

## 异常排查与下一步
启动一直INITIALIZING_TIMEBASE：查看报告timing_trace中的seq、ticks、host_stamp和批次边界，确认连续3个有效间隔；不要放宽阈值。运行期时序错误：检查串口积压、CPU调度、主控时钟跳变和MCU tick；当前策略保守拒绝，尚不能区分所有原因。
重启/丢包/溢出故障：先调查对应标记与原始记录，排除原因后重启只读采集建立新原点，不自动恢复旧轨迹。完整诊断与修复结论见.connection/logs/2026-11-15-stage0-timing-resolution.json。
原IMU安装外参、原odom1e-9、增量协议切换、独占TF发布等门禁均未验收完成。此交付不是阶段0 PASS，更不是可直接导航版本。

## 2026-11-16实车结果
Keil下载Verify OK；60秒1192个有效增量样本，fault=null，位姿观测全零，dt39.639–60.043ms；不代表轮径/轮距已标定。IMU帧0，原始诊断WHOAMI=0x00/status=0，确认MCU未识别传感器，根因未定。请完整断电再上电后只读复测；不自动复位或再刷写。详见.connection/logs/2026-11-16-postflash-summary.json，阶段0仍FAIL。

## 冷启动复测结果
用户完整重新上电后WHOAMI=0x38/status=1，IMU恢复。65秒接收1293个odom样本、6364个IMU消息，reader fault=null。60秒静止验证的gyro均值为[+0.1146989,+0.0236962,-0.02781465]deg/s，三轴均超过用户0.02门限，不可接入EKF；静止odom变化0，未报时间戳连续性异常。外参与转动证据仍缺失。详见.connection/logs/2026-11-16-coldboot-summary.json。建议预热后独立测量/复验零偏，尚未更改补偿配置。

## 预热、估计与独立复验入口
完整脚本：`stage0/bias_retest.py`；依赖沿用本文件上文的ROS Humble/rclpy/pyserial/PyYAML及消息包，无新增安装。
板端保持静止、串口无人占用、原odom/IMU发布者不运行时执行（约220秒）：
```bash
source /opt/ros/humble/setup.bash
python3 /root/navigation_validation/stage0/bias_retest.py --facts /root/navigation_validation/config/robot_facts.yaml --output-prefix /root/navigation_validation/logs/2026-11-16-warm-bias
```
脚本读取120秒预热和30秒训练数据，检查编码器计数为0、IMU身份/速率/训练接收间隔，再生成独立的`-candidate-facts.yaml`。原facts与原ROS补偿不覆盖，仅候选接收进程使用新偏置；65秒接收与独立60秒ROS静止验证结束后退出。
验证命令：
```bash
cat /root/navigation_validation/logs/2026-11-16-warm-bias-summary.json
```
正常预期：`original_facts_unchanged=true`、`reader_fault=null`；`imu_validation.metrics.gyro_mean_deg_s`三轴绝对值均<0.02，且未出现GYRO_BIAS_EXCEEDS_0_02_DEG_S。外参和转动证据仍缺失时，整体pass仍必须false，不能据此进入EKF。只覆盖本次预热后的一个短期验证窗口，不证明温度全范围/跨重启稳定性。
异常：serial occupied/已有话题发布者时排查占用，不抢占；wheel movement时训练无效，重新保持静止；IMU识别或速率失败时查诊断帧；偏置复验超限时保留原配置、检查5秒分块均值与温漂，不用同一训练集自证通过。温度未上报，不能声称已完成温度补偿。

## 预热候选实测判定（2026-11-16）
30秒2952个训练样本；独立60秒残余X/Y/Z=[+0.00100743,-0.00137593,-0.00131333]deg/s，均<0.02，零偏子项PASS。RMS=[0.047017,0.034258,0.103540]deg/s；odom静止变化0，reader fault=null。原补偿与原facts在实验期间哈希不变，候选未推广；规范快照现仅追加实测bias_candidate记录。完整证据.connection/logs/2026-11-16-warm-bias-summary.json，候选facts及原始数据同目录归档。IMU完整外参与转动、地面几何/编码器分辨率仍未验收，阶段0整体仍FAIL，不接EKF。

## 人工轴向静态采集
脚本stage0/axis_pose_capture.py，沿用pyserial/PyYAML依赖，无新增安装。保持水平或按操作员确认的姿态，板端执行：
```bash
python3 /root/navigation_validation/stage0/axis_pose_capture.py --facts /root/navigation_validation/logs/2026-11-16-warm-bias-candidate-facts.yaml --pose level --report /root/navigation_validation/logs/2026-11-16-axis-level.json
```
本次水平结果与待测判据见stage0/axis_review.yaml。后续必须用户确认姿态后才分别用--pose nose_up和--pose left_up及独立报告文件采集，不按定时器要求用户赶动作。每次5秒；未确认两种独立倾斜及转动符号/比例前，不发布安装TF。数据缺失/诊断身份错误则停止；采集中有明显晃动时重新静止采集，不据晃动数据推轴向。这里只读，无电机命令；静态姿态不能证明陀螺动态比例或IMU位置外参。

## 三姿态结果（2026-11-16）
水平/车头抬起/左侧抬起数据已归档.connection/logs/2026-11-16-axis-{level,nose-up,left-up}.json。定性支持车前=传感器+Y、车左=-X、车上=+Z，但两次水平重力变化方向夹角仅63.8057度，不能当作独立纯单轴倾斜完成精确外参标定；-90度偏航只是待证假设。详见axis-three-pose-summary.json与stage0/axis_review.yaml。下一步有支撑地复测，不能直接发布TF；动态陀螺符号比例和位置外参仍待验证。

## 用户确认的融合范围修订（2026-11-16）
初期局部EKF仅计划编码器速度+IMU角速度Z，不融合线加速度或IMU绝对姿态；用户已确认。额外X/Y倾斜复测不再作为当前工作项，完整外参仍标未验而非已通过。下一步只读记录人工水平左右转，检查Z符号与独立90度参考的角度比例；尚未启用EKF，不发布假定安装TF。原imu_validate.py完整模式仍会报告外参/转动证据缺失，不能把缩小融合范围视为其自动通过。

## 手动左转间隔故障（2026-11-16）
观察到正角度累计+89.341度，尚在转动时出现340.011ms gyro接收间隔并锁存；编码器序号连续，角度比例验收FAIL。8秒静止复查恢复到最大间隔19.986ms，根因未定。开流discard字节不能直接解释为损坏：静止抓包9字节均在首个完整帧之前。详见.connection/logs/2026-11-16-manual-yaw-01-analysis.json。
只读观察脚本stage0/yaw_observe.py已补raw_chunks/received_frames日志，不改积分、门限、补偿；新增日志仅语法检查通过，尚未实车验证。依赖仍是pyserial/PyYAML，原始串口协议不变。下一次用户确认手动动作前只启动观察并等READY_ZERO，不发电机命令。下一次入口（用户确认准备好后执行）：
```bash
python3 -u /root/navigation_validation/stage0/yaw_observe.py --facts /root/navigation_validation/logs/2026-11-16-warm-bias-candidate-facts.yaml --output-prefix /root/navigation_validation/logs/2026-11-16-manual-yaw-02 --seconds 180
```
验证：查看同前缀-current.json与结束后的-result.json；期望fault=null且raw_chunks/received_frames非空。仅收到独立左右90度参考及完整无故障记录后才判符号/比例，不用故障前角度冒充终点。若fault不为null则先停止转动并排查原始数据；不扩大50ms门禁，不猜补漏样。
