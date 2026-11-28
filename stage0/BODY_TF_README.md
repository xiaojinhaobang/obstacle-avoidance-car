# 阶段0车体Z角速度与候选模型交付

已完成隔离及10秒实车静止验证，所有测试节点已停止。候选未常驻启用，未覆盖原工程、烧录、改控制参数或启用EKF。

## 完整文件与依赖

本地根目录：`C:/Users/金洲毅/Documents/ChatGPT/ros小车`；板端根目录：`/root/navigation_validation`。

- `stage0/body_yaw.py`与`body_yaw_math.py`：派生车体Z角速度节点/变换与协方差检查。
- `stage0/body_tf_candidate/body_yaw.yaml`：`stage0_body_yaw.ros__parameters`，来自规范快照的旋转/源frame/输入话题/未知方差/时效门槛。
- `stage0/body_tf_candidate/robot_body_candidate.urdf`及`robot_state_publisher.yaml`：base_link根的隔离模型与发布参数；移除旧位置未核实的imu_link。
- `stage0/build_body_tf_candidate.py`：根据`config/robot_facts.yaml`生成以上文件，`manifest.json`记录来源哈希；`/imu/data`是本次新定义并已实测的候选接口，不冒充原先已有话题。
- `stage0/test_body_yaw_math.py`、`test_body_tf_ros.py`、`verify_body_tf_live.py`：数学检查、隔离合成数据和真实静止验收入口。

依赖：已安装ROS Humble、Python3.10、rclpy、sensor_msgs、tf2_msgs、robot_state_publisher、ament_index_python、PyYAML。原始采集另需已有pyserial与计时固件；无新包安装。robot_localization不参与本次验证。

## 输出语义与TF边界

`/imu/data_raw`保留`icm40607_link`物理传感器坐标。派生`/imu/data`的frame_id为`base_link`，只提供车体原点处的Z角速度测量。刚体角速度不依赖安装点平移，名义旋转由用户确认pin1方向+手册图推得，并非填写一个假安装位置。
R_base_sensor=[[0,1,0],[-1,0,0],[0,0,1]]；当前输出Z与输入Z相同，时间戳原样保留。输出X/Y为0、方差使用快照1e6表示未观测，不表示测得零；Z方差按RΣRᵀ投影，不收紧原保守权重。orientation_covariance[0]和linear_acceleration_covariance[0]均为-1，明确不可用。后续EKF只能选Z角速度。

没有发布base_link到物理icm40607_link的TF，原始物理消息只用于诊断/转换，不直接供EKF。完整物理位置与微小安装倾角仍未标定。旧imu_link被从候选移除，原URDF未改。
候选只发布已存在模型中的固定边：base_link到base_footprint、chassis_link、laser_link和两个caster。轮子continuous关节等待真实joint_states，没有用零角度伪造反馈。
odom→base_link和map→odom本次都不发布；动态TF唯一发布权需在后续里程计/EKF阶段处理，不能据此称完整导航TF树已通过。

## 已测结果

5项数学测试PASS。隔离域218：20条正常输入逐一转换，5条异常拒绝（错误frame、旧/重复/未来stamp、无效协方差）；单一输出发布者stage0_body_yaw，固定TF发布者stage0_model_publisher。
初测fixture先于READY发消息、ros2 run孤儿子进程污染测试域，均已定位修正；生产数据检查未放宽。测试已改直接执行RSP二进制并管理进程组，仅回收本任务域218残留，未动实车节点。
实车域0静止10秒：原始977/派生977，全部stamp与Z保持一致，约97.706Hz，Z均值0.009177deg/s，源fault=null，派生拒绝0。姿态/加速度不可用，输出Z协方差0.02，X/Y方差1e6。
证据：`.connection/logs/2026-11-16-body-tf-isolated.json`、`body-tf-live-report.json`、`body-tf-live-source-result.json`、`body-tf-cleanup.json`。这只证明本轮窗口通过，不宣称历史间歇缺数根因解决。

## 生成、启动与验证命令

本地PowerShell：
```powershell
python stage0/test_body_yaw_math.py
python stage0/build_body_tf_candidate.py --facts config/robot_facts.yaml --output-dir stage0/body_tf_candidate
```
预期5项OK；manifest确认base_link输出、physical_imu_tf_added=false。

板端root shell，仅隔离合成验证（不打开真实串口）：
```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=218 python3 /root/navigation_validation/stage0/test_body_tf_ros.py --candidate-dir /root/navigation_validation/stage0/body_tf_candidate --report /root/navigation_validation/logs/body-tf-isolated-recheck.json
```
预期pass=true、20条有效/5条无效、real_serial_accessed=false。若TF已有重复发布者，先定位是否本次测试残留；不能杀未知进程或忽略冲突。

真实静止验收（需车放稳、现有tf/IMU发布者和串口均无人占用）：
```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=0 python3 /root/navigation_validation/stage0/verify_body_tf_live.py
```
约30秒，自动等待校时、启动只读采集/派生节点/候选固定模型，结束后全部回收。默认输出独立前缀，最后打印output_prefix和pass。也可用--output-prefix指定全新绝对日志路径，避免覆盖旧证据。
预期原始/派生数量接近实车频率×10秒、stamps_preserved=true、source_fault=null、frame_id=base_link，且Z与原始完全一致；没有电机命令、odom TF或物理IMU TF。

需要单独验证派生节点时（原始采集已由唯一串口拥有者运行）：
```bash
python3 /root/navigation_validation/stage0/body_yaw.py --seconds 30 --report /root/navigation_validation/logs/body-yaw-standalone.json --ros-args --params-file /root/navigation_validation/stage0/body_tf_candidate/body_yaw.yaml
```
不会自动启动采集器或电机。没有原始输入时accepted=0不能算通过。

## 异常与剩余项

重复输出/TF发布者或串口占用：停止本候选，核对实际拥有者；不抢占未知进程。
SOURCE_FRAME_MISMATCH：检查源消息frame，不能直接改名绕过旋转。旧/重复/未来时间：检查原始采集和校时，不用当前时刻重新打戳掩盖。
缺数据/配对/序号/零偏门禁失败：保留源日志，派生配置通过不等于原始传感链路通过，不放宽保护或补猜样本。
物理IMU TF、实际轮joint_states、完整odom链路、编码器分辨率/地面几何及通信长期稳定性仍未验收；阶段0整体未PASS，不启动EKF/导航。
