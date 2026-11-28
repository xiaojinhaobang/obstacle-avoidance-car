# 阶段0编码器来源核查与手动整圈计数


> 2026-11-16更新：用户接受MG513XP28霍尔版厂家标称1456计数/圈，明确跳过整圈实测。独立候选 `firmware_work/stage0_imu_timed_cpr1456` 已构建（0错误/69警告），本地两份候选配置已改1456，尚未烧录或远端部署。下文1560/520及手转流程属于之前核查记录，不再是本轮必须步骤。证据 `.connection/logs/2026-11-16-cpr1456-change.json`。

源码核查完成，真实每圈计数尚未测；没有改动固件、几何参数或驱动电机。

## 已确认

`firmware_work/stage0_imu_timed/User/CONTROL/control.c:91`、`:92`实际用：`v=delta_count*200*pi*0.067/1560`，单位m/s。
`control.h`的`Encoder_precision=4*13*10=520`没有被当前速度公式调用；1560与`4*13*30`代数相符，但不能证明真实减速比30:1。
两路TIM4/TIM8均TI12正交四倍频，配置Rising表示输入不反相，不是只计单边沿。TIM4 PB7/PB6、TIM8 PC7/PC6；每5ms读取signed16计数并清CNT，协议0A累计上报A/-B。
实际使用Frequency=200；CONTROL_FREQUENCY=100也仅定义未调用。
MCU源码轮径67mm/轮距177mm，与URDF65mm/117mm和原ROS轮距110mm不一致；这些是配置值，未当作物理标定。当前MCU轮速协议解码与逆解均用177mm，可相互抵消，不能因此直接归因原转角误差。

证据`.connection/logs/2026-11-16-encoder-source-analysis.json`、`encoder-source-board.json`。当前HEX哈希记录在规范快照，无本轮刷写。

## 文件、依赖与验证

本地根`C:/Users/金洲毅/Documents/ChatGPT/ros小车`；脚本`stage0/encoder_turn_count.py`、测试`stage0/test_encoder_counter.py`。
依赖已有Python3、pyserial、PyYAML及同目录`protocol.py`；无需ROS、EKF或新包。
```powershell
python stage0/test_encoder_counter.py
python -m py_compile stage0/encoder_turn_count.py
```
预期5项OK，语法检查无输出；覆盖原始累计、初始化排除、序号回绕、丢序锁存、重启拒绝。不证明物理每圈计数。

## 手动计数流程（目前尚未运行）

先确认电机动力端已隔离、STM32与编码器仍有正常供电。现有200Hz速度PID会根据手转产生的编码器速度计算反向PWM，因此不发指令不代表无电机力；不能仅关总电源导致编码器也断电。未确认隔离前不要手转，也不要擅自改接线。然后用户架空两侧驱动轮，在待测左轮轮缘贴标记，以固定支架作参考；确认准备好后才启动：
```bash
python3 -u /root/navigation_validation/stage0/encoder_turn_count.py --facts /root/navigation_validation/config/robot_facts.yaml --wheel left --output-prefix /root/navigation_validation/logs/2026-11-16-left-wheel-turn01 --seconds 120
```
先静止2秒，预期READY_ZERO、两通道0。之后按提示轻手转指定物理轮一整圈，标记回到原位，停稳；转不动不要硬拧，不驱动电机。用户完成后由助手写同前缀`-stop`并等待result JSON写完整再读取。

右轮使用`--wheel right`和独立新前缀，左轮结果不能自动代表右轮。必须同时观察两个协议通道，确认物理左右轮映射，再将指定轮净计数绝对值除以真实圈数；不能先指定1560或520。

验证命令：
```bash
cat /root/navigation_validation/logs/2026-11-16-left-wheel-turn01-current.json
```
预期fault=null、指定轮对应通道有计数、未动轮通道接近0，最后记录确认1圈。script原始结果的measured_revolutions/counts_per_revolution仍为null，需结合操作员独立圈数确认才能填写实测值。
结果保留raw delta/seq/tick，不从轮速反算；没有串口write、速度话题或TF。该方法用于编码器输出轴每圈计数，不吸收地面侧滑；轮径和有效轮距仍需后续地面标定。

## 异常

串口占用：查实际拥有者，不抢占未知进程。没有0A：核查已运行固件和通信，不回退速度推算。
序号缺失/重启/溢出/过期：该轮结果无效，先保留日志，不补数或静默恢复。
静止初始化出现计数：先放稳再重新准备，不能边转边初始化。两个通道同时动：检查实际轮动作/通道映射，不能直接认定哪个就是左。
若观察超时在动作前结束、或圈数不清楚，不能作每圈计数验收。不据源码默认值直接覆盖参数。
