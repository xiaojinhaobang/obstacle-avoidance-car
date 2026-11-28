# 架空停止验证：待现场执行

- 候选：stage0_duplex_watchdog，直接 MCU 串口测试；不验证 ROS 桥。
- 现场操作者确认两轮架空、支架稳固，且能立即断总电源；异常转动或失去遥测立即断电，停止后续测试。
- 用户指定每轮正向目标 0.02 m/s，刷新约 5 秒；独立零速守护在启动后7秒触发。每个场景仅一次，不自动重试。脚本先检查静止基线、新鲜遥测及串口占用。
- `zero`：运动后主动发零，检查编码器停稳。
- `timeout`：运动后停止刷新，检查 MCU 超时状态和编码器停稳；实体故障注入由现场操作者启动。
- 保留脚本生成的 JSON 和现场观察。0D 约 10 Hz，无法独立证明精确 300 ms 上界；停稳与 MCU 状态分别报告。
- 板端入口 `/root/navigation_validation/stage0/duplex_candidate/minimal_stop_test.py`；依赖 Linux、Python 3、pyserial、fuser、同目录 command_gate 和 protocol。板端当前连接未确认。
