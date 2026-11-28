# 阶段0开机时间修复

已安装；第二次冷启动已验证恢复顺序和校时门禁通过。RTC硬件掉电仍回2000，软件恢复+同步等待是当前有效路径。没有更换NTP源、安装新校时包、启动机器人或修改原ROS包。

## 原因与更正

RTC实测从2000年开始，`ntpd -g`在联网后将系统时间校正到2026年。先前仅凭timedatectl的“NTP n/a/未同步”判断没有NTP不准确：板上实际运行ntpd 4.2.8p15，ntpq显示选中源、leap=00、stratum=3。时钟检查现依据ntpd实际状态。
RTC掉电后能否保持时间尚未测量，不认定是电池故障。开机发生大幅校时并不表示IMU反转或角度错误。

## 文件与依赖

本地完整源码`C:/Users/金洲毅/Documents/ChatGPT/ros小车/stage0/robot_clock.py`，测试`stage0/test_robot_clock.py`，4个单元在`stage0/clock_units/`。
板端部署：

- `/usr/local/lib/robot-clock/robot_clock.py`：ntpd状态、就绪等待、持久时间下限。
- `/var/lib/robot-clock/last-good-utc.json`：只在同步状态通过时原子保存，文件/目录fsync，权限0600。
- `/etc/systemd/system/robot-clock-restore.service`：板厂hobot-modules-load完成后、ntpd前，只将明显过旧的系统时间前推到已保存时间，不倒退当前时间。
- `robot-clock-ready.service`：等待有效源和3秒稳定时间，再保存；`robot-clock-save.service/.timer`每5分钟刷新有效时间下限。均在`/etc/systemd/system/`。
- 隔离的`/root/navigation_validation/stage0/timed_yaw_observe.py --ros`现在在创建ROS发布者前调用就绪检查。`--angle-only`仍只测相对角度，无ROS消息。

依赖都是实车已有：Ubuntu22.04/systemd、Python3.10、ntp包的ntpd/ntpq、hwclock；无新安装。

## 就绪条件

必须选中`*`时间源、leap=00、stratum1–15、绝对NTP估计offset<50ms，选中源最近收包不超过3个实际poll周期且reach非0；系统reference允许8级滤波窗口，但不得来自未来/错误日历。再要求墙钟与monotonic的差连续3秒不跳20ms。
这些是本次启动保护策略，不是绝对时钟精度认证。ntpd系统reftime不等于每次收包时刻；初版误将其限制为3个poll导致一次服务等待失败，已改为分开检查实际收包与参考滤波，新增测试通过。
无网络或未校时：服务最多等待90秒，然后明确失败；不得提前发布ROS。保存时间只是开机下限，可能落后离线时长，不能代替NTP同步。

## 启动、验证命令

板端：
```bash
sudo -n python3 /usr/local/lib/robot-clock/robot_clock.py status
sudo -n python3 /usr/local/lib/robot-clock/robot_clock.py wait --timeout 90
systemctl show robot-clock-ready.service -p ActiveState -p Result
systemctl is-enabled robot-clock-restore.service robot-clock-ready.service robot-clock-save.timer
sudo -n hwclock --show --utc
sudo -n python3 /usr/local/lib/robot-clock/robot_clock.py restore --dry-run
```
正常：`ready=true`、`ActiveState=active`、`Result=success`，三个单元enabled，RTC为当前日期；dry-run不修改时钟，当前时间更新时target_epoch=null。

仅在需要只读IMU采集时，用户保持静止后运行：
```bash
source /opt/ros/humble/setup.bash
python3 /root/navigation_validation/stage0/timed_yaw_observe.py --facts /root/navigation_validation/stage0/timed_candidate_facts.yaml --output-prefix /root/navigation_validation/logs/2026-11-16-clock-ros-static01 --seconds 10 --ros
```
先显示WAITING_FOR_NTP_AND_STABLE_CLOCK，通过后才检查串口/静止基线并发布IMU。没有自动启动原ROS工程；其他原有launch没有被擅自修改，不能宣称所有外部启动入口已自动受此门禁约束。

## 已完成验证

8项测试通过，覆盖有效ntpd、未选源、错误2000年日期、偏差过大、参考/选中源过期、reach=0、合法时间下限和无效持久值。
systemd依赖核验通过，安装单元权限0644。原NTP配置哈希未变。
RTC写入成功，读回2026-11-16 18:35:31及18:37:00；当前就绪源139.199.214.202，NTP估计offset6.28ms。
15秒稳定性监测墙钟相对monotonic最大变化约4.77us；只代表该窗口无跳变，不能保证未来永不校时。
证据`.connection/logs/2026-11-16-clock-{investigation01,investigation02,preinstall-tests,install-final-console,final-validation}.json`。

## 冷启动验收与异常排查

需要用户断电上电一次后检查：restore在ntpd之前运行、就绪服务最终成功、RTC是否保持日期、ROS入口只在校时后发布。尚未执行，不作为已通过。
失败时：
```bash
journalctl -b -u robot-clock-restore -u robot-clock-ready -u robot-clock-save --no-pager -o short-monotonic
ntpq -pn
ntpq -c rv
```
没有选中源/peer过期时先查网络与NTP可达性，不放宽门禁。RTC又回2000时记录硬件掉电保持缺口；持久下限与同步门禁仍需单独验收。运行中仍保留ROS时钟跳变检查。

备份在`/root/navigation_validation/logs/clock-backup-2026-11-16/`。需要撤销本次辅助服务时可先禁用三个已启用单元，保留文件和备份，不回写错误2000年时间、不停原ntp服务；修改发布者启动门禁应另行评估，不因回退而绕过正确时间要求。

## 首次冷启动发现与修正（以本节为最新状态）
RTC断电后回2000年。原restore于开机9.272秒完成，随后内核RTC驱动在11.974秒setting system clock to 2000，覆盖了恢复；不是时间文件缺失。
已移除sysinit.target旧启用链接，restore改为multi-user.target，After/Wants=hobot-modules-load.service、Before=ntp.service，并检查/dev/rtc0存在。板厂模块本次12.993秒完成，所以下次恢复将在RTC初始化之后。systemd依赖核验/8项测试通过，当前运行ready成功；尚未用新顺序冷启动。
证据.connection/logs/2026-11-16-clock-coldboot-investigation.json与clock-rtc-order-fix-console.json。RTC本身掉电保持缺口未修，软件以已保存UTC下限+联网就绪门禁处理；不要宣称硬件RTC电池正常或永久保时。需要用户再冷启动一次验证实际顺序。

## 最新第二次冷启动结果
模块12.874739秒完成、restore13.503940–13.779004秒恢复2026年、ntpd14.250848秒启动，顺序实测PASS。RTC掉电仍回2000是保留的硬件缺口，不宣称已修RTC保持。
NTP初期估计偏差90ms导致首次等待超时，门禁保持关闭。ready单元已增加on-failure/15秒重试；修正ntpq when为“-”且reach非0的即时收包解析，9项测试PASS，50ms偏差/日期/稳定性门限不变。
本次开机在uptime约257.887秒确认ready active/success，ntpd估计offset27.373ms；首次恢复顺序与最终就绪PASS，新增重试跨下一次冷启动未单独测试。联网慢时允许等待，不能承诺固定启动时长。
最新证据.connection/logs/2026-11-16-clock-coldboot02-summary.json；无需再次转车。原ROS包/外部launch未修改，需走已接入门禁的采集入口；不等于整体阶段0或EKF验收完成。
