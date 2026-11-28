# 首次接电结果补充：未完成回位

用户确认现场条件并接回12V后，主板完整目标下发一次，触发startup_wrong_direction_or_overshoot，保持停止下发一次，停止确认失败。用户现场确认有明显运动、已停止且无碰撞。进一步只读三次新鲜反馈证实六只健康、静止、全扭矩开启，bus_writes稳定4；肩部停止目标残差5tick，肘部6tick，使原4tick停止判断过严。触发方向/越界的具体舵机没有被旧诊断保存，不能凭末次反馈认定原因。自动回初始位置实机验收未通过，不自动重试。后续修复维持完整目标控制。

证据：同部署目录post-power-feedback.json；work/robot_control/startup-home-review/post-failure-stationary.json。当前12V已接通，源代码标签和已部署镜像保持不变。以下保留此前USB部署及计划。

# 2026-11-28：0.3.9 实际 USB 部署核验

执行者 hold_coord_20261128，任务 startup-home-20261128-usb-deploy。实现和离线交付任务由 resume_coord_20261128 完成并释放后，主聊天核验源码、制品、安装与测试，并认领本次部署资源。

用户在本聊天要求“升级主板”，确认“已支撑机械臂、断开12V并保留USB”，随后明确要求“写入程序时，还加入一条，要求每次接上电源时，机械臂所有舵机回到初始位置”，并要求不再用小步控制。按这项新增升级要求，在持续断开12V的条件下完成本版应用区更新。没有由离线任务消息推导额外硬件权限。接电自主运动尚待用户现场确认，不能将本次 USB 检查描述为已验收运动。

## 实际完成

- 源码提交 b48479b7df4db51b973529340137ba0092768d39；arm-studio/v1.0.9、servo-console/v0.3.9 附注标签固定在此提交，部署状态另作提交，不移动标签。
- 电脑端 1.0.9 已安装，主聊天查询实际本地服务确认 version=1.0.9、simulation、connected=false、busy=false、无控制会话、相机关闭。
- 当前 COM3 为登记的 Silicon Labs CP210x 设备；升级脚本核对 VID/PID、适配器序号、旧固件能力、ESP32 型号/版本/闪存身份及安全状态。
- 原主板 16 MiB 完整闪存与既有 0.3.8 部署链一致，备份保留。仅在 0x10000 应用区写入一次，350048 bytes，SHA256 c55c7e849efc9ab8735501b18602354c86796765040f6097788324ff33adfc05。
- 应用区读回、区外不变、重启、OLED/USB 启动全部通过；没有失败重刷或回退。
- USB 状态：build=roarm-servo-console-0.3.9、waiting_power、reason=verified_12v_off、bus_writes=0，startup_target_writes=0、startup_stop_writes=0、大范围许可关闭。OLED status=ready、error=none、frames=2。
- INA219 实际 USB-only 电压为 52mV，startup_power_off_verified=true。真实传感器可读性和断电确认通过；接电高压与运动尚未验收。
- 板端读回六只保存目标 2044/2009/2087/2080/2562/2522，原记录 SHA256 40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f，immutable_app_flash、single_full_target、80 tick/s、raw5。两份电脑端原始记录哈希保持不变。
- 主机未发舵机动作命令，串口已关闭。没有启用相机。

部署开始北京时间22:01:43，报告落盘22:06:13。证据 outputs/firmware/servo-console-0.3.9/evidence/deployment-usb-approved-20261128/deployment-report.json；主聊天日志 work/robot_control/startup-home-review/deployment-console.log。私有全闪存备份和二进制只保留本地，不纳入 Git。

## 实机验收待办

用户接回12V时，主板会自动执行六只舵机回到上述保存姿态，包含夹爪；这与旧版只做当前位置保持不同。目标一次完整下发，原生速度约7.03度/秒，不拆小步。需现场确认完整运动空间清空、有支撑和独立停止动力手段后再接电。总线彻底失联时不能保证软件停止已接受的完整目标。

主聊天已准备 work/robot_control/startup-home-review/read_after_power039.py，只读 T510/T520，90秒及360次查询上限，最终三次实际位置/扭矩/静止验证，失败不重试、不重启、不自动追加运动。5项真实C++仿真测试通过，且再次针对最终native制品通过；尚未访问实机执行接电采集。需要用户确认实际可见运动、无碰撞或异常振荡，不能只凭软件目标正确宣称成功。

手动界面仅按住持续、松开保持；本版每次按下只写一次方向合法终点，周期检查和心跳不再滚动更新小目标。上电目标固化在主板应用中，电脑端“保存参考位置”不会改变板端目标；以后更改上电姿态需要重新生成并升级配置。

控制实机验收未完成，视觉抓取任务继续排队。旧控制任务未伪标完成。
