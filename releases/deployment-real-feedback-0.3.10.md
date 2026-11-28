# 0.3.10 实际 USB 部署

2026-11-28，北京时间22:40开始。用户在修正版制品、测试、安装和Git核验完成后明确确认“已支撑机械臂、断开12V并保留USB，可以更新”。主聊天hold_coord_20261128执行一次应用区升级，旧0.3.9完整闪存匹配，应用读回、区外数据不变、重启、OLED/USB核验通过。主机舵机命令0，USB阶段舵机写入0，串口关闭；未接回12V、未重复先前失败回位。

镜像351616字节，SHA256 cbba4fd2881eb096a9db9d5985882854631c4e5174229f21f0e2e497ed593a2d。源码提交及arm-studio/v1.0.10、servo-console/v0.3.10标签固定14bc873，部署状态另作提交。电脑端1.0.10已安装，初定目标记录哈希仍40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f。

USB状态waiting_power、verified_12v_off，有效INA219低压已确认，startup_target_writes和startup_stop_writes均0。主聊天另核对实际startup_diagnostic.hold_tolerance_ticks=8。完整目标数值和原生速度80tick/s、加速度raw5保持原配置，绝无滚动小目标。具体电压和OLED帧数以报告为准。

证据outputs/firmware/servo-console-0.3.10/evidence/deployment-usb-approved-20261128/deployment-report.json；日志work/robot_control/startup-home-review/deployment-0310-console.log。旧0.3.9首次运动失败和健康静止反馈仍完整保留，不能因此次USB核验通过而改称原实机回位通过。

新增停止证据与到位判定分离，8tick到位误差（约0.70度）加连续健康静止，精确目标寄存器仍不变；保留首次故障阶段、轴、位置、起点和最佳进展，健康停止故障后可显式T542恢复/手动接管。验证记录work/robot_control/startup-real-feedback-1.0.10/verification.md。主聊天的只读验收脚本read_after_power0310.py在最终C++模型通过6项测试，包括到位后故障不能报完成；失败仍只读采集三次新鲜停稳反馈，不自动动作。

下一步等待用户确认现场条件并接回12V。接电会驱动六只舵机（包含夹爪）自动回原保存姿态，需要清空完整路径及独立停止能力。全总线失联时软件不能保证停止已接受的完整目标。当前没有实机到位成功证据，视觉抓取仍排队。

## 2026-11-28 22:56 最新：0.3.10 接电回位未通过，肘部无进展导致整组停止

用户确认现场条件并接回12V，只读验收记录 startup_no_progress；故障轴ID14，阶段moving_to_saved_pose，故障位置2100/保存目标2080，最佳2099。肩部当时尚未到位。完整目标及停止保持各一次，无自动重试；三次新鲜反馈确认六只健康静止、全扭矩开启，startup_stop_verified和startup_recovery_available均true，串口关闭。用户确认“运动过程中没有碰撞或明显卡住，随后停下”。不能把停稳称为回位成功。

22:56一次只读参数核查ID14/12：P/D/I均32/32/0、双向死区均1tick、扭矩上限1000，电压12.0–12.1V、温度33–35℃，两轴静止；主机仅T510两次/T511两次，bus_writes前后4，串口关闭。此时速度寄存器20对应停止保持，原自动回位速度80不变。20tick未到位不能由1tick死区直接解释。没有改PID、死区、目标或扭矩，没有恢复、重试或重启。

证据：outputs/firmware/servo-console-0.3.10/evidence/deployment-usb-approved-20261128/post-power-feedback.json；work/robot_control/startup-home-review/stopped-tuning-0310.json。当前实际0.3.10/1.0.10、12V接通、停稳扭矩开；原20:04:30初始位置不变。下一步离线复现短程轴近目标停顿、长程轴仍运动时的2.5秒每轴判断，具体任务书work/robot_control/startup-home-review/group-progress-task.md。0.3.11尚未实现、未刷写；视觉抓取仍排队。以下为此前记录。
