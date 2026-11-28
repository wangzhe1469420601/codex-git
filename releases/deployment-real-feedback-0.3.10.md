# 0.3.10 实际 USB 部署

2026-11-28，北京时间22:40开始。用户在修正版制品、测试、安装和Git核验完成后明确确认“已支撑机械臂、断开12V并保留USB，可以更新”。主聊天hold_coord_20261128执行一次应用区升级，旧0.3.9完整闪存匹配，应用读回、区外数据不变、重启、OLED/USB核验通过。主机舵机命令0，USB阶段舵机写入0，串口关闭；未接回12V、未重复先前失败回位。

镜像351616字节，SHA256 cbba4fd2881eb096a9db9d5985882854631c4e5174229f21f0e2e497ed593a2d。源码提交及arm-studio/v1.0.10、servo-console/v0.3.10标签固定14bc873，部署状态另作提交。电脑端1.0.10已安装，初定目标记录哈希仍40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f。

USB状态waiting_power、verified_12v_off，有效INA219低压已确认，startup_target_writes和startup_stop_writes均0。主聊天另核对实际startup_diagnostic.hold_tolerance_ticks=8。完整目标数值和原生速度80tick/s、加速度raw5保持原配置，绝无滚动小目标。具体电压和OLED帧数以报告为准。

证据outputs/firmware/servo-console-0.3.10/evidence/deployment-usb-approved-20261128/deployment-report.json；日志work/robot_control/startup-home-review/deployment-0310-console.log。旧0.3.9首次运动失败和健康静止反馈仍完整保留，不能因此次USB核验通过而改称原实机回位通过。

新增停止证据与到位判定分离，8tick到位误差（约0.70度）加连续健康静止，精确目标寄存器仍不变；保留首次故障阶段、轴、位置、起点和最佳进展，健康停止故障后可显式T542恢复/手动接管。验证记录work/robot_control/startup-real-feedback-1.0.10/verification.md。主聊天的只读验收脚本read_after_power0310.py在最终C++模型通过6项测试，包括到位后故障不能报完成；失败仍只读采集三次新鲜停稳反馈，不自动动作。

下一步等待用户确认现场条件并接回12V。接电会驱动六只舵机（包含夹爪）自动回原保存姿态，需要清空完整路径及独立停止能力。全总线失联时软件不能保证停止已接受的完整目标。当前没有实机到位成功证据，视觉抓取仍排队。
