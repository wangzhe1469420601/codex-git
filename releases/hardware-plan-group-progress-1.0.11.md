# 改装 RoArm-M2 的 0.3.11 实机验收计划

实际主板为 0.3.10。上次接电时肘部 ID 14 在 2100 tick 报无进展，保存目标为 2080，主肩仍在推进。用户确认没有碰撞或明显卡住。12V 最近记录为接通，故障后六轴健康、扭矩开启、静止。0.3.11 为离线候选，实机工作由原协调者另行安排。

## USB 写入和读回

1. 协调者核对发布清单、源码标签、候选镜像 SHA256 和历史部署链。说明写入只更新 ESP32 应用，完成后会复位。复位会运行启动代码；USB 给主板供电即可写程序，断开的是驱动舵机的 12V，以便在升级和 USB 核验期间隔离动力。
2. 获得本版本许可及现场机械支撑、12V 断开、USB 保留确认后，检查工作台无设备会话、无活动任务及相机，确认适配器和设备身份。使用本版 host/deploy_manual_range.py。旧板必须是 0.3.10，T510、T520 同会话确认持续低压、伺服反馈不可用，历史 bus_writes 两次相等；本次真实故障后的历史值为 4。
3. 按离线计划仅在 0x10000 写一次应用，读回镜像，校验擦除覆盖区及其余闪存。失败即记录并停止。USB-only 重启后核验 0.3.11、OLED ready 且有帧、INA219 连续低压合格（0–1000 mV）、waiting_power、零目标/停止/总线写入，以及完整目标、来源哈希、速度和加速度。核验 startup_diagnostic 中 hold_tolerance_ticks=8、group_near_ticks=24、group_progress_ticks=4、axis_stall_ms=2500、near_stall_max_ms=8000。关闭串口并交回该阶段证据。

## 接电后的独立验收

1. 后续接回 12V 会让六只舵机自动运动，包括独立夹爪。现场另外确认支撑、全路径及夹爪开合空间、线缆和独立断动力手段，并取得接电阶段许可。保存记录为北京时间 20:04:30，ID 11/12/13/14/15/1 对应 2044/2009/2087/2080/2562/2522 tick。
2. 有效电源周期、健康静止起点、当前位置保持和扭矩读回合格后，一次同步下发六个完整保存目标，80 tick/s、加速度 raw 5。原协调者的 read_after_power0311.py 以 T510/T520 有界只读观察。记录六轴剩余距离，尤其是肘部剩余约 20 tick 时双肩和肘部能否继续收敛。正常完成应为 complete、target_writes=1、stop_writes=0。连续三次新鲜健康反馈须同时满足目标寄存器与六个保存值逐个相等，各实测偏差 ≤8 tick，扭矩全开、moving=0、|speed|≤2、相邻位置变化 ≤1 tick。记录每只带符号的最终偏差。
3. 如出现故障，保存首次阶段、原因、已知故障 ID/位置、起点、最佳进展和写计数。记录 fault_motion_ms、axis_progress_age_ms 及可用时的 group_progress_age_ms，以判断停顿时长。只读记录停止后三次反馈、实际停止目标、与保存目标的距离并核对现场情况。停止保持最多写一次，故障不自动重试。全总线失联时软件无法保证中断已发送的运动。无可靠反馈时按现场独立停止方案处置。
4. 后续单独授权的手动验收可在健康、带扭矩、停止已验证且保持偏差 ≤8 tick 后明确恢复当前位置保持。确认页重新读三次，T542 一次，既有基准保留，首次则建立实测基准。再验收开始控制、启用大范围、按住一次方向终点、松手一次实测保持。记录整段前后反馈、扭矩和目标，结束时释放会话。用户停止、看门狗、方向异常、健康异常或无电不可触发自动重试。

## 原厂源码对照

官方启动入口先检查总线，再调用 RoArmM2_moveInit()。它给底座、主肩、肘和 ID 15 末端发 2047 tick 中点，过程中释放副肩并重新设置其中点。官方另有 RoArmM2_allJointAbsCtrl()，以 SyncWritePosEx 一帧发出五个绝对位置、速度和加速度。改装机采用后者的总线方式，增加独立的 ID 1，ID 15 控制腕部，并保留双肩标定。没有采用原厂启动时的中点校准、PID 写入或原厂启动速度。官方源码只能证实该示例的行为。

[启动入口](https://github.com/waveshareteam/roarm_m2/blob/c6ccc5bda2eb92df2f0850d3e63cc42b81557f4f/RoArm-M2_example/RoArm-M2_example.ino#L92-L118) · [启动动作](https://github.com/waveshareteam/roarm_m2/blob/c6ccc5bda2eb92df2f0850d3e63cc42b81557f4f/RoArm-M2_example/RoArm-M2_module.h#L186-L232) · [多轴同步命令](https://github.com/waveshareteam/roarm_m2/blob/c6ccc5bda2eb92df2f0850d3e63cc42b81557f4f/RoArm-M2_example/RoArm-M2_module.h#L719-L733) · [原厂 ID 和参数](https://github.com/waveshareteam/roarm_m2/blob/c6ccc5bda2eb92df2f0850d3e63cc42b81557f4f/RoArm-M2_example/RoArm-M2_config.h#L61-L72)
