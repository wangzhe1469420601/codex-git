# servo-console 0.3.9 候选

主板独立识别有效电源周期，回到用户保存的六只完整目标：IDs 11/12/13/14/15/1 = 2044/2009/2087/2080/2562/2522。先实测当前位置保持、读回和开扭矩，再一次同步完整目标；原生速度 80 tick/s，加速度 raw 5。没有分段插补或滚动微目标。

目标由 host/generate_startup_profile.py 从指定原始保存文件生成，固定在应用 flash，包含记录 SHA256 与设备 profile。电脑端保存只更新参考，不会改变此固件目标。状态/API 明确报告实际生效目标、进度、写计数和停止核验。

INA219 0x42（SDA32/SCL33）确认持续低压及供电恢复；无效读数不当断电。POWERON 冷启动还需六只舵机 volatile 启动特征。每周期一次，故障/停止/掉线不重试。T545 无需手动会话，停止最多一次当前位置保持并核验实际静止；T528 仍为明确急停释放。总线完全失联时不能保证软件停住已接受完整目标的舵机。

本版未刷写，当前主板仍 0.3.8、12V 断开。离线构建与测试证据见 evidence/final-offline、D:/arms/work/robot_control/startup-home-1.0.9，以及 releases/validation/startup-home-1.0.9。实机方案见 D:/arms/work/robot_control/startup-home-1.0.9/hardware-plan.md。原协调者审查后才协调现场许可。

host/deploy_manual_range.py 默认只生成离线计划，必须指定 --output。它从已验证 0.3.8 部署链重建原完整 flash，只允许应用区写入并校验区外不变；先预检现有 esptool 4.5.1。USB 核验必须包括完整目标身份、有效 INA219 低压与零舵机写入，不能沿用旧版仅接受 inactive 的状态约定。

手动按住也只在每次 T530 发送一次合法方向终点，肩部共同限位，心跳/tick 不滚动目标；松手/看门狗一次实测保持。电脑端 1.0.9 已安装并保留原始数据。最终固件回归为 evidence/release-full-target（14 个程序/16 次运行）。
