# 0.3.14 USB 升级实机记录

2026-11-29 17:23 北京时间，用户明确允许本次升级，并确认支撑机械臂、断开12V、保留USB。主聊天核对COM3 CP210x设备和空闲1.0.14控制台后，执行一次0.3.13到0.3.14应用区更新。

写入前主板报告动力电压 68 mV、断电已确认。完整旧闪存逐字节比对通过，完整备份仅保存在本地work/robot_control/usb-deployment-0.3.14/write/private-preupdate。应用写入及读回通过、应用区外闪存保持；OLED固件自检ready/none并报告有效启动帧。无自动写入重试。

USB启动回读为roarm-servo-console-0.3.14，动力电压 56 mV，waiting_power、verified_12v_off。manual_entry_policy=explicit_full_range-v1，manual_fault为空。总舵机写入、完整保存目标写入、停止写入均为0；主机舵机动作指令0，串口已关闭。

保存目标顺序ID11/12/13/14/15/1为2044/2009/2087/2080/2562/2522tick，原记录SHA256 40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f。OLED、原保存姿态、PID和死区保留。镜像356752字节，SHA256 d0410ab2266e4a42a976e6b7e003c3494472ade13ea3c98cfce8326212bb4955；源码及两个版本标签固定538aad6，部署记录另行提交，不移动源码标签。

证据：outputs/firmware/servo-console-0.3.14/evidence/deployment-usb-approved-20261129/deployment-report.json及app-only-plan.json；控制台日志work/robot_control/startup-home-review/deployment-0314-console.log。以上为实际USB升级结果，不能替代接电到位或手动运动验收。

当前12V断开。接电会按既有逻辑一次发送六只完整保存目标，80tick/s约7.03°/秒；需要用户确认完整路径和夹爪区域清空、支撑及能立即切断动力，再接回12V。随后仅使用read_after_power0314.py有界只读核对；不自动重试。上次.13精确回位残差和末端晃动仍未通过本次实机验收。
