# 0.3.12 主板 USB 升级记录

2026 年 11 月 29 日，用户确认机械臂已支撑、12V 已断开、USB 保留后，主板应用从 0.3.11 升级到 0.3.12。电脑已安装 Arm Studio 1.0.12。两项源码标签 `servo-console/v0.3.12`、`arm-studio/v1.0.12` 对应提交 `45acd81`。

前两次 ESP32 下载握手未收到同步应答，均在擦写前终止。重新核验旧固件和断电状态后，给 ROM 进入下载模式后的串口准备留出 650 ms，再次握手成功。随后核对芯片、原 16 MiB 闪存、应用分区和镜像，只写一次应用。镜像长度 353808 字节，SHA256 为 `2be63247e2cdb20d7f107dd68360464870beac32591c5baf2d9a2fde7505aed3`。应用读回和区外数据核验均通过。

重启后 USB 返回 0.3.12、OLED ready（2 帧）、52 mV 和 `waiting_power`。主板保存目标依次为 2044、2009、2087、2080、2562、2522。上电回位次数、目标写入和停止写入均为零，主机舵机写命令为零，串口已关闭。USB 记录位于 `outputs/firmware/servo-console-0.3.12/evidence/deployment-usb-approved-20261129/deployment-report.json`。两次握手失败的原始报告和私有备份位于 `work/robot_control/usb-deployment-0.3.12`。
