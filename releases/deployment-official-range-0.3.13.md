# 0.3.13 USB 升级实机记录

2026-11-29 16:24 北京时间，用户指示“断电升级”后，主聊天执行一次 0.3.12 到 0.3.13 应用区升级。现场断电以主板 INA219 的 68 mV 和 verified_12v_off 核对。USB 设备为已登记 COM3 CP210x，控制台空闲。机械承重状态由现场负责，软件核验记录的是动力断电状态。

完整旧闪存逐字节比对成功，已保存本地升级前备份。使用已验证的 650 ms ROM 稳定配置，一次下载握手成功，应用写入 13 个压缩块，一次写入完成。应用读回一致，应用区外闪存校验一致。重启后 USB 应答为 roarm-servo-console-0.3.13，OLED 报告 ready / none，启动帧数有效。

升级后动力电压 56 mV，waiting_power / verified_12v_off。总舵机写入、保存目标写入、停止写入均为 0。主机未发舵机动作指令，串口已关闭。六个保存目标 IDs11/12/13/14/15/1 为 2044/2009/2087/2080/2562/2522 tick，原记录 SHA256 为 40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f。

固件镜像 356016 字节，SHA256 为 3ed22e189d4322d1ea187d14d8d7252091f8b68bfff3fccbc887c91992cda17f。源码及 arm-studio/v1.0.13、servo-console/v0.3.13 标签固定在 92bda3c。

证据位于 outputs/firmware/servo-console-0.3.13/evidence/deployment-usb-approved-20261129/deployment-report.json 和 app-only-plan.json。完整闪存备份位于 work/robot_control/usb-deployment-0.3.13/write/private-preupdate，仅本地保留。

当前完成 USB 升级与断电启动核验。接回 12V 会触发一次六舵机自动回到保存姿态，速度 80 tick/s，约 7.03°/秒。实机到位验收待用户确认完整路径、夹爪区域和现场停止条件后接电，再只读核对各轴目标、实际位置及连续三次健康停稳。范围行程与视觉抓取继续待验收。
