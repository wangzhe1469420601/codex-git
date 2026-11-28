# 0.3.11 实际应用区部署

## 2026-11-28 23:18 最新：0.3.11 实际USB升级成功，等待接电回位验收

用户确认本次支撑、断12V、保留USB后，主聊天执行一次0.3.10到0.3.11应用区写入，进程60710正常退出。原16MiB闪存匹配，应用读回、区外不变、OLED/USB核验通过；主机舵机动作命令0，USB阶段bus_writes0，目标/停止写入均0，INA21956mV、verified_12v_off、waiting_power，串口关闭。实际回读策略8/24/4tick及2500/8000ms均正确。镜像352224字节，SHA256 3b561a6164b2f9fc92c91c27f73e8644a57a82f514aa6d59b4f1f68b1fc9503d，源码及两个标签固定79ec9e0。电脑端1.0.11已安装，两份原初定姿态保持。

证据outputs/firmware/servo-console-0.3.11/evidence/deployment-usb-approved-20261128/deployment-report.json；日志work/robot_control/startup-home-review/deployment-0311-console.log；说明releases/deployment-group-progress-0.3.11.md。实机尚未接回12V，旧0.3.10的ID14无进展失败不改称通过。本次接电会自动六轴回原保存姿态，速度80tick/s、加速度raw5；通知用户路径清空/支撑/独立停止后再接电，然后用已通过7项原生测试的read_after_power0311.py只读验收，失败不重试。视觉继续排队。以下为此前记录。

部署只进行了本次已授权的应用更新与USB核验；未接回12V或执行主机主动运动。六轴原目标 [2044,2009,2087,2080,2562,2522]，原始记录SHA256 40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f。新进展策略仍保持一次完整目标及一次故障停止保持，最终到位精度不变；现场肘部能否在整组继续后自然收敛尚无实机证据。

## 2026-11-28 23:20 最新：0.3.11 接电未到位，肩从ID13健康检查中断

实际0.3.11写入成功后用户确认现场并接回12V，只读验收失败servo_health_or_torque_check_failed。首次记录为ID13、1903tick，运动2631ms，本轴与整组最近进展均81ms；起点[2042,2369,1717,2309,2525,2497]，最佳[2042,2187,1899,2129,2562,2517]。目标/停止写入各1、总bus_writes4；三次新鲜反馈确认六只健康静止、扭矩全开，串口关闭，没有重试。用户确认运动正常、没有碰撞/明显卡住/异常抖动。现12V已接通。此次不是无进展触发，不能说0.3.11实机回位完成。

健康检查把多种条件合并为同一错误，停止清理refresh又覆盖首故障Sample；目前不能确定是错误位、电压、扭矩或其他字段触发。停止后的正常值不能替代首故障证据。下一步离线复现此诊断缺口，按health-snapshot-task.md准备保留原始故障样本及具体触发项，不能猜测放宽健康阈值。用户最新明确接电应回同一保存绝对角度，不是固定相对转角；现有六目标不变，将补多起点同绝对目标测试。视觉继续排队。

证据outputs/firmware/servo-console-0.3.11/evidence/deployment-usb-approved-20261128/post-power-feedback.json，日志work/robot_control/startup-home-review/post-power-0311-console.log。最后positions=[2042,2182,1903,2129,2562,2517]，停止goals=[2042,2178,1908,2123,2562,2517]。以下为此前记录。
