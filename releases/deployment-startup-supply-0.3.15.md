# 0.3.15 实机部署记录

## 2026-11-29 18:08　主板0.3.15应用区升级与USB核验成功

用户确认本次允许升级、已支撑机械臂/断12V/保留USB后，主聊天一次更新应用区完成。完整旧闪存比对、应用读回、区外不变、OLED/USB新版本核验通过。升级前/后动力92/56mV，均核实断电；新主板waiting_power，bus/target/stop写入全0，主机舵机写指令0，串口关闭。qualified_power_explicit_hold-v1能力及原六保存目标/原SHA逐一核对。

首次13个应用写入块完成后，读回发生截断：应收到4096字节，实际2578字节，原报告保留为write-attempt-report.json。当时未复位。随后在同次升级授权内使用115200波特率只读补验，360448字节应用覆盖区逐字节匹配，两个区外区域与原完整备份校验一致，再执行一次复位与USB核验。补验没有擦除、写入闪存或舵机动作；独立verification-completion.json和合并deployment-report.json均归档。原work中的失败报告未覆盖。补验器的4项离线测试通过。

电脑1.0.15和实际主板0.3.15现已配套；源码标签仍固定4d99b29。制品SHA f68943b67da1aa56083a45ff18d5c54caa978ca2cab983df6495c952df6a4fa1，357840字节。实机证据在outputs/firmware/servo-console-0.3.15/evidence/deployment-usb-approved-20261129，完整闪存备份仅本地work/robot_control/usb-deployment-0.3.15/write/private-preupdate，未提交。

现在12V保持断开。下一步通知用户USB核验通过，确认支撑、整个路径/夹爪清空、手离开及独立停止能力后接回12V；会按既定逻辑一次回原保存姿态，80tick/s约7.03°/秒。随后用已通过10项原生测试的read_after_power0315.py只读验收，--deployment指向本版evidence/deployment-usb-approved-20261129目录中的最终合并报告。USB成功不代表已到位或手动控制已实机验收；不自动重试或另发保持。末端晃动与精确残差后置。
