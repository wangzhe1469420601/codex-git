# Servo console 0.3.8：显式恢复保持并重新控制

候选固件已编译并通过离线验证，尚未刷入主板。实际主板仍为0.3.7。不得将旧版本升级许可视为本次许可。

新增T542，仅处理已经初始化保持、暂停且无运动/手动许可的两个位置故障：position_changed_while_holding、manual_session_end_position_deviation。请求必须包含会话及一次性令牌、六只expected读数，以及confirm=hold_current_after_manual_fault。

固件检查三次新反馈、健康、扭矩已开启、静止、实际及目标硬限位、原目标身份、expected±2tick及稳定性。仅一次同步写当前实测保持目标，不写扭矩，不改任何origin；随后有界核验目标、静止和保持偏差。允许实际姿态超出旧origin±32tick，但必须仍在五轴固定硬限位内。成功为ready/manual_hold_recovered，大范围许可仍关闭；失败不自动重试，不回位。原T521启动保持恢复语义不变。

0.3.7的会话边界检查、500ms看门狗、硬限位、硬件健康、选中关节卡滞与方向检查、双肩配对及OLED均保留。协议能力为manual_hold_recovery=true、manual_hold_recovery_policy=preserve_origins-v1；OLED和协议共用firmware_version.h。

验证：9个C++程序/11次运行、13项离线升级测试、12项正式Python/C++假总线联调；电脑端222项测试、70组浏览器检查及EXE验收。C++最初两处版本断言仍为0.3.7，修正后对应程序通过；原失败证据保留。联调包含越旧范围恢复并保留origin、回执丢失只写一次、停止延迟以及失败后释放串口。无0.3.8实机运动或恢复验收。

host/deploy_manual_range.py默认离线生成计划，需要--output。升级链核对已验证0.3.7完整闪存和历史设备证据；获准执行时仅刷应用区，核验读回、区外不变及OLED/USB零舵机写入。执行前需支撑机械臂、断开12V并保留USB；USB核验完成后再接回12V，运行原有一次当前位置保持。不改PID或死区。

镜像341824字节，SHA256：7e9203ae3a16e5c55c68899837ac0c4e492cadfc365d557ad2430ebdd7027a51。源文件哈希见artifacts/manifest.json。候选计划见evidence/reviewed-offline-plan/app-only-plan.json。
