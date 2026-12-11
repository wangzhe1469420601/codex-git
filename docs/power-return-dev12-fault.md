# 断电恢复后的只读检查：电源恢复，固件变化及肩关节故障

2026-12-11 22:15（Asia/Shanghai）。用户说明中间断电一次、现在应该打开电源。本轮仅执行既有受限传输的hello/status，访问前确认旧控制界面未连接且不忙、COM3 USB身份匹配；DTR/RTS关闭，不复位，不获取运动租约，不清除故障。

结果：供电12.116V，powered=true；六路反馈有效、扭矩开启、机械臂静止；firmware=2.0.0-rc.9-dev.12，已不同于20:10和21:45的dev10。状态fault，reason=stalled，fault_active=true，fault_event_id=1，recoverable=true，lease=false。recoverable仅表示固件允许进入恢复流程，不表示故障已排除或现场可安全恢复。

当前实测位置按ID11/12/13/14/15/1排列为[2041,2058,2029,2153,2572,2510]。故障记录指向肩主舵机ID12，记录时目标2040、位置2055，差15tick=1.318359375°；当前位置2058相对同一目标差18tick=1.58203125°。故障记录中的六轴目标与保存HOME相同，board_compensation.source_mode=home_unmatched。可判定为涉及HOME目标的停滞记录，不能仅凭该字段断言具体是谁发起或机械停滞原因。

已发现本地升级目录D:/arms/work/robot_control/firmware-upgrades/2.0.0-rc.9-dev.12-20261211-214536-31d40e。新客户端位于outputs/full_range_correction_20261211/motion_precision_candidate/client；其README还写“未部署”，但本轮板上握手已确认dev12，不能以过期README否定实测版本。

本轮hello/status期间target_writes、hold_writes、startup_attempts变化均为0，control_commands_sent=0，串口关闭。未运行first_motion入口、未重试底座目标、未执行recover/home。旧动作计划绑定dev10与旧起点，不能套用于当前设备。仍没有新增配对手眼样本。

下一步应先明确当前dev12升级/运动调试是否仍由其他任务负责，避免在控制维护尚未交接时接管；若由本标定任务处理，需要核对dev12恢复操作的具体写入与现场准备，再单独确认意外故障恢复。此前单次底座验证授权不自动扩展为肩故障恢复。

完整脱敏记录：evidence/robot-readonly-power-return-01.json。
