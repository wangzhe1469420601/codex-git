# servo-console 0.3.14

离线候选，配套 Arm Studio 1.0.14。实际主板仍为 0.3.13；本目录没有执行刷写、复位、串口查询、运动或相机操作。

本次修复 observed_envelope_exceeded 的明确健康接管，并要求正常手动开始即统一授予全范围许可。T530没有许可立即拒绝，不执行旧32tick窄范围控制。T542仅新增这一可恢复故障，保留全部三次静止、健康、扭矩、关节/EEPROM限位检查，一次保持、无重试。manual_fault保留首次手动故障六轴原点/目标/位置；startup首故障不被覆盖。电脑配套一次确认，结束/重开仍为全范围；取消或断链释放会话。原速度/加速度/精度/机械边界未修改，末端晃动暂后置。

继承的范围：本版接受本机 2026-11-29 静止实测肩肘起点，并用于手动候选范围：ID12 949–3071，ID13 1023–3151，ID14 512–3097 tick，始终与 EEPROM 限位取交集。官方基线为 waveshareteam/roarm_m2 的 c6ccc5bda2eb92df2f0850d3e63cc42b81557f4f：肩部 2047±1024，肘部目标限制 512–3071。现场三侧扩展来源为 [2055,949,3151,3097,2531,2494]，不是新的动力极限测量。历史显示角度、双肩偏差身份、独立夹爪及保存文件保留。

常规有效上电周期只回位一次。目标 IDs11/12/13/14/15/1 = 2044/2009/2087/2080/2562/2522 tick，速度 80 tick/s、加速度 raw5、最终精度 ±8 tick。首次完整读前最多清理 4096 字节，每轮 128 字节、最长 500 ms，并等待连续 20 ms 无字节；安静后任何读取错误按原规则故障，不重试运动。运行中总线错误不会回到清理流程。

手动持续控制每次按住只下发一次合法方向终点；松手或 500 ms 看门狗最多一次当前位置保持。双肩共享行程距离，从配对和 4096 出发实际低/高端为 949/3147 和 3071/1025；从配对和 4100 出发为 949/3151 和 3071/1029。未为匹配两个独立端点而重新标定。

既有 T546 是独立、明确发起的带电回保存姿态入口。必须已健康停稳、六只扭矩开启、保持已初始化、退出大范围模式，故障须先走 T542 等适用的明确接管流程。请求包含一次性 token、递增 request_id、六只 expected 位置及 saved_pose_path_clear 确认。三次稳定反馈后只写一个完整六轴目标，不切换扭矩。T545 停止仍可用；停止、运行故障、丢失回执都不重放动作。startup_trigger 区分 power_cycle/requested；较早首故障保存到 previous_startup_diagnostic，完整反馈可读，短报文由电脑缓存保留已验证的历史证据。正常上电完成后无需再点此按钮，打开程序、握手、开始控制都不触发它。

构建：python -m platformio run -d firmware。原生验证：python tests/run_offline.py --label frozen。默认离线部署计划：python host/deploy_manual_range.py --output REVIEW_DIRECTORY。实际部署由原协调者另行处理，不运行旧一次性脚本。下载配置为 host/settled-rom.cfg，采用 0.3.12 本次实际成功的握手序列。

交付及实机计划见 D:/arms/work/robot_control/envelope-recovery-1.0.14/verification.md 和 D:/arms/releases/hardware-plan-envelope-recovery-1.0.14.md。
