# 通信原因确认及首次动作提案

2026-12-11 20:10（Asia/Shanghai），用户确认12V接通后，执行一次只读hello+status，未建立运动租约，未发送控制命令。USB身份确认后由既有arm-rebuild/1客户端访问COM3；DTR/RTS在打开前均设false，未复位，正常关闭。没有新安装依赖。

实际板上固件2.0.0-rc.9-dev.10，状态ready，电压12096mV，六轴扭矩均开启，stationary=true、feedback_valid=true、feedback_age_ms=1，fault_active=false、lease=false。当前仍保留历史fault_event_id=10，不把历史故障记录误判为活动故障。六舵机ID顺序11/12/13/14/15/1，实测位置2039/2032/2057/2137/2568/2510tick。

旧Arm Studio 1.0.16-angle使用T510/T520和roarm-servo-console协议，实际板使用arm-rebuild/1，因此旧界面超时与协议不匹配一致。不能通过重复旧连接解决；本次没有修改旧界面或固件。当前控制端口已释放。

hello与status之间target_writes、hold_writes、startup_attempts变化全部为0；当前反馈的6条samples均valid=true且error=0。每个事务约0.59秒，主机往返耗时不能解释为1ms跨设备同步精度。记录见evidence/robot-readonly-powered-01.json。

主agent拟定只转底座的一次首步验证，子agent只读核对匹配dev10的候选源码，详见first-motion-review.md。已用既有runner.plan纯函数生成config/first-base-check.plan.json，没有运行execute。

待确认方案：ID11从2039到2073tick，目标变化+34tick=2.9883°，普通运动速度22tick/s=1.9336°/s，加速度寄存器1。其余姿态轴及夹爪不下发新运动目标，不自动回零或返回起点，不自动重试/故障恢复。预计drive与requested均为2073，无静态补偿或动态终端追加；既有feedback_control.py固定40/2且可能追加32tick，不用于此方案。

这是目标变化，不是物理硬限位：固件到位容差±8tick，即可能接受相对起点+2.2852°至+3.6914°。begin/end必要时会写当前位置保持；接管或异常保持可能使用80tick/s=7.03125°/s、寄存器加速度5。不能承诺全过程都以1.93°/s或零保持写入。若用户不能接受该行为，应先改工具/控制策略，不执行。

用户需确认本次单次动作、板固定牢靠、板和机械臂扫过区域净空、手离开且具备现场停止条件。此前电源、尺寸确认不是运动许可。执行前须再次获取新鲜反馈，起点变化则中止重新核对。尚未运行任何运动。

一次性入口handeye/first_motion.py默认只输出计划；只有明确execute、confirm-motion、workspace-clear、physical-stop-ready、board-secured和新输出文件齐备才会构造控制客户端。它绑定审阅过的service源码哈希、固件与USB身份，检查起点、目标和drive，禁止第二次move_axis及home/recover/动态修正，异常时走一次close/end。输出必须先独占创建，避免成功动作后才发现证据无法保存。现场授权尚未取得。

已实际运行默认计划CLI，device_access=false。新增12项离线测试覆盖无授权/输出冲突时不构造硬件、单次22/1调用、起点变化、活动故障、错误drive、动作失败不重试、异常关闭、begin/end回复失败与脱敏异常ACK；加上既有41项，共53项通过。FakeService测试不证明载板实机运动或真实停止距离。

独立复核发现end()返回封装结果而非原始状态，导致正确停住也会报错；最初FakeService结构掩盖了它。按真实结构建立回归后出现1失败、1错误，修正后全部通过。另已修正异常ACK保存及CLI参数清单。dev10字段是command_targets而非drive_targets，且不能传compensation_ticks=0，均已按真实API修正。

本步骤用于核对载板后的方向和停稳反馈，并非手眼标定完成。FK几何、末端坐标系与帧/位姿配对仍待核验；不得将该只读反馈与早先相机帧拼成同步样本。
