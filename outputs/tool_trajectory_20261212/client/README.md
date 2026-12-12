# dev14 定时轨迹匹配客户端

这是独立固件候选的匹配客户端，未部署、未刷写。只接受 `2.0.0-rc.9-dev.14`；定时轨迹要求能力 `timed_trajectory_v1`，应用配置名称保持 `tool-trajectory-dev14`。本轮实现与离线验证见 `../reports/service-implementation.md`、`service-tests.log`；原 REVIEW/SERVICE_DELIVERY 是 dev13 来源记录。

定时轨迹 API 在已经 open/begin 的同一服务实例上调用：

```python
result = service.follow_trajectory(
    points,
    start_ticks=measured_start,
    speed_ticks_s=40,
    acceleration_raw=2,
    cancelled=cancel_event.is_set,
    feedback_validator=model.check_feedback,
)
```

`points` 是有限或滚动生成的可迭代对象，每项恰好为
`{"t_ms": 700, "targets_ticks": [2138, 2059, 2037, 2195, 2663, 2510]}`。
`t_ms` 从整条轨迹的主板起点累计，严格递增且不超过 120000；追加规划段不能重新从零计时。
起点必须来自新鲜反馈，各轴与当前实际值偏差不超过 2 tick；初始肩部可有真实残差，所有未来路点双肩之和必须为 4096，夹爪全程保持实际起点。速度检查涵盖第一段纠正肩残差所需时间，并以 begin ACK 的实际起点重验首批。上述例子从 follower=2029 变为 2037，在 12 tick/s 时至少需要 667 ms。

服务使用主板 32 点缓冲，每批最多 8 点，2 秒启动预留、约 2 秒续传前瞻，绝不调用阻塞式 move_pose 循环。生成器在独立线程中执行，读取队列最多 8 点，服务本批最多 8 点，生产者还可能持有 1 点。生成器应及时返回，且不能操作通信对象；Python 无法强制中断用户迭代器中的阻塞代码，但停止后该生产者不能发送任何运动命令。生成器等待和运行总时长受现有服务超时约束。

`cancelled` 是快速、取消后持续返回 true 的函数。应用因取消提前结束生成器时，也必须同步设置此取消状态：普通 StopIteration 表示有限路径自然结束。取消在首条命令前返回 `interrupted`；开始后走现有 stop/release 保持路径，随后返回 `interrupted`，不会将截断路径报告为 `completed`。外部 `stop()` 同样有优先权。自然结束允许空批次补发 final 封口，只有主板确认端点停稳且服务复核三个不同时间戳样本后才返回 `completed`。

`feedback_validator` 可省略；提供时接收六个实测 tick，在新鲜起点、ACK 实际起点和运行状态检查中调用，拒绝时抛异常。主应用用它校验实际标定范围和更严格的双肩约束；函数必须快速返回且不执行 I/O。迭代器异常、路点或反馈校验失败、通信失败都会尝试停止已开始的缓冲轨迹，原异常向上传递，停止失败另存 `cleanup_error`。停止验证不受该回调阻拦，不改变现有扭矩语义。

115200 波特率下，建议规划段不少于 100 ms。20 ms 密集路点的平均发送速率可能低于消耗速率；此时主板有界下溢并保持，不会重试或外推。离线串口时间模型验证了 80 点、100 ms/段的滚动传输，不代表实机到位或实时性验收。

默认只生成计划，不导入pyserial、不发现或打开端口。所有五逻辑轴的合法整数目标均可选择此反馈模式，普通肩目标自动配对，保存HOME保留独立六值。几何角度仍是相对保存HOME的编码器角，不是DH机械角；夹爪角度不是mm开度。

```powershell
python feedback_control.py --axis elbow --target-ticks 2040
python feedback_control.py --angle-json '{"axis":"elbow","home_deg":0}'
python feedback_control.py --angle-json '@request-angle.json'
python feedback_control.py --axis shoulder --target-ticks 949
```

`--angle-json`与`--target-ticks`互斥。JSON恰好包含axis和home_deg；tick输入另需--axis。角度先检查原始范围再量化到tick，不借四舍五入跨越限位。合法tick范围：base0..4095、shoulder leader949..3071/follower对应1025..3147、elbow512..3097、wrist700..3396、gripper2047..3150。执行时还会按当前板端EEPROM/profile交集复核原目标及drive。

实际执行必须显式给出端口、新结果文件及本次现场条件。CLI在任何硬件访问前以独占x模式预留并写入初始记录；已有文件或不可用目的地会拒绝，执行函数调用次数为0，原证据不覆盖。动作与异常结果都写回同一个预留句柄。命令示例只描述入口，不代表当前已获运动许可或已验证全行程无碰撞。先由主方完成候选刷写与USB核验并确认本次允许窗口，再执行已批准目标：

```powershell
& 'D:\arm-rebuild-20261129\.venv\Scripts\python.exe' feedback_control.py --axis elbow --target-ticks 2040 --execute --port COM3 --workspace-clear --physical-stop-ready --maximum-displacement-ticks 100 --output '..\runs\feedback-one.json'
```

`--maximum-displacement-ticks`只限制**主舵机原任务目标相对起点的位移**，保持现有API语义。它不是实际运动或drive上限：终端drive可能沿原方向再延伸最多32tick；肩follower的目标由4096配对计算，须按其独立起点另核对位移和drive余量。计划输出`displacement_limit_scope`、`dynamic_drive_extra_ticks=32`、`actual_motion_limit_guaranteed=false`及肩follower目标。现场允许窗口应覆盖这些额外余量；该参数不能单独作为六舵机实际运动/碰撞授权范围。所有原目标和drive仍受实时限位与板端安全判据约束。工具不自动recover、HOME或重试；已有故障会拒绝，交主方明确处理。

夹爪闭合默认不进行终端加力修正，保留接触锁；若明确为空夹爪自由闭合试验，必须同时给 `--allow-empty-gripper-close --empty-gripper`，API也须显式 `empty_gripper_free_motion=True`。服务只在实际夹爪闭合方向才把true写上总线；其他轴不可使用该许可。已存在接触锁仍会拒绝闭合。

Python API：

```python
from arm_absolute_client.transport import SerialTransport
from control.service import UnifiedControlService

service = UnifiedControlService(SerialTransport('COM3', timeout=.65))
try:
    service.open()
    service.begin(workspace_clear=True, physical_stop_ready=True)
    result = service.move_axis_feedback('elbow', 2040,
        maximum_displacement_ticks=100)
finally:
    service.close()
```

此API例中的现场布尔值须来自当前真实确认，不能由调用者无条件硬编码。停止使用同实例的`stop()`，不等待动作operation锁；失败关闭沿用原停止/串口释放路径。输出记录原任务目标、当前drive、实际反馈、trim序列与完整脱敏事件。关闭失败、停止未验证与动作失败分别记录。

离线测试：

```powershell
python -m unittest discover -s tests -v
```

标准库回放覆盖0/1/2次trim、计数/偏置/身份/时限篡改、重复帧、限位、双肩、goal寄存器、停止与故障。另一个测试编译实际候选C++ JSON CLI并通过此Python服务完成25tick欠行程的两次内部trim；不打开设备、不安装任何依赖。该测试需已有PATH中的g++与dev9现成ArduinoJson include。


## 显式独立HOME反馈

旧 `service.home()`、arm_absolute_client/home.py 和旧 home wire operation 已删除；显式 HOME 唯一使用 `service.home_feedback()`，不回退旧路径。新路径首写原保存六值、零静态offset，不叠加旧HOME表；后续仅本次动作内按新鲜反馈最多两次同步更新，各参与舵机每次≤16、累计≤32tick。方向、原目标和原deadline冻结，三新鲜六轴原目标±8后继续2秒稳定观察。

当前可选身份固定为2026-12-03保存的 `[2040,2040,2049,2140,2567,2514]`，hash `636754105121faf1c892be1582907b2a5916fdef77d53ed8b554bb1dbf5cbb5b`。历史2026-11-28六值 `[2044,2009,2087,2080,2562,2522]` 及文件hash `40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f` 保留展示，不能把它当作当前home_hash或通过此入口迁移。需要旧姿态时另审身份/配置变更，不自动更改这两份记录。

默认plan示例：

```powershell
python feedback_control.py --home-feedback --home-hash 636754105121faf1c892be1582907b2a5916fdef77d53ed8b554bb1dbf5cbb5b
```

执行还需 `--execute --port COM3 --workspace-clear --physical-stop-ready --empty-gripper --output <new.json>`；现有独占输出预留不变。`--home-feedback`与tick/角度输入互斥，必须明确hash；不能省略或提供历史记录hash。`--empty-gripper`是明确本次空爪自由行程许可，CLI执行时必须有，才发送 `empty_gripper_free_motion=true`。Python API默认false，可保留夹爪闭合原接触语义，绝不绕过contact_pending；不因为某轴停止就称抓稳。

```python
result = service.home_feedback(workspace_clear=True, physical_stop_ready=True,
    expected_home_hash='636754105121faf1c892be1582907b2a5916fdef77d53ed8b554bb1dbf5cbb5b',
    empty_gripper_free_motion=True)
```

调用方须依据本次真实现场条件提供这些值。HOME反馈无需begin；若同实例已持manual lease，先结束原lease、join心跳并验停，再一次home_feedback；不会调用recover或另发旧home。任何停止/故障/超时只按同实例停止合同退出，不自动重试、纠偏或回位。

完整状态的 `home_feedback` 由capability `bounded_home_feedback_correction`约束，policy为`bounded-home-feedback-40-2-v1`。闲置为null；新HOME模式可省略未用terminal_feedback，但terminal模式不得借此缺少证据。原任务、drive、每轴offset、trim序列、停止是否验证和cleanup结果分别保留。

停止新增 `stop_evidence`、policy `fresh-position-hold-v1`、capability `verified_stop_position`。`goal[6]`是实际寄存器drive；`reference_goal[6]`是位置验收参考，二者可能因合法补偿相差24tick。客户端核对当前编码器相对reference_goal≤8、存在时goal寄存器等于goal，并要求三独立新鲜quiet帧与板端verified；不会把encoder-drive误差当作原任务误差，也不会仅凭stationary报告停止成功。停止后不会发送新的纠偏动作。

版本、原生协议和客户端均为离线候选；本次没有PID/死区/EEPROM写入，不把I0认定为已证实根因。dev13 固件统一由新 home_feedback 策略处理启动与显式HOME；客户端不发送旧 home。两套身份历史另存 home_identities.json。
