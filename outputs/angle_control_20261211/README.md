# 机械臂角度控制与安全复位

**2026-12-12 新增 CAD 固定虚拟 TCP**：按照最新要求，直接从刚性本体基准和 CAD 尺寸定义 TCP，不依赖相机或原 HOME 开度。运行 `main.py tcp-cad`，或在工具页点击“CAD固定TCP坐标”，查看已交付 STEP 姿态下的基座坐标 **(354.524, -0.780, 226.608) mm**。B 原点是底座回转轴于肩关节轴高度处，非底板底面。`main.py tcp-cad --joint-deltas-deg 0 0 0 10` 可离线计算相对 CAD 姿态腕部右手旋转 10° 后的坐标，不连接设备、不接受编码器角度。此入口使用真实 CAD 名义几何；原 HOME 测量记录、下方 Mock 运动模型和硬件驱动保持独立，未冒充已经完成实机映射。详见 [CAD固定TCP说明](docs/tcp-cad-fixed.md)。

新增固定 TCP **离线资料入口**：`main.py tool-calibration <record.json>` 输出 missing/incomplete/invalid/complete 四种状态、待补字段及坐标换算结果；GUI 工具页可“载入TCP资料”。输入包含明确腕 CAD 参考系、原 HOME 左右指尖参考点、工具轴方向和独立 CAD 腕系到程序腕系变换，逐项区分 cad/measured/synthetic 来源。详见 [输入与坐标约定](docs/tcp-calibration.md) 和 [空测量模板](config/tcp_measurements.template.json)。当前运动模型仍是 **synthetic 100 mm**，与导入的 CAD/实测资料独立；完整 measured 记录也不会开启实机 XYZ，仍需测量验收与硬件同步轨迹能力。

2026-12-11 增加**工具坐标 / 固定TCP**页签，支持工具系 XYZ 增量预览、Mock执行、按住连续插值与独立 T 控制。TCP 按用户确认定义为原 HOME 夹爪开度（ID1=2514 tick）下的两指尖参考中心，固定于夹爪本体；后续张合不移动坐标原点。

工具方向为 X 前、Y 左、Z 上，标准右手系。仿真水平向前、底座几何角0°时，工具坐标与基座坐标同向；腕部俯仰后局部“上”随工具一起转动。`+T` 张开对应夹爪 tick 减小，`-T` 闭合对应 tick 增大，夹爪角度沿用原定义。

**本次空间控制通过离线验证，实机XYZ尚不可用。** 实际工具偏移、安装朝向和几何零位尚未测定；不能通过修改 `verified` 标记开启实机XYZ。模拟工具长度100 mm、安装roll=180°仅用于明确的数值验证，不是实际夹爪测量结果。独立 T 沿用已有硬件服务和限位；本次未连接设备、重启活动控制窗口或驱动实机。详见 [工具坐标交付说明](docs/tool-frame-delivery.md)。

可直接离线运行：

```powershell
$toolPython = 'D:\arm-rebuild-20261129\.venv\Scripts\python.exe'
Set-Location 'D:\arms\outputs\angle_control_20261211'
# 默认未连接的Mock窗口，切换到“工具坐标 / 固定TCP”页签。
& $toolPython main.py gui
# 纯数值预览，不构造控制器、不连接设备。
& $toolPython main.py tool-plan 10 0 0
# 默认Mock：沿当前工具前方移动10mm。
& $toolPython main.py tool-move 10 0 0
# 默认Mock：夹爪张开3度，固定TCP不动。
& $toolPython main.py tool-gripper 3
# 120场景方向矩阵；只创建Mock，结果写入reports。
& $toolPython tools/validate_tool_simulation.py
```

图形窗口保留关节控制页。工具页按住期间持续运动，松开、移出、失焦、隐藏、切换页签、Esc或空格停止；停止后的同一次鼠标按压不会重新启动。XYZ连续运动目前是Mock中的单一活动轨迹插值，未宣称现有固件支持连续笛卡尔伺服。速度输入仍为关节角速度上限°/秒，不是TCP毫米/秒。

本项目适配当前 RoArm-M2 改装机械臂及主板 `2.0.0-rc.9-dev.9`，提供 Python + Tk 图形窗口、命令行、Mock 驱动、真实串口驱动和单元测试。默认 Mock、默认未连接；导入模块、打开窗口、连接或发生故障都不主动发送复位指令。

用户已确认**暂不改变初始位置**。交付配置的安全姿态仍是原保存 HOME，不会把 2700、1800 等示例自动分配给任何关节。

## 硬件与单位

- 六只舵机，五个逻辑控制通道：底座 ID11；肩部 ID12/13 联动；肘部 ID14；腕部 ID15；夹爪 ID1。两只肩舵机分别反馈，不能当作两个独立可随意操作的关节。
- USB 串口，115200 bps，逐行 JSON，协议 `arm-rebuild/1`。本程序使用已有定制协议，不能混用原厂 `T=...` 指令。
- `4096 tick = 360°`，`1 tick = 0.087890625°`。
- 显示角度 = `(实际 tick − 本轴原HOME tick) × 360 / 4096`；输入 tick = `round(原HOME tick + 输入角度 × 4096 / 360)`。正方向表示编码器tick增加。
- 角度是**以原HOME为参考的舵机编码器转角**，不是已完成外部量具标定的 DH 关节角或末端 XYZ；夹爪角度也不是夹爪开口毫米数。
- 加速度采用舵机原始值 `1–20`，未将其伪装成已知的 `°/s²`。速度输入为 `°/s`，转换为 `1–200 tick/s`，范围约 `0.087890625–17.578125°/s`。

| 通道 | 角度0参考/tick | 物理profile内tick范围 | 相对HOME的默认角度范围 |
|---|---:|---:|---:|
| 底座 J1 | 2040 | 0–4095 | −179.296875° 至 +180.615234375° |
| 肩部 J2 主轴 | 2040 | 949–3071，且需符合从肩交集 | −95.888671875° 至 +90.615234375° |
| 肘部 J3 | 2140 | 512–3097 | −143.0859375° 至 +84.111328125° |
| 腕部 J4 | 2567 | 700–3396 | −164.091796875° 至 +72.861328125° |
| 夹爪 | 2514 | 2047–3150 | −41.044921875° 至 +55.8984375° |

从肩 ID13 的profile范围为1023–3151。普通单轴/多轴肩指令采用 `从肩=4096−主肩`；原保存HOME两肩是独立记录的2040/2049。两者分别处理：**普通五轴全0°姿态的从肩为2056；一键原HOME的从肩为2049**，不能用普通pose假冒原HOME。

例如，底座2700tick对应相对原HOME `+58.0078125°`；1800tick对应 `−21.09375°`。它们是输入示例，不会改写初始位置。

## 直接运行

本机复用已有 D 盘 Python 环境，不需要重新安装应用或刷主板。

```powershell
Set-Location 'D:\arms\outputs\angle_control_20261211'
$anglePython = 'D:\arm-rebuild-20261129\.venv\Scripts\python.exe'

# 打开图形窗口：默认Mock、未连接，不占用COM3
& $anglePython main.py gui

# 或直接运行可视窗口启动器
.\launch.ps1

# 完整离线演示：不会打开任何真实设备，不修改主配置
& $anglePython main.py demo

# 运行核心测试
& $anglePython -m pytest tests -q --capture=sys
```

依赖：Python 3.10+；Mock、控制器和Tk窗口使用标准库；真实串口用pyserial 3.5；测试用pytest。本机已具备这些依赖。`requirements.txt` 和 `requirements-dev.txt` 供其他环境按需安装；Tkinter需随该环境的Python安装，不是pip包。

## 图形窗口

1. 默认选择 **Mock仿真**，点“连接”即可验证软件流程。Mock仅按时间插值，不模拟真实负载、碰撞、接触力、动力学或实际补偿精度。
2. 下拉选择目标输入单位：默认整数 `tick`，可切换为 `角度 °`。切换仅换算输入值，不发送动作。界面同时显示当前实际角度、实际tick、最近请求目标角度、软限位、运动状态、扭矩和异常。
3. 点击“移动此关节”发送单轴目标；点击“多关节同步移动”一次发送五通道组合，对六只舵机反馈分别验收。整组有任何非法值，整组不下发。
4. 速度与加速度在每次动作前验证。角度在量化为tick之前验证软限位，避免小幅越限被四舍五入吞掉；NaN/Inf、bool及非法参数均拒绝。
5. **停止**按钮及空格/Esc走独立优先队列，可中断长时间目标移动或复位。停止请求不排在运动完成之后；只有反馈确认停止，才显示停止已确认。保持扭矩，不用 `T=0` 代替普通停止。
6. “保存输入为安全姿态”需确认，只保存五个输入经联动后的六舵机目标。不会移动，也不会修改主板原HOME。默认自定义复位速度约1.76°/秒，加速度原始值1。
7. “安全姿态设为原HOME”只恢复配置预设，不执行动作。
8. **确认并低速复位**弹窗列出目标tick和速度，明确确认后才发指令；全程可按停止。默认原HOME使用主板已验证的40tick/s≈3.52°/秒、加速度2。
9. 选择“真实机械臂”前，先让旧控制窗口断开并释放串口；勾选现场条件后手动连接。程序只核对指定CP210x端口，不抢占占用者，不关闭其他程序。
10. “断开并释放端口”或关闭窗口时，先请求停止、等待活动任务退出、结束心跳并释放串口。端口真的释放但停止未能确认时，会分别记录两件事；不能把断连后的无反馈写成已停稳。
11. 故障时，顶部与窗口日志显示具体错误代码和消息。故障仍锁存时，“已停止”等后续通知不覆盖顶部错误；断开后标记为“上次故障”，开始新连接后按新会话状态显示。

窗口无未连接状态下的设备轮询。连接后的独立心跳负责板端900ms租约；UI每100ms读取本地快照，不直接交易串口。已断开时，保留值是“最后反馈”，不当作实时状态。

## 配置文件

`config/arm.json` 是可读 JSON；完整字段说明见 [config/README.md](config/README.md)。

- `identity`：绑定固件、原HOME hash、普通补偿表及HOME补偿表身份，防止误用不匹配主板。
- `servo_limits`：六舵机允许范围，只能在既有profile内收窄。
- `axes`：五个通道的角度软限位，也只能收窄。配置和安全姿态必须相互兼容。
- `motion`：普通动作默认速度 `speed_deg_s`、加速度 `acceleration_raw`。
- `safe_pose`：`board_home` 或 `custom`，保存六个目标tick、独立复位速度及加速度。

默认安全姿态：

```json
{
  "type": "board_home",
  "targets_ticks": [2040, 2040, 2049, 2140, 2567, 2514],
  "speed_ticks_s": 40,
  "acceleration_raw": 2
}
```

`board_home`参数必须与当前板端能力相符，不能只改JSON就假称主板HOME采用了不同速度。`custom`可以配置1–40tick/s的低速，必须符合普通双肩配对与全部限位。保存过程先验证、写同目录临时文件、fsync，再原子替换；错误配置不静默回退为别的目标。

## 命令行示例

以下全部默认Mock。每条运动命令建立自己的显式会话，结束后断开；绝不自动回HOME。运动中按Ctrl+C请求停止并清理。

```powershell
# 默认Mock：单关节角度
& $anglePython main.py move-axis base 10 --speed 3.515625 --acceleration 2

# 默认Mock：直接输入整数tick
& $anglePython main.py move-axis base 2700 --unit tick

# 默认Mock：五轴顺序为底座/肩主轴/肘/腕/夹爪
& $anglePython main.py move-pose 0 -5 -5 2 0 --speed 3.515625 --acceleration 2

# 保存自定义软件安全姿态，仅改配置，不连接硬件
& $anglePython main.py save-safe 0 -5 -5 0 0 --confirm

# 保存原HOME为安全姿态，仅改配置
& $anglePython main.py use-home --confirm

# 默认Mock：必须明确确认复位
& $anglePython main.py reset --confirm

# 读取Mock会话状态
& $anglePython main.py status
```

真实硬件需显式选择驱动并确认现场条件，例如：

```powershell
# 这是实际动作命令；仅在现场准备和端口释放完成后由操作者执行
& $anglePython main.py --driver hardware --port COM3 --site-ready move-axis base 1

# 这是实际回位命令，仍需独立--confirm
& $anglePython main.py --driver hardware --port COM3 --site-ready reset --confirm
```

## 异常与实际能力边界

通信超时、断连、舵机报错、陈旧反馈、到位超时或协议异常时，控制器锁定后续目标，保留首个失败、反馈与一次停止尝试。没有自动重试、回退、重连或故障后复位。若线缆已断或反馈无效，软件无法确认停止；日志保留 `stop_unverified`，不伪报安全状态。故障处理完成后可显式断开检查，再由用户新建连接；重新连接本身不复位。

程序复用已验证dev9服务和专用协议，电脑仅发送原目标，主板按已有规则自动选择补偿。普通多轴move_pose和非40/2参数尚未完成同等实机补偿标定，可能返回真实停滞或包络故障；程序会中止，不放宽±8tick标准。配置某姿态为“安全姿态”表示操作者的预设，不等于软件已证明任意起点到它的路径无碰撞。

**应用本身不自动复位，但现有主板在接回12V动力电源时自动HOME的行为仍存在。** 本次未更新固件，不把电脑“不主动发送HOME”冒充成取消了板端上电动作。程序启动/连接不切换DTR/RTS触发复位。

## 目录与验证

```text
angle_control_20261211/
├─ main.py                   图形/命令行总入口
├─ launch.ps1                默认未连接Mock图形启动器
├─ requirements*.txt         实机依赖与测试依赖说明
├─ config/
│  ├─ arm.json               限位、身份、运动参数、安全姿态
│  └─ README.md              字段说明
├─ app/
│  ├─ model.py               角度换算、限位与原子保存
│  ├─ controller.py          异步控制、故障锁定、停止与日志
│  ├─ drivers.py             真实硬件适配
│  ├─ mock_driver.py         可中断Mock与异常注入
│  ├─ gui.py                 Tk窗口
│  ├─ cli.py                 命令行及完整离线演示
│  └─ REVIEW.md              独立复核
├─ runtime/                  dev9服务与协议副本，含本次HOME反馈适配
├─ tests/                    模型、驱动、控制器、GUI核心测试
├─ reports/                  测试/Mock演示/来源hash/交付记录
└─ runs/                     脱敏JSONL会话日志
```

测试覆盖正常单轴/多轴、HOME与普通肩配对差异、越限/非数值、速度/加速度、复位确认、配置保存、原位保持、运动及复位可中断、排队动作取消、超时/断连/报错/陈旧反馈/到位超时、故障后拒新目标、单次停止及端口释放、默认未连接GUI、tick/角度切换和取消确认。Mock不是真实机械臂运动精度证明。

初次交付验证：89项通过，另5个子场景通过；完整Mock演示11项检查通过。初次交付的8个runtime来源文件与已有dev9手动控制项目逐字节一致，原始来源清单在 `reports/runtime-sources.json`。该清单及原ZIP保留为初次交付记录，不代表下面修复后的当前源码。

### 2026-12-11 HOME反馈格式与故障显示修复

现场日志中的 `home_goal_register_mismatch` 暴露了格式适配问题：dev9 的 `current_raw` 状态采样没有 `goal_position`，旧服务把缺字段误当成目标寄存器不符。当前服务沿用项目已有 HOME 工具的处理方式，首次目标验收和保持结束时通过只读 `safety.motion_precision` 诊断获取六舵机目标寄存器，并核验身份、有效性、采样时间与补偿后的目标。若状态包含完整目标字段，继续直接核验状态中的目标；任何后续已返回目标的不一致仍会失败。

保留单次HOME目标写入、无额外保持写入、反馈健康、到位误差不超过8tick、至少3帧独立静止反馈及2秒持续保持检查。最终诊断之后还必须取得更新的健康状态才报告成功。诊断缺失/无效、过期或目标不符分别显示 `home_goal_diagnostics_invalid`、`home_goal_feedback_stale`、`home_goal_register_mismatch`。

当前修复验证：**118项通过，另5个子场景通过**，其中新增24项HOME协议回归与5项GUI回归。额外验证到位状态与阶段一致、最后读取不得越过超时期限，以及首次/最终诊断期间停止可中断。测试使用内存transport、Mock或禁止设备访问的driver factory。本次修复没有连接串口、清故障、运动或刷机；实机验收待进行。

Windows本机的pytest默认文件描述符捕获在重复创建Tk窗口时两次出现 `init.tcl` 读取失败（文件存在）；使用上方 `--capture=sys` 后GUI及完整测试通过。无需重装Python或Tk。详细记录见 [修复报告](reports/dev9-feedback-fix/修复报告.md)。

桌面“机械臂角度控制-dev9”快捷方式直接启动本目录源码。已打开的旧窗口不会热更新；本次没有关闭或重启连接真实设备的旧窗口。重新启动程序后才加载修复。
