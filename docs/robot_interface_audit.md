# 机械臂反馈、正运动学与坐标系只读核对

日期：2026-12-11。用途：眼在手外标定的机器人侧接口审计。本文为主任务的独立子任务交付，不递归分派。

## 独立核对计划及主计划互审

1. 读取 `D:\arms\AGENTS.md` 和 `接续说明.md`，以本次指定的 `outputs/angle_control_20261211/main.py gui` 为入口，沿实际导入链查反馈来源、角度换算及是否存在 FK。
2. 查找现有纯计算模型，逐项核对舵机与逻辑关节、长度单位、零位/方向、基座/末端定义及几何实测证据。
3. 给出 `T_base_ee` 的可实现接入路径，明确已有接口和仍缺的适配；离线验证角度换算、候选坐标系及退化条件。
4. 只写本文。串口、相机、网络控制端点和运动均不访问；不实例化控制器、不运行 GUI/demo，不修改既有项目。不写协作登记、资料库副本或 Git 元数据，提交整合由主 agent 在新项目统一处理。

对主计划“相机实测 → 只读 FK 审计与离线工具并行 → 板规格和单步运动方案 → 用户确认后实采求解”的意见：**顺序可行，但 FK 审计目前不能判定为实机几何已通过。** 离线工具可继续用明确标识的合成位姿验证；正式求解前应确定机器人基座、固定末端刚体、标定板安装和对应关节模型。“单步”应指逐个确认的采样姿态，而不是整套数据始终只动同一关节。需要底座与俯仰的非共轴相对转动；不能以重复拍摄、夹爪开合或仅肩肘腕变化替代。本文的独立计划与该主计划已完成上述对照，交由主 agent 复核整合。

## 结论

- 当前角度 GUI 提供六只舵机的真实位置反馈和五个控制通道，但**没有现成的完整 `T_base_ee` 输出**。六只舵机对应四个影响末端刚体位姿的关节，加一个夹爪开合通道；双肩舵机共驱一个关节。
- 当前 GUI 的角度是“相对保存 HOME 的编码器角度”，不是几何关节角。旧 FK 的底座方向相反，且各关节零位不同，直接接入 GUI `angles_deg` 会产生错误位姿。
- 存在可复用的离线 FK：`D:\arm-rebuild-20261129\desktop\spatial.py` 的 `ArmModel`；另有旧 Arm Studio 的 `backend/kinematics.py`。它们输出 TCP 位置和一个俯仰角，不是经过法兰坐标核验的 SE(3) 矩阵。
- 已检查的默认模型明确将 `geometry_verified / mapping_verified / tcp_verified` 设为 `False`。旧 Arm Studio 实物参数中的工具尺寸为 `null`，且没有发现该程序的 `data/installed-geometry.json`。补偿表通过、到达目标 tick 或仿真 FK/IK 往返通过，均不能证明三维几何和 TCP 已实测标定。
- 可以实现明确标注为**未实测的虚拟腕坐标系**，从实际 ticks 构造候选 `T_base_ee`，供离线工具和接入测试使用；在机械几何、关节轴方向及末端刚性关系核验前，不应标成可用于真实定位的已验证位姿。

## 1. 当前入口与反馈链

下文路径别名：

- `ANGLE = D:\arms\outputs\angle_control_20261211`
- `STUDIO = D:\arms\outputs\robot_control\Arm-Studio-1.0`
- `SPATIAL = D:\arm-rebuild-20261129\desktop\spatial.py`

| 层级 | 准确位置与接口 | 审计结论 |
| --- | --- | --- |
| 启动 | `ANGLE/main.py:1` → `app/cli.py:67,85` → `app/gui.py:20` 的 `AngleWindow` | 用户指定的运行入口；本次核对磁盘源码，没有读取运行进程内存或重启窗口 |
| GUI | `app/gui.py:171,208` 的 `poll()` | 每 100 ms 消费本地状态；UI 刷新不等于新硬件采样 |
| 控制器 | `app/controller.py:73` 的 `AngleController.snapshot()` | 复制驱动快照，添加 `angles_deg / follower_angle_deg / mode` 等字段；没有 FK |
| 驱动 | `app/drivers.py:78` 的 `HardwareDriver.snapshot()` | 返回服务的本地副本，无串口交易；断开时将 `feedback_valid=False` |
| 服务 | `runtime/control/service.py:200` 的 `UnifiedControlService.snapshot()` | 返回脱敏的 `_latest`；`_request()` 在 101–115 行才会真正收取新反馈并更新缓存 |
| 主动状态交易 | `runtime/control/service.py:194` 的 `status()` | 有租约时发 `heartbeat`，否则发 `status`；不是无副作用的缓存读取，本次不调用 |
| 传输 | `runtime/arm_absolute_client/transport.py:23,42` | USB 串口 115200，逐行 JSON；`protocol.py:11` 为 `arm-rebuild/1`，不是旧厂商 `T` 协议 |

`app/drivers.py:19–37` 把 **ANGLE 自带 runtime** 加入 Python 搜索路径，并导入其中的 `UnifiedControlService` 与 `SerialTransport`。因此不是自动使用旧 Arm Studio 的 FK，也不是自动使用 SPATIAL。静态检索当前 `app/` 与 `runtime/` 没有发现运动学/FK调用；`geometry()` 命中只是 Tk 窗口尺寸。

必须区分的数据字段：

| 字段 | 含义及用途 |
| --- | --- |
| `ids` | 应为 `[11,12,13,14,15,1]`，必须随反馈核对顺序 |
| `positions` | 六只舵机当前编码器位置，FK 的输入；`protocol.py:137–154` 验证六元素结构 |
| `speeds / moving / stationary` | 停稳判据的组成部分；一个 `reached` 不能代替新鲜、健康、稳定反馈 |
| `samples[i].id / valid / error / at_ms / raw` | 每只舵机的有效性、采样时间与原始反馈；服务 `service.py:162–174` 检查对应项 |
| `feedback_valid / feedback_age_ms` | 收到状态时的板侧反馈有效性与年龄；缓存不主动老化，必须另记主机收到时刻和读取时刻 |
| `board_time_ms / feedback_number` | 当前协议某些分支支持，但不能假定每个普通状态都提供；缺失时保持缺失，不伪造同步时间 |
| `targets / target_angles_deg` | 请求目标或 UI 最近目标，不是实测位置；`drivers.py:74,86` 有从补偿请求或位置回退的逻辑，不应用于 FK |
| `board_compensation.requested_targets / drive_targets` | 期望目标与补偿驱动目标；`service.py:335–339` 将它们与 `positions_ticks` 分开，不能把补偿再叠加到实测位置 |

当前配置 `config/arm.json:4` 和服务 `service.py:14` 绑定 `2.0.0-rc.9-dev.9`，HOME 身份及普通/HOME补偿表也绑定；这证明磁盘程序的要求，不等于此刻板上固件或已加载进程已核验。`reports/dev9-feedback-fix/verification.json` 明确记录本次修复为离线、`restart_required=true`。当前 `service.py` 的 SHA 与该修复记录一致，但与早期 `reports/runtime-sources.json` 的复制时 SHA 已不同，不能再把后者的 `copied_without_changes=true` 当作当前逐文件事实。

读取最新文件名的历史运行日志 `runs/angle-20261211-143641-d7e35d.jsonl` 时，观察到 16 条事件，末尾有 `disconnected / closed`，最后保存的反馈为 dev9、`state=cancelled`，且没有板时刻/反馈编号。**这是历史文件，不是目前窗口的实时状态，也不能作为本次相机图像的机器人位姿。** 本次不推断用户所说当前窗口已经关闭。

对外接入限制：现成的 `snapshot()` 都是**同一 Python 进程的对象方法**，当前程序没有已核验的跨进程只读快照导出接口。新进程重新创建 `AngleController` 还会创建日志；`HardwareDriver.connect()` 在 `drivers.py:182–188` 执行 `open()` 后会 `begin()` 获取控制租约，不能拿它当“仅取一个姿态”的只读接口。后续应由原串口持有者导出带主机时间的脱敏快照，或在另行确认释放占用后采用专门只读采集；本次没有实现或调用这些路径。

## 2. 自由度、单位和角度映射

| 通道 | 舵机 ID / 位置索引 | 物理作用 | 独立末端位姿自由度 |
| --- | --- | --- | --- |
| base | 11 / 0 | 基座偏航 | 1 |
| shoulder | 12、13 / 1、2 | 双肩共同驱动一个肩关节 | 1 |
| elbow | 14 / 3 | 肘关节 | 1 |
| wrist | 15 / 4 | 改装腕部；现有 FK 假定为俯仰轴 | 1；实际轴系仍须核验 |
| gripper | 1 / 5 | 夹爪开合 | 不增加腕部刚体位姿自由度 |

证据：`ANGLE/app/model.py:11–17,227–238`，SPATIAL `ArmModel.__post_init__:323–325`。所以应描述为“四个姿态关节加夹爪”，不能表述为六自由度，也不能认为能任意独立设定 xyz/roll/pitch/yaw。

一圈 4096 tick，`k=360/4096=0.087890625°/tick`。这只是编码器量化，不是实际关节角或末端定位精度。速度是 `tick/s` 或 `degree/s`；`acceleration_raw` 是舵机寄存器单位，不能直接称为 `degree/s²`。

当前 GUI 角度：`a_gui=(tick-home_tick)*k`。保存 HOME 为 `[2040,2040,2049,2140,2567,2514]`，GUI 五通道均以其对应主舵机为 0°。旧 FK / SPATIAL 默认映射如下：

| 几何角（degree） | 从实测 tick 直接计算 | 从 GUI 角度换算，仅适用于当前默认映射 |
| --- | --- | --- |
| yaw | `180 - positions[0]*k` | `0.703125 - a_gui_base` |
| shoulder | `positions[1]*k - 180` | `a_gui_shoulder - 0.703125` |
| elbow | `positions[3]*k - 90` | `a_gui_elbow + 98.0859375` |
| wrist | `positions[4]*k` | `a_gui_wrist + 225.615234375` |
| gripper | `positions[5]*k - 90` | `a_gui_gripper + 130.95703125` |

依据：`STUDIO/backend/kinematics.py:56–60`、SPATIAL `JointMap.angle:285–286` 与 `provisional_model:435–439`。建议始终从 ticks 经模型映射，避免界面换算后再逆换算。

普通目标双肩关系为 `ID13=4096-ID12`；保存 HOME 是独立实测记录 2040/2049，总和 4089。不能把原 HOME 的 ID13 改成 2056，也不能将实际从肩反馈覆盖为公式值。SPATIAL `angles_from_ticks:341–348` 使用主肩推算几何角，另以双肩和偏差不超过 20 tick 作一致性检查；此 20 tick 是该候选函数的代码阈值，不是已验证的标定精度。实际弹性变形、受载偏差和双肩不同步需要保留原始样本评估。

## 3. FK、坐标系、法兰与 TCP

### 3.1 可复用的两个模型

| 模型 | 调用接口 | 输出及可信度 |
| --- | --- | --- |
| SPATIAL | `ArmModel.angles_from_ticks(positions)` → `ArmModel.chain(q)` / `ArmModel.forward(q)` | chain 四个点；forward 返回 `(xyz_mm, pitch_deg)`；默认三个验证标志均 False |
| 旧 STUDIO | `Geometry.from_profile(profile)` → `Geometry.forward(q)` | 同类解析模型，无 base_height 参数；实物 profile 工具尺寸未知，调用应拒绝；example profile 为 synthetic |

SPATIAL 的 `provisional_model()` 使用 `upper_a=236.82, upper_b=30.0, forearm_a=215.99, forearm_b=0.0, tool_a=67.85, tool_b=5.98 mm`，`base_height=0`。函数注释明确“Official TYPE:1 geometry is illustrative for the modified wrist/gripper”。旧 STUDIO 的 example 则把 tool_a 设为 100 mm，不能混用。旧 STUDIO 实物 `profiles/robot.json` 中 tool_a/tool_b 为 null，geometry_verified=False。

`floor_z_mm` 是地面避让阈值，不是坐标变换。SPATIAL 的 base_height 才加进全部 chain 点。两模型没有提供已测量的安装底板原点、机械法兰坐标、腕部固定旋转或实际夹持中心定义。旧资料中有关原厂 URDF 与 TYPE:1 的数值偏移不是本次实测，本审计不把任何历史偏移直接应用到新项目。

### 3.2 代码所定义的解析基座

设 `yaw=b, shoulder=s, elbow=e, wrist=w`，内部三角计算使用 radian，外部接口使用 degree；`p=s+e+w-90°`。

`chain()` 使用 `x=r*cos(b), y=r*sin(b), z=h+base_height`。因此 yaw=0 的径向为 +X，正 yaw 从 +X 转向 +Y，Z 为该模型竖直方向，符合右手约定。原点只能称为**模型基座原点**；它在实物上的位置、正 X 方向及与底板/URDF原点的关系尚未实测。根据模型，肩/肘/腕属于同一径向平面内的俯仰链；不能仅凭轴名断言实物腕轴完全符合此假设。

### 3.3 可准确实现但未实测的 `T_base_ee` 构造约定

统一记号：`T_A_B` 将 B 系坐标变为 A 系坐标，列向量左乘。**源 FK 的位置和工具尺寸使用 mm，新项目交付的全部变换平移统一使用米（m）**；姿态角/旋转向量采用 rad，旋转矩阵本身无量纲，pose 文件标记 `units=m_rad`。令 `ee` 明确命名为 `virtual_wrist`，而非实物法兰。

从 SPATIAL 得到 `q=model.angles_from_ticks(positions)`、`c=model.chain(q)`、`p=q[1]+q[2]+q[3]-90`，定义：

`R_base_ee = Rz(q[0]) @ Ry(p)`

`t_base_ee = c[2] * 0.001`

`T_base_ee = [[R_base_ee, t_base_ee], [0,0,0,1]]`

其中位置乘法按数值向量理解（例如先转为 NumPy 数组），不是 Python tuple 乘浮点数。`Ry(p)` 采用右手主动旋转矩阵：第一行为 `[cos(p),0,sin(p)]`，第二行为 `[0,1,0]`，第三行为 `[-sin(p),0,cos(p)]`；所有 sin/cos 输入先转 radian。该虚拟系的 +Y 为切向 `[-sin(b),cos(b),0]`，原点取模型前臂末端/腕旋转中心。其局部工具偏移同样换算为米：`offset_ee_tcp_m = [-tool_a,0,tool_b] * 0.001`，恰好复现现有 chain 的 TCP：

`t_base_tcp = t_base_ee + R_base_ee @ offset_ee_tcp_m = c[3] * 0.001`

若选择 `ee=virtual_tcp`，可用同一个 R 与 `c[3]*0.001` 构造 T，但必须连同几何版本和 frame 名一起记录，不能把 virtual_wrist 与 virtual_tcp 混合输入求解器。源 FK 的 mm 数值只在适配边界转换一次；禁止只改单位标签而不换算，或对已是米的矩阵再次乘 0.001。**R 的完整轴定义是本审计提出的数学补全，源代码只返回位置与 pitch；它不是源代码已提供或实物法兰已验证的姿态接口。**

眼在手外标定可以选择任一稳定固定在末端刚体上的坐标系，不必强求厂商法兰系：未知但固定的 `T_ee_board` 可由联合求解吸收。如果只是末端坐标固定旋转/平移未知，未必阻止相机外参标定；但错误的连杆长度、非固定的关节轴/零位误差、负载变形会使 G_i 随姿态失真，不能由一个固定板安装变换修复。用于抓取的真实 TCP 仍须另行确定。

## 4. 接入与采样契约建议

已有接口和待实现接口应分开：**已有的是本地快照与位置/pitch FK；待实现的是主机同步快照导出、完整矩阵适配及实物几何核验。** 本文未提供已实现适配器的假路径。

建议新项目接收一个纯数据样本，由离线函数计算矩阵，包含：

- `frame_id, parent_frame=robot_base_model, child_frame=virtual_wrist, units=m_rad`；`T_base_ee` 4×4 的平移列使用米，另存原始 ids/positions。原始 FK/几何记录仍可保留明确命名的 `_mm` 字段，但不能以 mm 写入新项目的位姿矩阵。
- `model_id`、几何参数、每轴 zero_tick/direction/zero_deg、模型文件 SHA、frame 定义，以及三个真实的验证标志。
- 与当前 CLI 对齐使用 `host_received_monotonic_ns` 和 `stationary_interval_host_monotonic_ns`；若存在则保留 `board_time_ms, feedback_number, samples[].at_ms`。相机接收时刻不等于曝光时刻；保存原始相机时间、主机/启动时钟标识及采集批次，不把不同设备或不同启动周期的数值时间戳直接比较。
- `mode=hardware`、反馈有效性/年龄、stationary/moving/speeds、故障及每舵机有效性；采样取稳定阶段的**实测 positions**。实时采集时以接收时间计算主机缓存年龄，再结合板侧年龄，避免冻结快照冒充新鲜反馈。
- 如标定板夹在活动手指中，整个采样保持同一夹爪开度并确认不滑动；更直接的方案是将板刚性固定在腕部/固定夹爪基体。开合夹爪可能改变 `T_ee_board`，不是额外旋转激励。

相机前置记录 `evidence/camera-preflight/capture.json` 已注明 physical、30 帧、深度对齐 color，同时 `cross_device_sync_verified=false`、`arm_motion_state=unknown`、`static_stability_claim=false`。因此前置通过证明 RGB-D 链路已工作，不等于已有 30 个标定姿态或同步机器人位姿。PnP 若在 RGB 图上做，`cam` 应绑定实际 color optical frame 及其内参与畸变；对齐后的 depth 图也必须按实际对齐参数使用，不能把旧 depth optical 外参直接替换到 color optical。

## 5. 求解方向与单轴退化审阅

以板刚性固定在末端为前提，定义 `G_i=T_base_ee_i`、`C_i=T_cam_board_i`、`X=T_base_cam`、`Y=T_ee_board`。正确关系为：

`X @ C_i = G_i @ Y`

每一对姿态满足 `A_ij @ Y = Y @ B_ij`，其中 `A_ij=inverse(G_i) @ G_j`，`B_ij=inverse(C_i) @ C_j`。求出 Y 后，每帧 `G_i @ Y @ inverse(C_i)` 应给出一致的 X，并在未参与拟合的姿态上检查。

如使用 OpenCV `calibrateHandEye` 的标准眼在手上输入约定，需要把机器人输入改成 **inverse(G_i)**，视觉输入保持 C_i；此变量重命名下函数输出解释为 X=`T_base_cam`。不能不加说明地把 G_i 原样传入再把返回值重命名为 base_cam。主 agent 应以已知真值的合成数据检验其具体实现的矩阵方向和单位。

退化应按**实际相对旋转轴**判断，不能按“动了几只电机”判断：

| 采样方式 | 对标定的影响 |
| --- | --- |
| 固定所有轴重复拍摄 | 减少视觉随机噪声，但不增加运动激励 |
| 只改变同一个旋转关节 | 相对旋转轴同向；完整手眼参数一般不可唯一确定 |
| 固定底座，仅改变肩/肘/腕 | 现有模型中三轴平行，末端旋转均绕同一切向方向；平移变化并不能补齐共轴旋转导致的全部约束 |
| 只动底座，保持俯仰链不变 | 同样只有一个旋转轴向 |
| 只有平移、姿态不变 | `(R_A-I)` 全零，未知安装平移无法从该旋转方程恢复；有其他已知约束时属于不同问题 |
| 同时覆盖底座偏航和俯仰变化 | 可形成非平行相对旋转，四自由度结构原则上可用；仍需检查实际矩阵秩、角度幅度和噪声条件 |
| 改变夹爪开度 | 不提供腕部位姿自由度，还可能破坏板安装刚性 |

具体线性诊断：由 `A Y=Y B` 得 `(R_A-I)t_Y = R_Y t_B-t_A`，堆叠所有 `(R_A-I)` 应具有列秩 3。所有 R_A 共轴时，沿公共轴的 t_Y 分量位于零空间，因此至少该分量不可观。该检查应配合旋转约束秩、相对转角大小、非平行轴夹角和奇异值比例；满秩只说明代数条件，不能替代实物精度验证。纯平移/共轴旋转有时在其他额外已知约束下可求某些参数，本审计讨论的是 X、Y 都未知的常规刚性板方案。

建议主计划中的采样安排覆盖多个底座方位与多个俯仰值，肩肘改变距离和高度，腕部调整板朝向，保持板可见；避免只在极小角度范围来回、保持总俯仰不变或让板安装松动。正式角度、速度、路径边界由主 agent 在现场状态和用户确认后决定，本审计不下发具体运动命令。

若现场只能允许同轴运动，可先做单轴数据采集流程检查，不输出“完整手眼标定成功”；或者改用基座中已知位置/姿态的固定标定板/独立测量点求相机外参，那是增加外部几何约束的不同方案。

## 6. 本次离线验证与未验证项

本次采用已有 `D:\arm-rebuild-20261129\.venv\Scripts\python.exe -B`，脚本从标准输入执行，不生成脚本、缓存或其他项目文件。直接加载旧纯数学 FK；对 SPATIAL 用 AST 提取 `finite / JointMap / Geometry / ArmModel / provisional_model` 到内存，避免导入完整桌面/硬件链。没有运行控制器、串口/相机 SDK、全项目测试或历史演示。

| 验证 | 实际结果 |
| --- | --- |
| HOME tick 经两套默认映射 | 一致得到 `[0.703125,-0.703125,98.0859375,225.615234375,130.95703125]°`；pitch=`232.998046875°`，不是 GUI 的全零几何姿态 |
| SPATIAL 默认可信标志 | geometry/mapping/tcp 均 False |
| 四个离线姿态：虚拟 R 的正交性/行列式 | 全部满足 `R.T R=I, det(R)=1` |
| 四个姿态：虚拟腕变换复现 chain 的 TCP | 最大数值差 `6.36e-14 mm`；只证明数学约定自洽 |
| 合成固定底座、仅俯仰采样 | 堆叠平移约束秩 2，奇异值约 `[1.485178,1.485178,0]` |
| 合成仅底座采样 | 秩 2，最小奇异值约 `2.26e-16` |
| 合成偏航与俯仰混合采样 | 秩 3，奇异值约 `[1.119283,1.065858,0.356479]`；不是实机可达性/安全性结论 |

用于上述合成秩检验的 `(yaw,pitch)` 单位 degree：固定底座 `[(0,0),(0,15),(0,-20),(0,40)]`；仅底座 `[(0,10),(15,10),(-20,10),(40,10)]`；混合 `[(0,0),(15,0),(0,20),(25,-15)]`。它们是矩阵测试数据，不是推荐现场目标。

尚未验证：当前设备/进程实际版本与模式；实时新鲜反馈；全部关节几何零位和转向；基座原点物理位置；真实连杆尺寸、腕轴及固定转接结构；板的尺寸/平整度/安装刚性；真实法兰/TCP；负载挠曲和回差；相机与机器人时序；覆盖多个非共轴旋转的真实采样；最终外参与独立保留姿态误差。

本次一次路径检索报错：历史推测目录 `D:\arm-rebuild-20261129\depth_bottle_grasp` 不存在（系统错误 2）；已改查真实存在的 SPATIAL 与旧 STUDIO 文件，未用不存在目录作为证据。`rg` 搜索无匹配时的退出码 1 不等于测试失败。本次离线数学检查执行退出码 0。

当前源码指纹：

| 文件 | SHA-256 |
| --- | --- |
| `ANGLE/main.py` | `605bbf8cec1acdc78c52892eac8d7d3d66e523c44d9d1462eb5c33e9fa2cc5e3` |
| `ANGLE/app/model.py` | `249b7eafbb4037fa97fc66eddcd57065365d68a5b2f2a03d84430c471940d613` |
| `ANGLE/app/controller.py` | `34a170266272b6589fc83563202f3c8358165817f94c021be8e4cba07ea7d4bc` |
| `ANGLE/app/drivers.py` | `c7f34139f186da040fbf5e80035f87127c7554a4b18f8c2704750f2ac5a1b441` |
| `ANGLE/runtime/control/service.py` | `df5db56bc4dabf1f52f5ce6612222943f4f3c6b88287d0bf8ed52f7d3619fff9` |
| `SPATIAL` | `6b10d5820fa5d5237cdde5e4793b0ebf04502ef212798a224a211f182f16138e` |

本次仅交付本文；未修改现有机械臂程序，未打开硬件或网络控制端点，未运动。新项目的 Git 提交与远程同步由主 agent 与其他交付物一起处理，本子任务不声称已提交或已同步。

## 7. 第二轮：米制接口修订与 CLI / 标定板只读复核

本轮已按主 agent 采纳意见修正 3.3 和第 4 节：源 FK 为 mm，输出 `T_base_ee` 的平移 `c[2]*0.001` 为 m；工具偏移也乘 0.001，virtual_tcp 平移为 `c[3]*0.001`，pose 契约为 `units=m_rad`。四个离线姿态重算得到最大误差 `6.36e-17 m`。打印板尺寸和历史 FK 验证仍可用明确标注的 mm，不改变新项目位姿的米制约定。

审查范围为 `handeye/__main__.py:add_sample` 和 `handeye/board.py`，必要时只读对照 `camera.py / geometry.py / tests/test_board.py`。**CLI 当前不获取机器人硬件，pose 文件由未来控制持有者导出，这是已明确的设计边界，不列为缺陷，也不建议 CLI 自行连接机器人。** 以下问题是离线消费这些文件时应满足的时间、身份和数值契约。

审查版本：`handeye/__main__.py` SHA-256=`99d89ab53db81fa6f7890f603281bbbdeaee6ee4e1e1930f14723f5fe6555138`；`handeye/board.py` SHA-256=`a0c614456b75aefc05b0cf80d4afba34f6092bf4c15a17df17665066fe1679b6`。下列行号以这两个版本为准，主 agent 后续修改需按行为复核。

### 7.1 具体缺陷与建议

**状态更新：下列为第二轮发现时的历史记录。R1–R6 已在第 8 节完成代码修复和回归验证，不再作为当前待修复项；R7 不在本次授权修复范围。**

**R1 / 高：只检查接收时间落在静止区间，不能排除清缓冲之前的旧帧。** 位置：`__main__.py:35–41`。当前要求 `[start,end]` 包含 `host_received_monotonic_ns`，再检查一个 `camera_buffer_flushed_in_stationary_interval` 真值；没有清缓冲完成时间、批次或选帧与清缓冲的先后关系。反例：区间 `[t-100,t+100]`、选帧接收时刻 t、清缓冲完成时刻 `t+50`，两者都在静止区间，当前仍接受该帧。即使布尔声明完全真实，也不证明选中的帧来自清缓冲之后。建议未来导出契约包含清缓冲完成事件、相机采集批次与有效帧下界，要求选帧属于该批次且在清缓冲后；采集端还需定义怎样排除 SDK/设备缓存中更早的曝光。仅在机器人 pose 文件里补一个未关联相机事件的 true 不能完成配对。

**R2 / 高：两份文件的单调时钟没有共同主机/启动周期身份。** 位置：`__main__.py:37–38`；`camera.py:88,118–120`。跨进程在同一主机、同一启动周期可以使用同源 monotonic 时间，但当前文件未要求这一前提。不同主机或重启前后的文件可能有数值重叠的 ns；填入不同 `host_clock_id` 的两个文件仍被接受。建议由导出者和相机采集共同记录并核对主机/启动时钟标识及采样批次，保留所用 clock API；无需为静止采样强行建立机器人设备时钟与相机时钟的 epoch 同步。时间字段还应为非 bool 的整数，区间顺序明确。此问题不是要求用 wall clock 代替 monotonic。

**R3 / 高：物理确认标志按 Python 真值判断，字符串 `"false"` 会放行。** 位置：`__main__.py:27–31,40`。把 `physical_dimensions_confirmed / rigid_mount_confirmed / fk_verified / stationary_verified / camera_buffer_flushed_in_stationary_interval` 均设为字符串 `"false"`，当前仍接受并将样本标成 `evidence_kind=physical`。这会在手工 JSON 或导出类型出错时绕过已经设计的确认门槛。建议这些字段严格要求 `is True`，身份/坐标定义也按明确结构校验，不以任意非空对象代替身份。该问题已通过实际函数内存复现，不涉及机器人连接。

**R4 / 中：会话身份只比较部分字段，米制、深度比例和分辨率变化被静默接受。** 位置：`__main__.py:49–55`。新会话记录了 `units / depth_scale_m_per_raw_unit / resolution`，但续加时只比较 serial、board、robot_identity、frame_definition、camera。复现：旧会话 `units=mm_deg`、新 pose `units=m_rad` 仍追加；新相机比例变为旧值两倍仍沿用旧比例；顶层 resolution 改变也不拒绝。深度比例不参与当前 RGB PnP，因此不应声称它必然改变本次外参解；但输出标定附带旧比例，会使后续 RGB-D 三维转换使用错误尺度。建议核对上述三个字段，并将所依赖的对齐/光学坐标定义纳入身份；不改变单位标签来“修复”混合会话。

**R5 / 中：机器人序列号/坐标名字相同即可混入不同 FK 或板安装。** 位置：`__main__.py:31–32,51–55`。`robot_identity` 与 `frame_definition` 只要求非空并逐值相等，没有要求它们包含模型参数/零位版本及板的实际固定安装身份。同一机械臂重标零位、替换 FK 参数，或拆装同规格板后，现有这几个字符串及 board JSON 可完全不变；Y 不再固定。复现：会话携带 `model_id=model-A,mounting_id=mount-A`，新 pose 带 model-B/mount-B，其余身份不变，仍被接受；这些字段当前被忽略。建议明确将 FK 模型/参数指纹、基座定义、末端定义及板安装批次包含在受比较的结构内，或单独设必需字段并比较。若项目决定把它们嵌入现有身份结构，应定义必需键并验证；无需引入新硬件采集功能。

**R6 / 中：入库后丢失用于判定的相机 monotonic 时间，无法仅凭样本重放时间检查。** 位置：`__main__.py:58–60`。保存了 pose 中的静止区间、camera 设备时间和 wall 时间，但没有保存该帧的 `host_received_monotonic_ns`，也没有 camera manifest 路径/指纹及 frame_index。基线成功追加后，样本中该字段确实不存在。单凭 frame NPZ 哈希不能重建接收时刻；wall 时间也不能替代。建议把接收 monotonic ns、共同 clock/batch 标识、帧索引和来源 manifest 标识与判定所需的清缓冲事件一起保存，确保采样判定可复核。

**R7 / 低，故障注入复现：`board.detect` 对 PnP 返回值缺少有限性检查。** 位置：`board.py:34–48` 及 `__main__.py:47`。若 solver 返回 `ok=True` 但 tv 含 NaN，`camera_points[:,2] <= 0` 不能拒绝 NaN，RMS 也成为 NaN，后续 `NaN > 1.0` 为 False。对 solver 输出注入该状态后，detect 实际返回非有限 T 与 NaN RMS。建议验证 K/D、rv/tv、投影误差均有限，并对最终 T 使用已有 `validate_transform`。**本项不是已观察到真实相机/OpenCV产生 NaN**：真实 solver 的无效焦距/畸变试验被当前正深度检查拒绝；上述可穿透返回路径来自明确的故障注入。另外最终 `write_json(allow_nan=False)` 会拒绝非有限 JSON，因此不能声称当前程序会成功把该 NaN 样本写盘。其影响是检测函数返回了表面成功的非法结果，并把错误拖到序列化阶段。

### 7.2 标定板中已核对正确的部分

- `CharucoBoard` 使用 `square_length_m / marker_length_m`，`matchImagePoints` 得到以米计的板点，`solvePnP` 因而给出以米计的 t；`T_cam_target` 的方向是 target → camera，与 G/Y/X 的约定一致。
- Brown rational 系数顺序 `[k1,k2,p1,p2,k3,k4,k5,k6]` 正确；与现有 Gemini2 BROWN_CONRADY_K6 元数据一致。没有把旧 FK 的 mm 引入这里。
- 已检查至少 8 个角点、角点非共线、PnP 成功和正深度，并计算像素 RMS；现有 `test_rendered_board_recovers_metric_pose` 和 `test_blank_image_is_rejected` 两项均通过。
- 这些测试未证明真实板的尺寸、平整度或平面 PnP 在实际视角下的姿态精度。未观察到实际双解跳变，本轮不把未复现的平面歧义列为已证实 bug。

### 7.3 复现方式、修复进展与边界

全部复现通过已有 Python 的 `-B` 标准输入脚本执行；没有新增测试脚本或改代码。CLI 的 JSON 输入与 `write_json` 用内存替身，避免写样本文件；新版复现实际读取已有 camera-complete 的 NPZ 并走真实 SHA 校验，板检测在这些契约用例中替换为合法的确定结果，以隔离时间/身份判断。板测试另行使用真实 OpenCV；非有限输出用例明确采用 solver 故障注入。

| 用例 | 复核版本的实际行为 |
| --- | --- |
| 合法时间/身份基线 | 接受 |
| 清缓冲发生在所选帧之后 | 接受，R1 |
| 不同 host_clock_id | 接受，R2 |
| 五个确认标志为字符串 `false` | 接受，R3 |
| 改变深度比例 / 旧会话单位 / 顶层分辨率 | 三个用例均接受，R4 |
| 改变模型/安装批次而保留现有身份字段 | 接受，R5 |
| 检查成功样本是否保留相机 monotonic ns | 未保留，R6 |
| 注入 PnP 成功但非有限的平移 | detect 返回非有限 T、NaN RMS，R7；未尝试写盘 |
| NPZ 实际内容与 manifest SHA 不符 | 拒绝：`Camera frame hash mismatch`，该项已修复 |

复核中主 agent 并行更新了 `__main__.py`，增加帧哈希检查和 resolution 保存。一次早期反例运行因此以 `ValueError: Camera frame hash mismatch` 退出，后续按新代码重新运行并把哈希拒绝列为通过；它不是当前未修复项。一次辅助搜索 README 路径时文件尚不存在，命令报系统错误 2；本轮未依据该缺失文件作结论。最终契约复现与米制公式检查脚本退出码 0，标定板 2 项测试通过。

本轮唯一写入仍为本文。上述 R1–R7 是交给主 agent 的复核意见，本子任务未实施代码修复，未打开机器人或相机，未提交 Git。

## 8. 第三轮：R1–R6 契约修复与回归验收

本轮经明确授权实施修复，仅修改 `handeye/__main__.py`、新增 `tests/test_samples.py` 并更新本文。第 7 节“未实施代码修复”描述的是上一轮审查状态。本轮仍未调用机器人、相机或控制端点；pose 是未来控制持有者导出的文件，CLI 不新增硬件访问。

### 8.1 已修复行为

| 原问题 | 当前实现与验证 |
| --- | --- |
| R1 清缓冲与帧先后关系 | 必须满足 `stationary_start <= stream_started_monotonic_ns <= buffer_flush_completed_monotonic_ns <= host_received_monotonic_ns <= stationary_end`；color、depth 两路 `camera_timestamps_us` 均须严格大于对应 `discarded_camera_timestamps_us` |
| R2 时钟/批次身份 | pose 的 `host_clock_id` 必须等于 camera 的 `host_clock_id`；pose 的 `camera_capture_id` 必须等于 camera 的 `capture_id`。主机时间、静止区间、两路帧及丢弃帧时间戳严格为整数，bool/float/string 不可代替 |
| R3 真值误判 | 板尺寸、刚性安装、FK、静止状态、清缓冲五个确认字段全部严格 `is True`；字符串 `"false"`、整数 1、False 均被拒绝 |
| R4 会话元数据混用 | 比较 serial、board、color 相机参数、resolution、depth_scale_m_per_raw_unit、units、aligned_to 及主机时钟；相机和 pose 均要求 `units=m_rad`，当前采集链要求 `aligned_to=color` |
| R5 FK/安装身份 | robot_identity、frame_definition、fk_model_sha256、target_mount_id、camera_mount_id 均必需且为非空字符串，全部进入会话一致性比较；不同 capture_id 可追加同一会话，但该帧的 pose 必须绑定自己的 capture_id |
| R6 时间判定证据丢失 | 每个样本保留 host_received_monotonic_ns、host_clock_id、camera_capture_id、规范化 camera_frame_index、camera manifest 的 SHA256、完整选中帧元数据、除 frames 外的完整 camera 批次元数据及完整 robot_pose_evidence |

帧文件真实 SHA 校验和拒绝重复帧保持有效。新项目的位姿矩阵仍统一米；采样会话匹配失败不覆盖已有文件。缺少 capture/clock/stream/flush/discarded 元数据的旧 preflight 明确拒绝入库；没有任何旧字段推断、事后补造或兼容回退。

生产端对接：camera.py 由主 agent 负责。除已约定的 UUID capture_id、同主机/启动周期 SHA256 host_clock_id、stream/flush/discarded 元数据之外，camera JSON 必须显式输出 `units="m_rad"`，已有 `resolution / depth_scale_m_per_raw_unit / aligned_to` 继续保留。审查时最新 camera.py 尚未输出 units，已告知主 agent，消费端不自动补填。启动后至少丢弃 10 组且持续至少 1 秒的实现由采集端负责；本消费端按明确给定的元数据核对选中帧先后关系，不虚构额外采集证据，也不重新采集旧诊断数据。

### 8.2 solve 输出

保留原有 `T_base_cam / T_ee_target` 及求解统计，新增或明确：

- `rotation_base_cam`：`T_base_cam[:3,:3]`。
- `translation_base_cam_m`：`T_base_cam[:3,3]`，单位米。
- `valid_sample_count`：最终 `inlier_indices` 数量，不把被拒样本计入有效数。
- `status="solved_pending_physical_validation"`，`physical_accuracy_verified=False`。
- 导出 fk_model_sha256、target_mount_id、camera_mount_id、host_clock_id、aligned_to，与其他会话身份一起保留。

### 8.3 先失败再修复的验证记录

1. 先新增 13 个测试方法，保持原 CLI 不变运行。旧实现结果：`FAILED (failures=17, errors=13)`，进程退出码 1。失败/错误包括非法契约被接受、证据字段缺失、时间类型未验证、solve 状态字段未更新；subTest 在旧实现首次误入库后可能继续触发重复帧或缺字段错误，故该计数不是 30 个独立缺陷。
2. 修复 `__main__.py` 后，13 项定向回归全部通过。测试使用临时目录的合成 NPZ 和真实 SHA；只 mock 板检测以隔离采样契约，实际执行 JSON 读取、哈希验证、文件入库和会话比较。solve 输出测试 mock 数值求解器，验证两条输入中只有一个最终 inlier 时有效数为 1。
3. 全部现有离线测试运行通过：`python -B -m unittest discover -s tests -q`，41 个测试。未运行任何真实设备动作或采集。

本轮代码按新项目现有 Git 仓库组织，未另建仓库。由于子任务仅授权写上述三文件，未改 Git 索引/元数据、未单独提交或 push；主 agent 负责整合这三个文件及其余并行交付并完成统一提交、同步。R7 的低优先级数值有限性检查留在本轮修复范围之外。
