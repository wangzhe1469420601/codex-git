# 固定 TCP 离线资料与坐标接口

本入口计算原 HOME 夹爪开度下的固定参考 TCP，不写配置、不连接设备、不更换当前运动模型。即使资料完整且全部标为 measured，也只表示离线变换可计算；实机 XYZ 还需要实际测量与轴向验收、硬件同步轨迹能力。本次没有实现实机笛卡尔伺服。

## 使用方法

在 `outputs/angle_control_20261211` 下运行：

```powershell
$tcpPython = 'D:/arm-rebuild-20261129/.venv/Scripts/python.exe'
& $tcpPython main.py tool-calibration config/tcp_measurements.template.json
& $tcpPython main.py tool-calibration path/to/filled-record.json
```

`tcp-calibration` 是同一命令的别名；省略路径时读取 `config/tcp_measurements.json`。该命令在构造 controller/driver 之前返回；即使携带 `--driver hardware`，也不连接硬件，不读取 `arm.json`，不发送指令。`complete` 退出码 0，其他状态退出码 1。

GUI 的“工具坐标 / 固定TCP”页签新增“载入TCP资料”，未连接时也可用。它展示完整 JSON 报告及简要状态；载入仅对当前程序会话生效，不保存、不修改 `tool_frame.json`。初次 `tool_info()` 默认读取 `config/tcp_measurements.json`，之后缓存；文件修改后需手动重新载入。原增量预览区可滚动查看报告，再次预览运动会覆盖该报告。

状态有四种：

| status | 含义 | result |
| --- | --- | --- |
| missing | 文件不存在 | null |
| incomplete | 必需字段缺失或为 null | null |
| invalid | 非法格式、数值、参考系或旋转 | null |
| complete | 输入齐全且变换可计算 | 数值结果 |

`missing` 数组列出待补字段路径；`issues` 包含路径、类别及原因。非法字段和缺失字段同时存在时，状态为 invalid，并仍保留缺失列表。`sources` 保留每项来源，`source_kinds` 列出实际来源类别，混合时 `evidence_kind=mixed`。这里包含 HOME 定义等元数据来源，因此 CAD 坐标加 configuration 的 HOME 定义也会如实显示 mixed。来源是记录者声明，程序不替代文件内容或现场事实审核。文件报告带 SHA256，方便主 agent 核对具体输入版本。

`tool_info()` 增加 `calibration` 完整报告、`calibration_summary` 中文摘要、`active_model_kind=synthetic` 与 `active_model_tool_length_mm=100`。GUI 明示现有 synthetic 100 mm 与 CAD/实测资料独立；导入的数值不替代现有运动模型。原实机 XYZ 门禁保持不变。

## 输入约定

复制 [空模板](../config/tcp_measurements.template.json) 填写。`schema` 为 `arm-tcp-calibration/1`，`units` 必须为 `mm`。未知数值与来源保持 null，不能用零或单位阵占位。

每个带 `value` 的记录都带 `source: {kind, reference}`：kind 接受 `cad`、`measured`、`synthetic`、`recorded`、`configuration`、`user_confirmed`；reference 必须是有内容的来源说明，可写文件路径、SHA256、实体/基准、测量批次和方法。`wrist_cad_frame` 也必须独立注明来源。recorded 用于已有记录，configuration 用于程序配置/常量，user_confirmed 用于用户确认的定义或安装关系；它们都不自动获得 measured 的含义。模板中 2514 来自 `app/model.py:HOME_TICKS[5]`，明确标为 configuration；它只确定目标开度，不能证明任何 CAD 指尖点恰好处于该开度。

| 字段 | 需要填写的内容 |
| --- | --- |
| `wrist_cad_frame.name` | 唯一且明确的 CAD 腕参考系名称 C |
| `wrist_cad_frame.origin` | 原点的几何基准定义，例如腕轴中心与某基准面的交点 |
| `wrist_cad_frame.axes.x/y/z` | 三条正轴的明确方向定义；右手坐标系 |
| `home_reference.gripper_tick.value` | 必须是原 HOME 的整数 2514；source 说明定义来源，两点自身的 source 另说明与该开度的对应证据 |
| `home_reference.left_tip_mm.value` | 原 HOME 左指尖参考点在 C 中的 `[x,y,z]`，mm |
| `home_reference.right_tip_mm.value` | 同一个 HOME 下右指尖参考点在 C 中的 `[x,y,z]`，mm |
| `tool_rotation_in_cad.value` | 3×3 矩阵 R_CT，列依次为工具正 X、Y、Z 轴在 C 中的方向 |
| `cad_to_program_wrist.from_frame` | 必须与 `wrist_cad_frame.name` 完全一致 |
| `cad_to_program_wrist.to_frame` | 固定为 `tool_frame_pre_mount`，程序安装旋转之前的腕系 P |
| `cad_to_program_wrist.rotation.value` | 3×3 R_PC，将 C 中向量变换到 P |
| `cad_to_program_wrist.translation_mm.value` | CAD 腕原点在 P 中的位置 t_PC，mm |

两指尖点应是可追溯的固定表面/特征参考点，不能把 CAD 装配当前开度默认为原 HOME。两点必须不同。两点只定义中点和一条连线，无法唯一确定完整工具姿态，因此必须单独提供 R_CT。工具轴按既有定义为 X 前、Y 左、Z 上；矩阵方向应说明这些正向如何对应实体。

两旋转均须为有限、正交、行列式 +1 的矩阵，校验容差 1e-6；不自动修正、归一化、猜方向或逆置输入。高精度 CAD 导出应保留足够小数。`verified` 或 `hardware_available` 等额外输入字段不能影响硬件状态。

## 程序腕参考系与公式

程序 P 是 `ToolFrameModel._basis(yaw,pitch)` 在乘 `self.mount` **之前**的坐标系；原点是模型正运动学求得的腕点。P 不是基座系，也不是已安装的工具系。其轴在基座中的列向量矩阵为：

```text
R_BP = [ -cos(pitch)*cos(yaw),  sin(yaw), sin(pitch)*cos(yaw) ]
       [ -cos(pitch)*sin(yaw), -cos(yaw), sin(pitch)*sin(yaw) ]
       [  sin(pitch),          0,        cos(pitch)          ]
```

这里 yaw/pitch 是模型几何角，单位按公式使用弧度，不能直接替换为 GUI 相对 HOME 的腕关节角。现有 synthetic 的 roll=180° 是安装补偿，不能未经证据复制到 CAD 到程序腕系变换。

输入变换方向与计算为：

```text
p_P = R_PC * p_C + t_PC
c_C = (left_tip_C + right_tip_C) / 2
c_P = R_PC * c_C + t_PC
R_PT = R_PC * R_CT
offset_T = transpose(R_PT) * c_P
R_BT = R_BP * R_PT
TCP_base = wrist_base + R_BT * offset_T
```

输出 `tcp_in_cad_wrist_mm=c_C`、`tcp_in_program_wrist_mm=c_P`，`tool_rotation_in_program_wrist=R_PT`。**原 `tool_offset_mm` 必须填 offset_T，不能直接填 c_P。** `installation_deg` 用 `Rz(yaw) Ry(pitch) Rx(roll)` 表达 R_PT；奇异姿态采用 roll=0 的等价表示，矩阵是无歧义的主要结果。

这个固定标定函数没有当前 T 输入。原 HOME 两点中点一旦定义后就固定在夹爪本体；后续实际指尖位置随开合改变，也不重算 TCP。既有 `+T` 张开、按住持续和松开停止的执行逻辑没有修改。

## 主 agent 整合提示

当前字段所有权中 `config/tool_frame.json` 由主 agent 负责。本子任务不改它、不改 `arm.json` 或 `tool_frame_simulation.json`。建议主 agent 把来源完整的记录保存为 `config/tcp_measurements.json`，并在 `tool_frame.json` 的资料字段中记录其路径及 SHA；本入口不依赖该额外引用。

CAD 只确定 C、局部几何和工具轴时，可以先填写相应 cad 记录，未确定的 HOME 两点、独立腕系变换保留 null。完整 CAD 名义记录可以离线计算，但其 `evidence_kind=cad`；实测与 CAD 混合如实为 mixed。主 agent 如记录计算所得偏移/旋转到实际工具资料文件，须同时保留来源与“未完成实机验收”的状态。本次没有用这些参数运行真实 XYZ 或仿真替换，也没有验证机械臂连杆几何、碰撞或实机同步轨迹。
