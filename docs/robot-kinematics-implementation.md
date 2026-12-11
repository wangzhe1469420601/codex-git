# 腕刚体正运动学：实施与核验记录

## 独立计划与主方案对照

1. 只读核对 spatial.py、Arm Studio 运动学/profile 和可用 URDF，区分来源参数、软件约定和实测证据。
2. 实现 `T_base_ee_from_ticks(ticks, model) -> numpy.ndarray(4, 4)`，只用 NumPy 计算。定义肩轴模型 base 与虚拟腕刚体系 ee；米/弧度，ee 不指开合手指，不需要工具 TCP。
3. 提供诊断结果，保留六只舵机原始 ticks，肩角仅取主肩；从肩独立反馈用于偏差记录，不覆盖、不平均。
4. 用独立三角/正交特例、保存的真实 ticks、各轴正负、单位及齐次矩阵测试验证软件；记录模型 SHA 和真实数据验证条件。

与 `completion-plan-20261212.md` 对照：支持先保存 raw 数据再离线 FK；不把来源尺寸或数学单测标成实物已核验。主方案需要非平行旋转和留出样本，这也用于检验腕轴及 q 映射。固定腕到板偏置交给 Y 求解；随姿态变化的错误几何不能靠 Y 消除。无需把 base 强制放在物理底板。

范围：仅修改本记录、`handeye/robot_kinematics.py`、`config/robot_kinematics.json`、`tests/test_robot_kinematics.py`。不递归分派，不访问硬件、HTTP 控制、串口或相机。Git 元数据和整合提交由主 agent 处理，以遵守四文件独占写入边界。

## 交付状态与 API

已完成腕刚体完整 SE(3) 的**候选模型软件实现和离线验证**。不等于改装腕轴、连杆尺寸或真实定位精度已核验，更不代表整个 Eye-to-Hand 实机任务已经完成。模型状态为 `provisional`；全部实测标志保持 false。

```python
from handeye.robot_kinematics import (
    load_model, model_sha256, T_base_ee_from_ticks, pose_from_ticks,
)

model = load_model()  # Explicit local JSON read; no I/O at module import.
ticks = [2066, 2058, 2029, 2153, 2573, 2510]
ids = [11, 12, 13, 14, 15, 1]
T = T_base_ee_from_ticks(ticks, model, servo_ids=ids)
evidence = pose_from_ticks(ticks, model, servo_ids=ids)
fingerprint = model_sha256(model)
```

- `load_model(path=DEFAULT_MODEL_PATH) -> dict`：默认读取项目 `config/robot_kinematics.json`。无控制程序依赖，只读明确给定的本地文件。
- `T_base_ee_from_ticks(ticks, model, *, servo_ids=None) -> np.ndarray`：返回 `float64`、形状 `(4,4)` 的列向量变换。除显式模型加载外，计算仅用标准库和 NumPy，没有文件/设备/网络 I/O。
- `pose_from_ticks(...) -> dict`：同一计算的可 JSON 序列化结果，字段如下。返回数据与输入分离，不改写输入。
- `model_sha256(model) -> str`：整个模型对象规范化 JSON 的 SHA-256，含参数、约定、来源与状态。

| 返回字段 | 内容 |
| --- | --- |
| `T_base_ee` | 4×4 嵌套列表；ee → base；平移 m |
| `units` | `m_rad` |
| `raw_ticks / servo_ids` | 六只舵机原始位置及固定顺序 `[11,12,13,14,15,1]` |
| `joint_angles_rad` | 按 base、shoulder、elbow、wrist 命名的四个几何角；没有 gripper 姿态角 |
| `pitch_rad` | `shoulder + elbow + wrist - pi/2`，不折叠到 ±pi |
| `shoulder_pair` | 主/从 ID 与原值、名义和 4096、实际和减 4096 的偏差；仅诊断，无实物合格阈值 |
| `fk_model_sha256 / model_id / model_status` | 完整模型指纹、标识及状态 |
| `frame_definition / base_frame / ee_frame` | 坐标契约及 `shoulder_axis_model_base / virtual_wrist` 名称 |
| `fk_verified` | 始终 false；纯计算不认证实物准确度，即使调用者修改模型中的验证字段也不自动升级 |

输入必须为六个实际整数 ticks（0..4095），支持 list、tuple、整型 ndarray。拒绝缺项、浮点/布尔位置、错误编码器范围或明确传入的错误舵机顺序。省略 `servo_ids` 表示调用方已经按契约整理顺序；推荐对采集反馈始终传入 `ids`。不接受 GUI 角度、目标位置、补偿驱动目标代替实测 ticks。没有套用运动软限位或碰撞范围：这是离线 FK，不是运动许可或可达性检查；数学正交特例也不是实机运动建议。

## 来源核对与改装限制

| 来源 | 本轮核对结果 |
| --- | --- |
| `D:/arm-rebuild-20261129/desktop/spatial.py` | `JointMap / ArmModel.chain / provisional_model` 使用上臂主分量 236.82、偏置分量 30、前臂主分量 215.99、偏置分量 0 mm；geometry/mapping/tcp 均默认未核验 |
| `D:/arms/outputs/robot_control/Arm-Studio-1.0/backend/kinematics.py` | `from_ticks / Geometry.chain` 与上述默认角映射和链条一致 |
| 同工程 `profiles/robot.json` | 相同上臂/前臂来源值；`geometry_verified=false`；工具尺寸为 null |
| `D:/arms/outputs/depth_bottle_grasp/markerless_model/upstream/urdf/roarm_m2.xacro` | 原厂上臂关节 origin 为 `[0.236815132922094,0.0300023995170449,0] m`；下一关节 origin 为 `[0.002906,-0.21599,-0.00066683] m`，还包含 rpy；不能只取 215.99 就宣称与平面模型全部一致 |
| 同目录 `known_links.urdf` | 只含 base_link、link1、link2 和底座/肩关节，不能验证肘末端和改装腕 |

上述 URDF 中的末端 revolute 是原厂夹爪，固定 `hand_tcp` 直接接 link3；不是本机独立 ID15 腕轴及 ID1 Gripper-A 的完整模型。因此本轮**没有把原厂夹爪轴转换成改装腕轴，也没有导入原厂 TCP**。URDF 原点偏移和其他轴系需要基于实际改装结构判定；配置中保留的是审计给出的简化平面候选值，而非宣称 URDF 的全部小偏移可忽略。每个来源文件的本轮 SHA 已存入模型 JSON。

236.82 与 30 是同一上臂连杆向量的两个分量，完整模长为 `hypot(236.82,30) mm`，不是“连杆长 236.82 再沿同方向加 30”。所有值只是已有模型/设计来源，不含本轮尺寸测量证据。

## 坐标定义与完整公式

`T_A_B` 左乘 B 系齐次列向量，输出 A 系坐标，右手系。选择 **base 为固定肩轴模型坐标系**：原点是模型肩关节中心，模型假定此点位于底座 yaw 轴；Z 向上，yaw=0 的径向为 +X，+Y 按右手约定确定。它不声称等于物理安装底板中心，也不要求预先知道底板到模型 base 的常量变换。若实物肩中心对 yaw 轴存在随 yaw 转动的横向偏移，则属于需要修正的运动学几何，不能当作固定 base 平移。

`ee=virtual_wrist` 原点为前臂末端/候选腕旋转中心；它的姿态固定在**腕关节输出侧刚体**上。不是腕前静止壳体、开合手指、夹持中心，也不是已测量法兰。板须固定在这个输出刚体或与其保持固定关系的结构上；如果固定在腕关节之前，移动腕时本模型与板之间的 Y 就不再恒定。

令 `k=2*pi/4096`，t0..t5 对应 `[11,12,13,14,15,1]`：

| 角 | 默认换算 rad | 正向 |
| --- | --- | --- |
| b / base | `(2048-t0)*k` | +X 径向转向 +Y；ticks 增大则 b 减小 |
| s / shoulder | `(t1-2048)*k` | 上臂主分量由 +Z 向径向 +X 转动 |
| e / elbow | `(t3-1024)*k` | 与 s 同号，作用于前臂 |
| w / wrist | `t4*k` | 与 s/e 同号的候选俯仰轴 |

一般配置映射为 `q=offset_rad+(tick-zero_tick)*direction*k`。本接口使用主肩 t1 算 s；t2 独立保留，既不平均也不重建。t5 不进入腕姿态。保存 HOME `[2040,2040,2049,2140,2567,2514]` 不是本模型所有关节角为零的姿态。

用米制向量分量 `Ua=.23682, Ub=.03, Fa=.21599, Fb=0`：

```text
r = Ua*sin(s) + Ub*cos(s) + Fa*sin(s+e) + Fb*cos(s+e)
z = Ua*cos(s) - Ub*sin(s) + Fa*cos(s+e) - Fb*sin(s+e)
p = s + e + w - pi/2
t = [r*cos(b), r*sin(b), z]
R = Rz(b) @ Ry(p)
T = [[R, t], [0, 0, 0, 1]]
```

其中 `Ry(p)=[[cos(p),0,sin(p)],[0,1,0],[-sin(p),0,cos(p)]]`。ee 三轴在 base 中分别为：

```text
Xee = [cos(b)*cos(p), sin(b)*cos(p), -sin(p)]
Yee = [-sin(b), cos(b), 0]
Zee = [cos(b)*sin(p), sin(b)*sin(p), cos(p)]
```

因此审计候选 `Rz(yaw)Ry(pitch), origin=chain[2]*.001` **在来源模型及上述轴定义下正确，无需反转 pitch**。旧公式工具向量 `[-tool_a,0,tool_b]*.001` 经 R 旋转，恰好得到旧 `chain[3]-chain[2]`。这是数学一致性证据，不证明改装后物理腕轴必然满足它。新实现直接存米制参数，不再对输出乘 .001；`tool_a/tool_b` 完全不参与 API。

## 模型指纹与真实 ticks 重放

模型规范化方式为 `json.dumps(model, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode("utf-8")`，然后 SHA-256。模型包含 algorithm 版本；改变公式语义需升级 algorithm，改变参数、来源或状态都会改变模型指纹。

- `fk_model_sha256`：`80963f431ef2b653db5b22e8b607a8a0a824b0c95a1de9041af5df48addbf04e`。
- JSON 文件原始字节 SHA-256：`63104dc2f77d998380095837eb09853cbe93d582a212604c8bc0c35d926edd5f`。**它与规范化模型 SHA 不同，采样契约用前者所列 fk_model_sha256。**
- 实现文件 SHA-256：`4f9078351d4ccd47b447dbc2fde96b8b6321dfa61a71f03a9ef5d5be86e4051f`。

本轮只读 `evidence/20261212-robot-preflight.json`，文件 SHA-256 `0d4917b3db2122c880e7635a06ba070fd2522bd0969549327e5942cb92ea5f00`。其中三个 frames 的 positions 均为 `[2066,2058,2029,2153,2573,2510]`，均通过离线重放。该记录是已保存证据，不是本子任务新采集，更不是相机配对标定样本。计算得到：

```text
q_rad = [-0.02761165418194, 0.01533980787886, 1.73186430952289, 3.94693256722975]
pitch_rad = 4.12334035783660
T_base_ee =
[-0.555358462144  0.027608145779 -0.831152674790  0.246173163360]
[ 0.015338263984  0.999618822495  0.022955334267 -0.006798976198]
[ 0.831469612303  0.000000000000 -0.555570233020  0.198426957549]
[ 0.000000000000  0.000000000000  0.000000000000  1.000000000000]
shoulder_sum_residual_ticks = 2058 + 2029 - 4096 = -9
```

位置是候选 FK 结果，没有空间实测真值。三帧同姿态不能当作三个独立运动激励。保存 HOME 的双肩和偏差为 -7 tick，保留原始 2049，不改成 2056。旧代码 20 tick 一致性门槛没有被移植为本项目物理精度判断。

## 真实数据验证条件与无法被 X/Y 吸收的未知项

主任务可以先保存原始反馈和图像，再用此候选模型分析。`pose_from_ticks` 的输出还不是完整 `add-sample` 输入：它不提供时间/健康/刚性安装证明，也不生成 `fk_verified=true`。应由主任务在真实验证有明确证据后完成导出和验收；不能为通过现有入库检查直接改布尔值。

具体条件：

1. 核对每次反馈 ID 顺序、实测 positions、时间、新鲜度与停稳状态，保留主/从肩和所有原始反馈；运动补偿不叠加到已读位置。依据实际采样稳定窗口配对图像，使用同一模型 SHA、相机身份、基座安装和板安装批次。
2. 使用主方案已经确认的板尺寸、刚性安装和运动范围；板固定于腕输出刚体，夹爪保持固定。检查腕单轴正/负变化时板是否随腕旋转，从相机旋转和中心运动检验 ID15 是模型所假定的俯仰轴、符号及旋转中心。无需知道夹爪 TCP。
3. 在授权范围内分别覆盖 base、shoulder、elbow、wrist 的正负方向；base 与总俯仰提供非平行旋转。比较机器人与视觉相对旋转角（共轭变换保持旋转角）以及求解后的旋转轴/闭环位置，检验每个 q 映射。只有一个轴或单一总俯仰无法核准模型。
4. 核对实际上臂/前臂轴心关系、改装腕轴与前臂末端之间的位置/方向关系；可结合可追溯尺寸测量和具有充分激励的真实标定数据。不能仅凭低重投影误差或 ticks 到位认定连杆已测。小范围数据对连杆、零位与 X/Y 的联合辨识可能弱，需报告条件数/覆盖和适用范围，保留未确定参数。
5. 使用主方案 15–25 个有效拟合姿态及另外保留的独立姿态，考察 `A_i Y = X B_i` 的平移、旋转残差是否随特定关节和方向系统变化。初始目标为留出平移≤5 mm、旋转≤1°；不能用参与拟合的同姿态重拍冒充留出，也不能任意放宽目标。独立深度点一致性另行验证，不以 PnP 重投影代替空间误差。

固定坐标变更具有明确可吸收关系。若 `A'_i = B @ A_i @ C`，且 B/C 对所有姿态均为常量，则 `X'=B@X`、`Y'=inverse(C)@Y` 可保持闭环。因此：

| 未知或差异 | 能否由固定 X/Y 吸收 |
| --- | --- |
| 模型 base 到底板的固定平移/旋转，或纯 base yaw 零位常量 | 可归入 X；需要报告输出究竟在哪个 base 系 |
| 腕刚体到标定板/法兰/TCP 的固定偏置；正确腕轴下的腕零位常量 | 可归入 Y；无需为眼在手外先测未知夹爪 TCP，但抓取用途仍要单独的 `T_ee_tcp` |
| 上臂/前臂长度或分量错误、通常的肩/肘零位错误、比例/符号错误 | 通常不能；会造成随姿态变化的误差。少数参数存在重参数化等价，不能据此宣称每个尺寸都已辨识 |
| 肩中心偏离 yaw 轴、腕轴中心与候选点不一致、腕俯仰其实为滚转或轴不平行 | 一般不能；必须修正关节链或辨识几何，特别是独立激励相关轴以后 |
| 双肩不同步、负载挠曲、回差、板滑动、板固定在开合手指且开度改变 | 不是统一常量，不能由固定 X/Y 消除 |

**仍有不能预先由手眼吸收的模型未知项**：实际连杆向量、肩/肘映射、改装腕轴及轴心。原厂 URDF 和现有软件只提供候选来源；足够的真实多轴数据与独立验证之前，不能断言这些项已经正确。固定末端坐标选择本身不会阻止标定，错误的 link/q 映射则不能伪造为固定 Y。

## 离线验证与交接

定向测试命令（`-B` 禁止生成 pycache；只运行本子任务测试，不生成其他文件）：

```powershell
& D:\orbbec-gemini2\.venv\Scripts\python.exe -B -m unittest discover -s tests -p test_robot_kinematics.py -v
```

结果：15 个测试全部通过，退出码 0。覆盖独立模长/仰角三角计算、垂直/直角算例、真实 ticks 数值回归、四轴正负、完整三轴方向、32 组确定性随机编码器输入的 SO(3)/SE(3) 性质、米/弧度、非零前臂偏置、主从肩数据保留、保存 HOME、开合不改变 EE、模型参数生效/指纹、输入拒绝和不改写输入。

另以标准输入脚本只提取两份旧源码 AST 中的算术 `chain()`，未导入控制应用：4 个姿态×2 个来源，与新腕中心及固定来源工具向量重建比较，最大分量差 `1.1102230246251565e-16 m`。该测试用于核对来源约定，工具尺寸未进入新 FK。实际保存证据的三帧全部离线重放通过；这两项检查均退出码 0，不新增文件。

失败/限制如实记录：最初读取不存在的 `pyproject.toml` 报路径不存在，随后使用已有环境与 unittest；先编写测试时接口尚不存在，首次运行 `ModuleNotFoundError`、退出码 1，实施后上述 15 项全部通过。这不是观察到旧物理模型故障的复现。没有硬件、相机、HTTP 控制或串口调用，没有安装依赖。

本轮仅新增四个指定文件。仓库 `D:/codex/机械臂/eye_to_hand_20261211`，分支 `projects/eye-to-hand-calibration`，已核对 origin 为 `https://github.com/wangzhe1469420601/codex-git.git`。依据本子任务四文件写入边界，未修改 Git 索引/对象，未单独 commit/push；由主 agent 统一审查、提交及同步，不把本地未提交交付声称为远程已同步。
