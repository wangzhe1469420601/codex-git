# CAD 模型与 Base/EE/TCP 转换接入交付

日期：2026-12-12（Asia/Shanghai）。本轮仅离线代码接入、计算与验证，无串口、相机、恢复、HOME、运动或刷机。没有对真实样本求解 T_base_cam；测试中的相机外参均为合成数学夹具。

## 完成状态

| 项目 | 结论 |
|---|---|
| 确认的 CAD 模型与固定 TCP 接入手眼主流程 | 完成 |
| 基座到末端/TCP 的逆变换，点与向量往返 | 完成，数值验证通过 |
| 实际编码器反馈到完整末端位姿 | 未完成；缺腕部安装相位/零位及经确认的完整映射 |
| 具备实机手眼采样条件 | 尚不具备；映射与实机适用性须先闭合，采样还需新鲜状态与板固定证据 |
| 相机到基座外参 | 未求解，保留 null |

## 计划与复核

主方案：冻结复用来源的纯几何 CAD 轴线连乘实现及配置，米/弧度适配后接入默认FK、样本整理、入库和相机坐标API；历史模型与证据保留。独立子agent计划负责几何接口与测试，其写入被审查模式拒绝；主agent完成实现，子agent转为只读复核。复核发现公开相机API可绕过契约、裸矩阵可混用旧腕系；已先写失败测试复现再修复。未扩大为运动或固件工作。

## 冻结来源与版本

- 来源仓库：https://github.com/wangzhe1469420601/codex-git，项目分支 projects/arms。
- `app/cad_tcp.py` 来源提交 `4d308a905823e0f7b4fb20301fa2bf04ade68d52`；冻结到 `handeye/vendor/cad_tcp.py`，字节完全一致。
- `config/tcp_cad_fixed.json` 来源提交 `9a69b291047da2064fc163a9797686fdc9952813`；冻结到 `config/tcp_cad_fixed.source.json`，字节完全一致。
- 适配配置 `config/robot_cad.json` 保存文件 SHA256、来源提交、坐标系和缺失映射字段；加载时检查冻结源码和配置哈希。`.gitattributes` 保持这两个来源文件字节，不受 Windows 换行转换影响。
- `handeye/verify_cad.py --source D:/arms/outputs/angle_control_20261211` 与来源 `CadToolModel.forward_geometric` 的独立解析链交叉核对；源码哈希保存在数值验证JSON。

新模型保留来源的名义 CAD 几何，未导入模拟 tick 映射。加载、运行无需依赖另一个项目目录；可选来源交叉核对才需要该目录。

## 坐标和单位

Base/B 是底座回转轴与肩轴高度平面的交点，X前/Y左/Z上。EE=G 是夹爪双耳内面中心孔轴中点，轴向固定本体。TCP是已确认的本体固定虚拟点，和开度无关。四关节输入依次为底座、肩、肘、腕相对保存STEP姿态的右手几何角增量。

`T_A_B` 将 B 系齐次列向量变到 A。公开API角度rad、平移m；调用冻结来源时rad转deg，来源结果只把平移列乘0.001。旋转不缩放。

T_ee_tcp旋转为I，平移来自完整冻结配置，米制约为 `[0.10853574445850342, 0, -0.010207566461047406]`。Y的浮点近零值保留来源精度。

## 实际接口与调用链

```python
import numpy as np
from handeye.robot_kinematics import load_model, pose_from_joint_angles
from handeye.api import robot_coordinates

model = load_model()
q = np.radians([35, -25, 40, -55])  # 离线几何输入，不是当前反馈
pose = pose_from_joint_angles(q, model, gripper_angle_rad=0.2)
result = robot_coordinates(q, point_base=[0.3, 0.1, 0.2], model=model)
print(result['point_ee'], result['point_tcp'])
print(result['point_base_from_ee'], result['point_base_from_tcp'])
print(result['roundtrip_error_ee'], result['roundtrip_error_tcp'])
vector = robot_coordinates(q, direction_base=[1, 0, 0], model=model)
```

`robot-state` CLI与上述API同源。`T_ee_base=inv(T_base_ee)`、`T_tcp_base=inv(T_base_ee@T_ee_tcp)`。几何函数验证有限值、4×4形状、齐次末行、旋转正交与det=+1。方向/位移向量仅旋转，不平移、不归一化。

当前 `pose_from_ticks` 在任何合法实际tick输入下明确抛出 `MissingEncoderMapping`，包含缺失项；未知映射、模拟映射或手工修改验证标志都不能生成完整位姿。收到模型负责人验证过的映射后，需要显式实现映射接入并测试，不能仅改JSON解除拒绝。

`session.assemble/analyze` 默认新模型，保存新B/G/TCP契约。8个旧同窗口样本因缺实际映射而记录为排除；未把旧FK改名，不覆盖原数据。新派生报告位于 `evidence/cad-integration-20261212/raw-session-review`。

`add-sample`、`solve` 要求当前模型指纹、单位、B/G/TCP定义一致，结果导出保留T_ee_tcp；旧会话必须显式重新派生，不能直接混入。未来真实入库仍须真实FK、停稳及安装证据，离线几何接口不会输出这些验证标志为true。

公开相机API改为 `target_coordinates(calibration, robot_pose, ...)` 或同义的 `target_coordinates_from_pose`。第二参数必须为带契约和T_base_ee的位姿字典，不再接受裸矩阵；该变更防止旧virtual_wrist矩阵与新T_G_TCP组合。已解相机配置与机器人位姿均需同模型契约；输出物理精度标志取双方验证状态，名义CAD位姿不会被升级为实测通过。纯矩阵运算仍可使用低层 `geometry.convert_target`，调用者明确负责坐标含义。

新增待标定配置是 `config/calibration.cad.pending.json`；原 `calibration.pending.json` 不变且仅为历史快照。新配置已含T_ee_tcp，T_base_cam/T_ee_target仍为null。

## 本轮验证

- 初始2项回归先失败：默认仍为virtual_wrist，实际ticks未拒绝；修复后通过。
- 独立审查新增1项回归先失败：旧API绕过契约；修复后通过。
- 最终108项测试通过，数量及命令见 `evidence/cad-integration-20261212/tests.txt`。
- 46姿态 × 3开度 = 138组，828次点往返；参考姿态、非零四轴组合、开度独立、方向向量、非法矩阵、CLI与缺映射阻断均覆盖。
- 最大点往返误差：2.55894e-16 m。
- 最大方向向量往返差：1.84110e-16。
- 最大旋转正交残差：4.44089e-16；与来源解析模型最大旋转元素差1.11022e-15。
- 与来源模型最大位置差：2.50003e-10 m（2.50003e-7 mm），对应来源两种数学实现的微小数值差。
- 夹爪开度变化的空间矩阵差：0。

以上均是数学/软件一致性，不是机械臂实测精度。完整阈值、来源哈希和度量见 `numerical-verification.json`。

原config及evidence共208个既有文件的SHA256在修改前保存，结束时逐一核对，结果见 `preservation-check.json`。其中原PNG/NPZ只保留本地，未纳入Git。

## 运行与交付

```powershell
Set-Location 'D:/codex/机械臂/eye_to_hand_20261211'
$py = 'D:/orbbec-gemini2/.venv/Scripts/python.exe'
& $py -B -m handeye robot-state --joint-rad 0 0 0 0 --point-base 0.3 0.1 0.2
& $py -B -m handeye.verify_cad
& $py -B -m handeye.verify_cad --source 'D:/arms/outputs/angle_control_20261211'
& $py -B -m unittest discover -s tests -v
```

本仓库分支 `projects/eye-to-hand-calibration`，只提交本次接入改动；远端仍为用户已确认的codex-git。最终commit与同步状态以本轮交付回复及Git记录为准。本报告另存D盘Obsidian机械臂项目目录。

后续具体依赖：冻结实际编码器到CAD关节角映射（特别是腕部相位/零位）、按真实反馈验证适用范围；再核验板固定与新鲜设备状态并安排授权采样。此次不会重测CAD尺寸，也不重新选择TCP。最新控制聊天的dev14/HOME记录与此前故障不同，本工程历史故障JSON不得作为当前状态查询。
