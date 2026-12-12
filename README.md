# Eye-to-Hand 手眼工程

当前入口已接入用户确认的 CAD Base / EE=G / 固定 TCP，支持独立于相机的正逆变换和点、方向向量往返。按用户最新指示采用腕部 +45° 安装相位，实际 ticks 可输出名义位姿；映射的物理精度尚未验收，T_base_cam 尚未求出。

最新相位与加减号推导见 [腕部45°计算](docs/wrist45-20261212.md)；基础接口见 [CAD 接入交付](docs/cad-integration-20261212.md)。旧采集、配置和实机状态记录按当时事实保留，不能当作当前设备状态。此次仅离线代码工作。

## 离线使用

```powershell
Set-Location 'D:/codex/机械臂/eye_to_hand_20261211'
$py = 'D:/orbbec-gemini2/.venv/Scripts/python.exe'
# 四角为相对保存 STEP 姿态的几何角，单位 rad；点单位 m。
& $py -B -m handeye robot-state --joint-rad 0 0 0 0 --point-base 0.3 0.1 0.2
& $py -B -m handeye robot-state --joint-rad 0.2 -0.1 0.3 0.4 --direction-base 1 0 0
& $py -B -m handeye.verify_cad
& $py -B -m unittest discover -s tests -v
```

几何角零值指 CAD 参考姿态，不是 HOME、当前机械臂姿态或编码器零位。`robot-state` 不导入设备 SDK，不发送动作。`--actual-ticks` 采用用户指定45°的名义映射，输出中 `fk_verified=false`。显式使用旧无映射配置时仍退出码2，不猜测或回退。

## 接口与配置

- `handeye.robot_kinematics.load_model()` 默认 `config/robot_cad.wrist45.json`；`pose_from_joint_angles(q_rad)` 返回米制 `T_base_ee`、`T_ee_base`、`T_ee_tcp`、`T_base_tcp`、`T_tcp_base` 及来源。
- `handeye.api.robot_coordinates(q_rad, point_base=...)` 或 `direction_base=...` 返回 EE/TCP 局部坐标及回转结果。点应用旋转和平移；方向、位移向量仅旋转，不自动归一化。
- `handeye.api.target_coordinates(calibration, robot_pose, ...)` 在相机外参存在后使用。第二参数现在必须是带完整 B/G/TCP 契约的位姿对象，不能再传裸矩阵。低层数学函数 `geometry.convert_target` 保留明确矩阵输入。
- 新待标定配置：`config/calibration.wrist45.pending.json`；TCP 已知，相机外参仍为 null。
- `handeye.session` 整理原始样本时调用新 FK；新45°配置可重新派生名义位姿；未通过物理验证时不求解外参。旧无映射配置仍记录排除原因。`add-sample` 和 `solve` 均核对新坐标系、TCP 和模型指纹。

## 已确认坐标约定

列向量，`T_A_B @ p_B = p_A`，右手系，米和弧度。

- Base/B：底座回转轴与肩轴高度平面的交点；X 前、Y 左、Z 上。
- EE=G：夹爪双耳内面中心孔轴中点，轴向固连本体。
- TCP：本体前固定铰轴参考中点沿 +G.X 延伸42.600 mm；不随夹爪开度改变。T_G_TCP 从冻结配置读取，不依赖原 HOME 指尖中心。
- Cam：RGB 光学系，X 右、Y 下、Z 前；深度为光轴Z，RGB与对齐深度使用一致内参与畸变。

`T_base_tcp = T_base_ee @ T_ee_tcp`；`T_ee_base = inv(T_base_ee)`。
手眼阶段继续使用 `A_i Y = X B_i`，A=T_base_ee、B=T_cam_target、X=T_base_cam、Y=T_ee_target。

## 历史记录与实机前置条件

旧 `config/robot_kinematics.json`、`config/calibration.pending.json` 及 evidence 中原始8姿态全部保留。旧数学实现保存在 `handeye/legacy_robot_kinematics.py`，仅供显式历史复算，不是当前流程的回退入口。不能把旧 virtual_wrist 样本直接改名为 G。

8个原始采样窗口仍是实测采集证据；按45°配置已输出独立版本的8个名义G系位姿（7拟合+1留出），均未标记为物理验证通过。先前无映射分析保留。后续需核验名义映射的实际适用性、确认新鲜设备状态和板刚性安装，再在既定授权与单一执行者窗口内安排采样。离线模型通过不等于可以执行抓取。

此前工作见 [采集与故障历史](docs/completion-status-20261212.md)、[验证方法](docs/validation-method.md)。历史故障字段不用于判断当前硬件状态。
