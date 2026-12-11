# 留出验证与深度一致性

## 独立计划及对主采样方案的审阅（2026-12-12）

本任务仅修改 `handeye/validation.py`、`tests/test_validation.py` 和本文档；
只读主计划、求解器和几何约定，使用现有 NumPy/OpenCV 做离线验证。

1. 固定接口及单位，以已知非平凡 X/Y 合成数据建立测试，再实现独立评估。
2. 验证闭环误差、机器人预测重投影及 RGB-D 深度一致性，分别输出统计和证据边界。
3. 测试方向错误、米/毫米混用、噪声、留出异常、畸变、无效深度和非法输入。
4. 主 agent 负责采样、求解和最终实测验收；本任务不访问硬件、不递归分派。

对 `completion-plan-20261212.md` 的审阅意见：

- 四个运动关节不代表四个独立旋转轴。需在既定安全范围内覆盖非共轴 yaw/pitch，
  不能仅改变共轴 shoulder/elbow/wrist，也不能把同姿态连拍计为新增激励。
- 建议在采集前指定 20 个训练姿态和另外 5 个留出姿态，并保存稳定的样本身份。
  训练集自身和最终训练内点均应满足求解器的旋转覆盖检查。
- 留出数据不得参与 RANSAC、剔除、剔除后重新拟合、模型或阈值选择。
  训练模型冻结后评估全部留出姿态；异常必须保留并报告。若据此调整模型，原留出集
  已用于开发，最终验收需要新留出数据，不能重新挑选原来表现好的姿态。
- 5 mm / 1 deg 是预先确定的闭环门槛，不是已达到的真实抓取精度；
  5 个留出姿态也不能证明整个工作空间的泛化能力。

## API

```python
evaluate_samples(
    samples, T_base_cam, T_ee_target, *,
    intrinsics=None, distortion=None,
    translation_threshold_mm=5.0, rotation_threshold_deg=1.0,
)

evaluate_depth_consistency(
    detections, aligned_depth, intrinsics, distortion=None, *,
    depth_scale_m=0.001,
)
```

两个函数均无 I/O、不修改输入、不调用求解器或 PnP，返回可严格 JSON 序列化的字典。
全部变换都是 `T_parent_child`，作用于列向量；平移和物理角点单位均为米。
矩阵必须为有限合法 SE(3)，不自动修复旋转或猜测单位。

`samples` 是非空映射序列，每项必须包含 `T_base_ee` 和 `T_cam_target`。
可选 `object_points_m` (N×3) 与 `image_points_px` (N×2) 必须成对出现且同序非空；
也接受 OpenCV 的 N×1×3 / N×1×2 形式。它们的对应关系应由相同 corner IDs 建立。
提供角点时必须提供内参：函数级 `intrinsics`，或样本内
`camera={"intrinsics": ..., "distortion": ...}`；样本内参数优先。
内参接受零 skew 的 3×3 K 或 `fx/fy/cx/cy` 映射。
畸变接受 Brown 4/5/8 系数向量或 `k1,k2,p1,p2,k3,k4,k5,k6` 映射；
None、空向量或空映射表示零畸变。鱼眼模型不在本接口支持范围。

## 闭环、预测重投影及覆盖

令 A = `T_base_ee`，B = `T_cam_target`，X = `T_base_cam`，Y = `T_ee_target`。
固定 X/Y 后，逐姿态计算：

- L = A Y，R = X B。
- 平移误差 = `1000 * ||t_L - t_R||`，单位 mm。
- 旋转误差 = `acos(clip((trace(R_L R_R^T)-1)/2, -1, 1))`，转换为 deg。
- 机器人预测板姿态 `B_pred = inv(X) @ A @ Y`。
  将物理角点用 `B_pred`、K、畸变投影，与观测像素比较欧氏距离（px）。
  这里没有用 B 做重投影，也不使用输入的 `reprojection_error_px` 来剔除留出数据。
  PnP 自身重投影小，并不能说明 X、Y 或 FK 正确。

`residuals` 包含 `translation_mm`、`rotation_deg` 的 count/mean/median/rms/p95/max。
`sample_residuals` 保留每项误差、是否通过、`T_cam_target_predicted` 和该姿态的
`robot_reprojection_error_px` 统计；未提供角点时后者为 None。
顶层 `robot_reprojection_error_px` 合并所有有角点姿态的逐角点误差，
因此按角点数加权；`reprojection_sample_count` 说明覆盖了多少姿态。
无角点时统计为 None，不伪造零像素误差。

`passed` 要求所有输入姿态同时满足平移 ≤5 mm、旋转 ≤1 deg（可显式传入阈值），
`failed_indices` 保留全部失败姿态；不剔除、不重新拟合。
重投影只作诊断，没有隐含像素通过阈值。
`rotation_coverage` 分别列出机器人和视觉姿态所有相对旋转的最大角、
第二/第一奇异值比和第二轴 RMS。单姿态时这些值为 None。
覆盖报告不会把低激励留出集判成数学非法，也不会替代训练集的可辨识性检查。
调用方负责确认这些输入确实是未参与训练的数据，本函数无法从矩阵证明数据独立。

## 深度一致性与证据边界

`detections` 是单帧 `board.detect` 返回的映射，包含 `T_cam_target`、
`object_points_m`、`image_points_px`。多帧由调用方逐帧调用，并自行保持 RGB、
深度和参数来自同一对齐图像及同一时刻。深度必须已对齐到这些像素及内参对应的图像。

每个角点取最近像素 `(floor(u+0.5), floor(v+0.5))` 的深度，
不钳位、不插值、不用邻域填洞。`depth_scale_m` 是每个原始深度单位对应的米数；
默认 0.001 对应毫米整数图，若输入已经是米则必须传 1.0。
将实际取深度的整数像素去畸变，得到 `[x_n, y_n, 1]`，然后计算：

```text
p_cam = Z_m * [x_n, y_n, 1]
p_board_cam = R_cam_target * object_point_m + t_cam_target
corner_error_mm = 1000 * norm(p_cam - p_board_cam)
signed_depth_error_mm = 1000 * (p_cam.z - p_board_cam.z)
```

Z 是光轴深度，不是沿射线的欧氏距离。最近像素与亚像素角点的位置差会进入角点误差；
在倾斜板上还会产生小的 Z 差，不能把这种采样误差误认成纯传感器深度误差。
边缘混合像素、RGB-D 时间差、对齐误差、板尺寸和 PnP 误差也会进入结果。
本实现比较物理角点位置，不把 RGB 像素加深度反投影自身当成验证。

零/负/非有限深度和越界角点逐项报告为无效，保留其 index 与原因；
全部不可用时抛出 ValueError，不产生“通过”的空统计。
`residuals` 报告有效点的 `corner_error_mm` 和绝对 `depth_error_mm`，
`depth_bias_mm` 为有符号 Z 差均值。`point_residuals` 包含两个相机系三维点、
取样像素和有符号 Z 差，便于追溯。此函数没有默认深度合格门槛。

深度是独立传感通道，但不是独立机械基准。默认与视觉 PnP 板姿态比较，双方共享
相机内参、对齐及物理板几何；此结果不是 Base 绝对坐标测量，也不验证机器人基座、
FK、TCP 或绝对抓取精度。若调用方改用机器人预测板姿态，仍不改变这一证据边界。
两个返回值均显式保持 `physical_verified=False`。

## 合成验证

在既有环境运行（`-B` 避免写入其他目录的 bytecode）：

```powershell
& 'D:/orbbec-gemini2/.venv/Scripts/python.exe' -B -m unittest discover -s tests -p test_validation.py -v
```

测试只使用生成的已知 X/Y、角点和深度；合成误差不是现场精度。
训练/留出整合测试先用 20 个姿态拟合，再评估另外 5 个姿态，
并确认留出异常保留为失败且不会改变模型。

2026-12-12 离线验证：新增验证模块 15 项、既有几何模块 11 项、既有求解器
11 项，共 37 项测试通过。环境为现有 NumPy 2.5.5 / OpenCV 5.1.0。
首次测试在实现前因缺少 `handeye.validation` 模块失败；实现后上述测试全部通过。
本轮未采集或评估真实设备数据，未生成任何真实精度结论。
