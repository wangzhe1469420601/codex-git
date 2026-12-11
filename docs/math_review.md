# 离线数学独立计划与主方案审阅

## 独立计划（实现前）

1. 统一 `T_parent_child` 左乘列向量约定，米为平移单位，输入旋转矩阵；内部旋转向量用弧度。先写刚体变换、点/姿态与 TCP 转换及 rational Brown 去畸变的测试。
2. 用非平凡 X、Y 生成 `B_i = inv(X) A_i Y` 的合成样本，验证 OpenCV 参数反向约定；只依赖 NumPy、OpenCV 和 Python 标准库。
3. 最少 15 个有效姿态。检查相对旋转幅度、旋转轴覆盖和旋转导致的平移可观测性；确定性随机子集拟合、共识筛选与重拟合剔除坏样本，保留逐样本残差和原因。
4. 输出 X、Y、xyzw 四元数、毫米/度闭环残差及像素重投影统计。用噪声、离群、共轴/小角度、TCP、畸变和输入校验测试验收。

## 对主方案的独立审阅

已读取 `docs/plan.md`。数学职责、离线先验收和真实配对样本不足不输出伪标定矩阵的安排合理；本任务只改指定五个文件，不访问硬件，不递归分派，不提交，由主 agent 整合。

固定相机 Cam，板 target 固定于 EE。定义 `A_i=T_base_ee`、`B_i=T_cam_target`、`X=T_base_cam`、`Y=T_ee_target`，则 `A_i Y=X B_i`，等价于 `inv(A_i) X B_i=Y`。OpenCV `calibrateHandEye` 要求 `gripper2base * result * target2cam` 为常量。因此其 `gripper2base` 输入必须是 `inv(A_i)`，`target2cam` 输入是 `B_i`，返回值就是 **X**，而不是 `inv(X)`。再由 `Y_i=inv(A_i) X B_i` 求 Y。测试必须同时采用非零平移和不同轴旋转的 X、Y，避免单位变换掩盖方向错误。

相对坐标为 `point_ee=inv(T_base_ee) point_base`，`point_tcp=inv(T_ee_tcp) point_ee`；完整姿态按同一乘法链转换。仅给点时绝不构造单位朝向。未提供 TCP 外参时 TCP 结果为 `None`，不能默认为 EE。

深度定义为相机光轴 Z（米），不是光线欧氏距离；像素必须对应内参与畸变模型所在的同一图像。Brown rational 系数顺序为 `[k1,k2,p1,p2,k3,k4,k5,k6]`，使用 OpenCV 去畸变后反投影。其他畸变模型不能冒用这些系数。

退化检测应在剔除前和最终内点上执行；多数量的共轴或重复姿态不能替代有效旋转覆盖。重投影误差来自调用者已有板检测，本模块没有角点/板几何输入，不能自行声称重新计算了重投影。闭环残差是拟合一致性指标，不能替代独立实物精度测试。

## 精确 API

`handeye.geometry` 的公开接口：

```python
validate_transform(T) -> numpy.ndarray  # (4, 4), float64, independent copy
invert_transform(T) -> numpy.ndarray    # (4, 4)
transform_point(T, p) -> numpy.ndarray  # (3,)
pixel_to_camera(u, v, depth_m, intrinsics, distortion=None) -> numpy.ndarray
convert_target(T_base_cam, T_base_ee, point_cam=None, pose_cam=None,
               T_ee_tcp=None) -> dict
rotation_to_quaternion_xyzw(rotation) -> numpy.ndarray  # (4,), xyzw
```

- `validate_transform` 检查有限 4×4 数组、最后一行、正交旋转及行列式 +1；绝对容差 `1e-6`，不自动正交化，不接受反射/尺度。错误抛 `ValueError`。
- `transform_point` 仅接受 `(3,)` 点。输入为列表或数组均可，所有坐标单位为米。
- `intrinsics` 接受标准无斜切 3×3 OpenCV K，或包含 `fx,fy,cx,cy` 的映射。`distortion` 接受 `None`、空数组或 4/5/8 系数向量；8 系数是本文前述 rational 顺序。鱼眼、12/14 系数模型不在范围内。
- 当前指定环境为 **OpenCV 5.1.0**：`cv2.undistortPoints(..., criteria=...)` 支持自定义迭代条件，旧名 `undistortPointsIter` 不存在。使用最多 100 次迭代、`1e-12` 像素收敛条件，再前投影验证误差不超过 `1e-5` 像素。
- `convert_target` 必须且只能指定 `point_cam` 或 `pose_cam` 一个，返回键为 `point_base, point_ee, point_tcp, pose_base, pose_ee, pose_tcp`。点输入的三个 `pose_*` 一律为 `None`；姿态输入还提供姿态原点的 `point_*`。缺少 `T_ee_tcp` 时两个 TCP 字段为 `None`。数组均为独立计算结果。
- `rotation_to_quaternion_xyzw` 输入 3×3 合法旋转；返回单位 xyzw，使用 `w>=0` 的符号约定，含单位旋转及接近 180° 的测试。

`handeye.solver` 接口：

```python
solve_samples(
    samples, *,
    min_samples=15,
    max_reprojection_error_px=3.0,
    translation_threshold_mm=5.0,
    rotation_threshold_deg=1.0,
    min_rotation_deg=10.0,
    min_axis_ratio=0.1,
    min_inlier_fraction=0.6,
    ransac_trials=128,
    random_seed=0,
) -> dict
```

每个样本必须是含 `T_base_ee`、`T_cam_target`、`reprojection_error_px` 的映射。前两项是米单位 SE(3)，第三项是有限非负像素误差标量。可以附带其他元数据；求解器不修改输入。非法矩阵、缺字段、负值/非有限误差直接报 `ValueError`，不悄悄当作离群点吞掉。

算法先按重投影阈值筛选，再用全体有效样本及固定种子的六姿态随机子集调用 OpenCV PARK。对每个候选求 `Y_i=inv(A_i) X B_i`，平移算术平均、旋转用弦距离均值（SVD 投影到 SO(3)）。按闭环平移和旋转双阈值确定共识，优先内点多、其次归一化残差中位数小的候选，然后重拟合到内点集合稳定。随机子集可以少于 15，但**最后解必须至少有 15 个内点**，并且不少于原始全部样本数的 `min_inlier_fraction`；`min_samples` 只能提高，不能低于 15。

退化检查使用所有姿态对的相对旋转向量：最大相对转角至少 `min_rotation_deg`；旋转向量矩阵第二/第一奇异值之比至少 `min_axis_ratio`；第二奇异值除以姿态对数平方根对应的转角至少 `0.2*min_rotation_deg`。这检查的是至少两个非共轴、幅度足够的旋转方向，关系到平移可观测性；不要求三轴全部充分激励。机器人与相机两侧、剔除前和最终内点都检查。共轴、近共轴、纯平移、小转角或无法形成足够共识时抛 `ValueError`，不返回标定矩阵。

返回值全部可 JSON 序列化（矩阵/向量为列表）：

| 字段 | 含义 |
| --- | --- |
| `T_base_cam`、`T_ee_target` | 分别为 X、Y，4×4，平移单位米 |
| `quaternion_base_cam_xyzw`、`quaternion_ee_target_xyzw` | X、Y 的单位 xyzw 四元数 |
| `sample_count` | 全部输入样本数量 |
| `inlier_indices`、`rejected_indices` | 原输入零基索引 |
| `sample_residuals` | 每个样本的 `index,inlier,translation_mm,rotation_deg,reprojection_error_px,rejection_reason` |
| `residuals` | `all`/`inliers` 下分别有 `translation_mm`、`rotation_deg` 统计 |
| `reprojection_error_px` | `all`/`inliers` 的调用者提供误差统计；不是重新检测或重算角点 |
| `excitation` | `eligible_robot,inlier_robot,inlier_camera`，含最大相对转角、轴覆盖比例、第二旋转方向 RMS |
| `thresholds` | 实际阈值、最少内点数、随机种子、试验次数配置 |
| `method`、`convention` | 方法和变换方向说明 |
| `physical_verified`、`status` | 固定为 `false`、`"offline_unverified"` |

每份统计包含 `count,mean,median,rms,p95,max`。平移闭环残差为 `1000*norm(t(A_i Y)-t(X B_i))`；旋转残差为 `R(A_i Y) R(X B_i)^T` 的主转角（度）。被剔除样本仍基于最终 X/Y 计算残差。`rejection_reason` 为 `null`、`"reprojection_error"` 或 `"closure_residual"`。默认质量门限只是软件筛选配置，不是对机器人或相机精度的保证。

## 离线验收结果（2026-12-11）

指定解释器 `D:\orbbec-gemini2\.venv\Scripts\python.exe`，NumPy 2.5.5、OpenCV 5.1.0；仅使用 NumPy、cv2、Python 标准库。两个测试文件共 **22 项测试全部通过**，其中几何 11 项、求解 11 项。命令在项目根目录执行，`-B` 禁止生成额外字节码文件：

```powershell
& 'D:\orbbec-gemini2\.venv\Scripts\python.exe' -B -m unittest discover -s tests -p 'test_geometry.py' -v
& 'D:\orbbec-gemini2\.venv\Scripts\python.exe' -B -m unittest discover -s tests -p 'test_solver.py' -v
```

实测测试用时分别为 0.117 秒和 0.686 秒。首次测试暴露的 OpenCV 5.1 接口命名差异已修复；求解测试先于求解模块创建，初次导入失败，模块实现后通过。最终验收无失败项。

合成数据种子 17，X 与 Y 均为非零平移和不同轴非零旋转。噪声模型为机器人每轴旋转标准差 `0.0006 rad`、平移 `0.00015 m`，相机板姿态每轴旋转 `0.0012 rad`、平移 `0.0004 m`，各向独立高斯，右乘测量扰动。测试中位姿的可见性未建模，不对应真实采集工作空间。

| 场景 | 内点/总数 | X 位置误差 mm / 角度误差 ° | Y 位置误差 mm / 角度误差 ° | 内点闭环 RMS mm / ° |
| --- | --- | --- | --- | --- |
| 无噪声 | 20/20 | `<1e-9` / `<1e-6` | `<1e-9` / `<1e-6` | `<1e-9` / `<1e-6` |
| 两端测量噪声 | 35/35 | 0.707974 / 0.032306 | 0.332024 / 0.034267 | 0.682745 / 0.131923 |
| 噪声 + 8 个坏位姿 + 1 个重投影异常 | 31/40 | 0.873891 / 0.033646 | 0.396211 / 0.038399 | 0.696196 / 0.123571 |

第三组精确剔除索引 `[0,3,6,8,11,15,21,28,35]`，无误剔除；8 个坏位姿保持低重投影误差仍能被闭环拒绝。另测了反向约定错误、少于 15 个样本、筛选后不足 15、纯平移/共轴/近共轴/小角度退化、仅离群点提供第二轴覆盖、完全无一致关系、确定性与输入不变、rational Brown 前投影反投影、旋转 TCP、点输入不产生姿态、非法输入和四元数近 π。

**仅完成离线数学与软件验收，未经实机验证。** 没有操作硬件，没有创建真实标定结果；Git commit/push 由主 agent 统一处理。本任务只写 `handeye/geometry.py`、`handeye/solver.py`、`tests/test_geometry.py`、`tests/test_solver.py`、本文五个文件。
