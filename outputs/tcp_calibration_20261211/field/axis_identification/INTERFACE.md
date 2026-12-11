# 旋转轴辨识接口（离线）

模块 `axis_identification.py`；依赖仅 Python 标准库、NumPy、OpenCV。所有平移单位 **米**，角度输入 **弧度**，输出同时标注 rad/deg。列向量：`T_A_B` 将 B 点转换到 A。

## 主函数契约

- `encoder_delta(before_tick, after_tick, ticks_per_revolution=4096)`：返回真实反馈之差对应的弧度；必须传入已解缠的反馈，不接收目标值替代反馈，不自动推断跨周方向。
- `estimate_axis(before, after, encoder_delta_rad, *, limits=Limits(), source="unspecified", synchronized=False, rigid_mount_confirmed=False)`：before/after 均为 `(N,4,4)` 数组，每个窗口至少2帧、相机静止、板在同一刚体上且各窗口内部不运动。多帧 SO(3) 投影均值+平移均值，输出 JSON 可序列化字典。
- `fit_fixed_axis(training_motions, *, limits=Limits())`：每个 motion 是上述参数（before/after/encoder_delta_rad 及可选来源标志）的 dict。至少2个同一关节、同一空间轴的动作，输出固定轴模型及逐动作训练残差。若上游关节变化导致待测轴在相机系内移动，应分组，不能混为同一固定轴。
- `validate_holdout(model, held_out_motions, *, limits=Limits())`：使用冻结模型和留出动作编码器角差预测，输出旋转/板原点平移闭合误差、轴向夹角及轴线横向偏移。不重新拟合。调用者保证留出动作/静止窗口未参与训练。
- `multi_axis_observability(axis_results, *, min_eigenvalue_ratio=0.02)`：对通过数值质量门限的轴计算 `sum(I-aa.T)` 的特征值和最小/最大比；共轴/平行/近乎平行拒绝。此处通过只表示轴向激励足够独立，不代表已求出手眼或 TCP。

几何格式非法（形状、NaN、非刚体矩阵、非有限角差）抛 `ValueError`；合法但低质量/退化动作返回 `accepted=False` 并保留 `rejection_reasons` 和可计算诊断。接近零旋转时轴/最近点为 null，不伪造坐标。`accepted` 始终仅为离线数值门限，`eligible_measured_axis` 还要求来源 measured、同步与刚性证据标记；这些标记须由采样负责人根据真实证据设置，函数不认证证据。`calibration_passed` 始终 false，`T_base_cam` 和 `T_Wr_TCP` 始终 null。

## 核心数学限制

`D=T_after @ inv(T_before)` 是相机系空间变换，反序 `inv(T_before) @ T_after` 属于板系，不能混用。`R=Rot(a,theta)`；theta 的符号取真实编码器增量，a 因此表示编码器增加的正向。视觉 `abs(theta)` 与编码器实际角差独立比较，不把编码器直接当视觉角度。

轴线满足 `t=(I-R)c+h*a`，`h=a.T@t` 是本动作螺旋轴向残差。解 `a.T@c=0` 得到离相机原点最近点，完整轴线为 `c+lambda*a`。**lambda 不可由单轴旋转辨识，最近点不是腕中心，不得据此命名物理原点。** 无论多少次同轴动作均存在这个自由度。

`I-R` 的奇异值为 `[2 sin(abs(theta)/2), 2 sin(abs(theta)/2), 0]`。完整条件数无穷（JSON 用 null 并另给秩/不可观测维度），可观测平面条件数约1；同时报告小角增益、方向及最近点一阶不确定性。窗口噪声使用每轴样本离散度/√N，并保留不可缩减的噪声底限（默认旋转0.02°、平移0.05 mm）。数值微分传播两窗口均值的12个独立扰动，包含旋转影响相对平移的耦合；未建模 PnP 旋转-平移相关性、系统偏差、时间相关性，不是实测置信区间。零角附近线性化不可用，明确拒绝。

单次任意非零旋转的横向平移都能被另一条轴线解释，因此单对位姿无法证明无板滑动；拒绝横向位移不一致需要同一固定轴的多姿态拟合与留出。共轴动作不能恢复沿轴绝对原点，也不能提供完整手眼的独立激励。两个非平行轴也不足以凭空得到机器人基座、Wr或TCP的绝对定义，还需要已核验机器人几何、方向/零位、同步数据与独立物理基准。

默认门限为保守算法起点，非实机验收标准：最小角0.5°，近π留出0.5°余量，编码器角误差≤0.5°，方向一阶标准差≤5°，最近点最大主方向标准差≤10 mm，轴向残差≤1 mm，窗口旋转/平移最大偏离≤0.3°/2 mm，同轴方向一致≤3°、轴线最近点横向偏移≤10 mm、旋转/板原点闭合≤0.5°/2 mm。调用者可通过 Limits 显式调整，输出记录全部门限。

历史 dev12 反馈 base=2041→2066，+25 tick=+2.197265625°，其余轴不变；相机和反馈不同步、rigid_mount_confirmed=false，不能作为校准通过数据。任何合成来源也不能升级成实测结果。
