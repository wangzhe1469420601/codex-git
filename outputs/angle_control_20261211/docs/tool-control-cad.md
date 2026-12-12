# 已确认 CAD TCP 的工具坐标控制

用户已于 2026-12-12 确认“采用这个TCP”。本程序的离线规划和 Mock 持续运动已接入该 CAD 几何。

## 坐标与模型

- B：底座回转轴与肩轴高度平面的交点；Z 向上，保存 CAD 姿态前方为 X，Y 满足右手系。B 不在底板底面。
- EE=G：夹爪双耳内面中心孔轴中点，固定在夹爪本体。
- TCP：G 中固定 `(108.535744, 0, -10.207566) mm`；工具三轴平行 G，X 前/Y 左/Z 上。
- T：独立夹爪角通道，沿用 `(tick−2514)×360/4096` 的界面角度。正 T 指令张开，故使该角度和 tick 减小；状态另返回 `opening_angle_deg=-angle_deg`。

列向量约定 `p_A=T_A_B@p_B`，长度 mm，接口角度 deg；三维旋转向量遵从右手规则。

```text
T_base_tcp = T_base_ee * T_ee_tcp
p_target   = p_base_tcp + R_base_tcp * delta_tool
R_target   = R_base_tcp * exp(skew(rotation_vector_tool))
```

CAD 轴线与尺寸直接构造名义几何：上臂竖直分量236.815133 mm、前偏30.002399 mm，前臂215.986171 mm。相对平面腕点的固定工具偏置为 `(108.535746,-0.780005,-10.207571) mm`；Y 包含腕中面至平面腕点的 -1.165 mm 基准差。几何模型从 `config/tcp_cad_fixed.json` 生成，不使用旧100 mm合成配置。

## 解析接口

```python
from app.cad_tool import load_cad_tool_model, cad_motion_profile, CadToolModel
from app.model import default_config

model = load_cad_tool_model(default_config())
state = model.forward_geometric([0, 0, 0, 0], gripper_angle_deg=5)
# state: position_mm, rotation, T_base_tcp, T_base_ee, T_ee_tcp, gripper
answer = model.inverse_geometric(
    [354.524316, -0.780005, 226.607562],
    seed_joint_deltas_deg=[0, 0, 0, 0],
    gripper_angle_deg=5,
)
plan = model.plan([2048, 2048, 2048, 2048, 2048, 2514], [10, 0, 0])
```

四个几何角是底座、肩、肘、腕相对保存 STEP 装配姿态的右手增量。算法内部肘角在该姿态为90°，转换由接口负责。`forward_geometric` 不对输入角度进行整数tick舍入；`inverse_geometric` 给出连续解析解，并附模拟整数tick目标。可通过 `cad_motion_profile()` 得到参数字典，在独立测试中修改合法连杆长度后构造 `CadToolModel(profile, config)`，不会改变原配置文件。

`forward(ticks)` 只返回空间状态，便于验证T隔离；`state(ticks)` 另包含完整变换和夹爪状态。`tcp-state` / `tcp-ik` 对应上述几何接口，`tool-plan` 对应局部增量规划，均在构造控制器前返回，不连接设备。

## 模拟角与实机角严格区分

当前 tick 接口使用明确的模拟映射：

```text
base_deg     = 180 - base_tick * 360/4096
shoulder_deg = shoulder_tick * 360/4096 - 180
elbow_deg    = elbow_tick * 360/4096 - 90
wrist_deg    = wrist_tick * 360/4096 - 180
```

`[2048,2048,2048,2048,2048,2514]` 对应 CAD 零增量姿态，仅是模拟基准，不是新的实机 HOME，不写入主板。实际保存 HOME 及原界面角度定义未改变。夹爪本体到TCP的变换已经确定；`encoder_mapping=null` 表示实际关节反馈与几何角的安装映射尚待验收。当前几何接口的合法角范围按模拟映射换算已有硬/软限位，不能据此宣称这些端点已完成物理角标定。

## 四自由度策略与边界

默认 XYZ 增量控制位置并保持当前工具俯仰，偏航由底座旋转决定，滚转不可独立控制。`preserve_orientation=True` 或显式旋转向量是严格完整姿态请求；机构不能满足时返回 `orientation_unreachable`，不悄悄降低约束。

规划检查起点、目标和中间关节插值：六舵机硬/软限位、双肩联动一致性、基座轴附近与伸展/折叠奇异位形、两连杆可达性、逆解分支、量化误差和连续路径误差。T保持原限位、接触锁存处理和开合方向，空间路径保持夹爪tick不变。未知地面为 `tcp_floor_z_mm=null`，不将旧模拟地面高度当作实物工作台；若提供地面，仅检查TCP高度，不宣称整机碰撞检测。

## 持续按压与停止

GUI 的 X/Y/Z/T 按钮保持“按住持续运动，松开停止”。Mock在一次活动操作中连续插值，下一规划窗口从当前模拟关节位置计算新的工具轴，但俯仰参考始终固定为本次按压开始的值，避免量化误差累积；不以反复点击或停稳重启模拟持续运动。释放、移出、失焦、隐藏、切页、Esc/空格及故障沿用现有取消代次和停止逻辑。既有扭矩保持逻辑未改，禁止自动HOME、跳支或失败重试。

## 实机执行与新增连续轨迹候选（2026-12-12）

已检查的当前服务 `move_pose` 等待静止到位，固件运动中拒绝另一个 pose；`move_sequence` 只是顺序等待。总线同步写不提供按时间协调的关节插补，因此不能确保规划中的TCP连续路径。受限视觉更新协议也不能通过伪造观测替代普通工具运动。

以上是原dev9运行时及此前dev12普通运动接口的行为。现已在相邻 `outputs/tool_trajectory_20261212` 中从dev13建立独立dev14候选，实现真正的 `trajectory_begin/trajectory_append` 板端定时缓冲、插补、续接、反馈校验和停止。对应服务使用生产串口编解码并与C++协议程序完成离线联调。板端20ms为名义更新周期，200ms调度超时会停止；轨迹目标更新不等于实测舵机同步精度。

默认 `config/arm.json` 仍绑定dev9；它不会因候选存在而绕过固件身份检查。新配置 `config/tool-trajectory.json` 显式选择 `tool-trajectory-dev14`，绑定dev14固件、原保存HOME及dev13静态HOME禁用身份。它的 `encoder_mapping` 仍为null，因此当前仍拒绝真实XYZ。两种运行时在一个进程内不得混装，切换后重启程序。

实测映射由 `calibration/encoder_mapping.py` 从机械基准、同窗口编码器/角度测量和独立留出求得。`tools/configure_tool_runtime.py --mapping <mapping.json>` 会重新验证嵌入证据、CAD哈希和拟合结果，再写入新的工具配置。规划与每个续接段绑定同一映射摘要，实际反馈和目标均不得超出实测区间。夹爪角度和T方向仍沿用原定义。

启动新候选界面：`python main.py --config config/tool-trajectory.json gui`，默认Mock且不自动连接。完整固件、服务、离线证据、升级计划和现场操作单见 `../tool_trajectory_20261212/README.md`（相对outputs目录）。当前未刷写；一次只读查询确认实机为dev12、stalled事件2、静止且无租约。后续缺口为现场准备、固件升级、真实机械角测量及实机验收，不能将候选构建或合成数据联调称为实机完成。
