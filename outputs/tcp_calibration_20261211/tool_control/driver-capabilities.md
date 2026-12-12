# 硬件工具轨迹接口离线审查

## 独立实施计划（实施前记录）

本子任务仅改 `app/drivers.py`、程序目录 `tests/test_tool_hardware_contract.py` 和本文；主 agent 负责 CAD FK/IK 与控制集成。只读检查代码，不访问串口、相机、实机，不刷机、不 HOME、不提交。

1. 分别追踪角度程序实际 runtime、实际 dev12 候选服务及固件分发、运动和停止路径。
2. 若有满足连续同步 XYZ 的原生接口，沿用取消、停止、扭矩语义；否则只实现准确的拒绝诊断。不得用循环阻塞 `move_pose` 代替连续轨迹。
3. 先以 Fake 建立失败测试，再实现诊断并回归既有驱动测试。保留默认设备身份与所有实机验收门槛。
4. 给出能力证据、encoder 映射缺口及后续最小修改范围。用户已确认 CAD TCP；诊断不得把已知 CAD 尺寸称为未测。

## 已核实代码证据

以下 runtime 路径相对本工作树；候选路径根为 `D:/arms/outputs/full_range_correction_20261211/motion_precision_candidate`，只读审查，不代表当前板载身份或实机验收。

| 代码 | 已核实行为及含义 |
| --- | --- |
| `outputs/angle_control_20261211/app/drivers.py:31` `_service` | 实际导入本程序 `runtime/control/service.py`，没有选择 dev12 候选服务。 |
| `outputs/angle_control_20261211/app/model.py:1,19` | 编码器相对 HOME 角度明确不是 DH 关节角；默认身份仍为 `2.0.0-rc.9-dev.9`。 |
| `runtime/control/service.py:316,361,445,475` | `_ready` 要求静止；`move_pose` 进入 `_wait_motion`，要求三个新静止到位反馈；`move_sequence` 顺序等待每次 `move_pose`。不构成连续轨迹。 |
| 候选 `client/control/service.py:587,617,661` | dev12 的 `move_pose/move_sequence` 同样等待到位；`press` 只接受一个逻辑轴和方向。 |
| 候选 `firmware/include/controller.hpp:1007` `movePose` | 活跃运动拒绝 `busy`，要求静止和互补肩目标；运动中不能通过重复 pose 更新连续轨迹。 |
| 候选 `firmware/include/protocol.hpp:327` 起的 visual 分发；`controller.hpp:1126,1149` | 实际存在 `visual_begin/update/finish`。这是受限视觉目标更新：速度 1–10 tick/s、加速度 1、窗口宽度最多 256 tick、固定夹爪、递增视觉帧、观测有效期 700 ms、会话 20 s、变化目标至少间隔 100 ms、等待寄存器确认、反向要求静止。不能伪造视觉观测来执行普通 XYZ 计划。 |
| 候选 `firmware/include/bus_protocol.hpp:18` | `SYNC_WRITE` 一包写多个目标，但每轴使用同一 speed/acceleration，没有各点时刻、各轴持续时间或插补。同步写寄存器不等于关节同步到达，更不等于 TCP 直线。 |
| `runtime/control/service.py:707,737`；候选 `controller.hpp:333` | 普通 stop 通过 release/保持并核实静止；visual stop 会取消 visual 并释放 lease。直接复用普通服务对 lease 的假设也不成立。 |

结论：已检查的实际服务没有可供 `HardwareDriver.follow_tool_plan` 使用的连续同步 XYZ 契约。保留现有服务与固件；驱动应报告 `tool_trajectory_unsupported`，同时明确 encoder 到 CAD 关节的安装映射尚未经过实机验收，不能再报告笼统的 `tool_geometry_unverified`。

## Encoder 映射与 CAD 的区别

CAD TCP 已由用户确认，是离线几何输入。它不自动提供各关节的编码器零点、正负方向、传动比例及安装坐标对应关系。`model.py` 的 `(tick - HOME_TICKS) / TICKS_PER_DEGREE` 只定义界面相对角度，不能直接当成 CAD 关节角；肩副舵机的 `4096 - primary` 是控制约束，也不证明 CAD 零位。

当前直接证据：`outputs/angle_control_20261211/config/tcp_cad_fixed.json:229` 的 `encoder_mapping` 为 `null`，`:292` 标记 `pending_physical_acceptance`。历史离线轴诊断 `outputs/tcp_calibration_20261211/field/axis_identification/real-session-diagnostic.json:3608` 也明确没有建立 CAD 系有符号轴和关节零位。这些是保存的证据，不是本轮实机测量。

正式硬件映射至少需关节/舵机对应、CAD 参考位对应的 encoder tick、正方向、tick/radian 比例、安装坐标变换及独立实机验证证据。CAD 离线模型可以使用明确标记的假设映射；该假设不能解除硬件 XYZ 门槛。本任务不修改标定文件，不把已有 CAD 数据降级为缺失尺寸。

## 后续最小改动（本次不实施）

1. 在已有固件控制器中明确实现通用、带时间约束的多轴轨迹机制及反馈；需定义寄存器接受与执行进度、缓冲耗尽、取消、lease 超时和保持扭矩。现有 visual 更新代码可供工程参考，但不能仅重命名或伪造视觉字段。
2. 对应服务实现上述实际协议，沿用优先停止和 generation 取消，并明确停止后的 lease 状态；此后才接入驱动。不添加仅为 Fake 服务准备的发现/委派接口。
3. 单独建立并验收 encoder→CAD 关节映射，再进行授权的硬件 XYZ 路径和停止验收。适配 dev12 需独立的真实身份与兼容性决策，不能修改默认身份绕过核验。

## 实施与验证记录

已实现：`HardwareDriver.follow_tool_plan` 保持主控制器使用的参数契约，使用已有 token/callback/disconnecting 语义返回 `cancelled_before_dispatch`；其余请求直接抛出 `DriverError('tool_trajectory_unsupported', status)`。`status['tool_capabilities']` 包含实际服务路径、`continuous_synchronized_xyz=False`、两个 blocker 及六项 encoder 映射所需证据。拒绝不进入 `_run`，不获取 lease，不调用 service，不执行 continuation，不改变故障、停止或扭矩状态。普通角度、夹爪和停止入口未改。

主 agent 可读取 `DriverError.status['tool_capabilities']` 展示缺口；这些诊断不表示已扫描或已连接设备，也不是探测未来服务能力的接口。离线 CAD 模型继续由主 agent 集成，不需要重新测量已确认的 CAD 尺寸。

最终主agent集成：新测试放入 `outputs/angle_control_20261211/tests/test_tool_hardware_contract.py`，在程序全套测试中自动发现；旧拒绝诊断断言已更新。全套413项测试和27项子测试通过，包含本子任务11项Fake契约测试及原驱动回归。

子任务实施中，新测试在修复前10失败1通过；修复后新增契约全部通过，曾有1项旧错误字符串断言失败，主agent更新后消除。没有修改真实服务、固件、默认设备身份或停止/扭矩实现。全程没有枚举串口、连接设备、相机访问或HOME。
