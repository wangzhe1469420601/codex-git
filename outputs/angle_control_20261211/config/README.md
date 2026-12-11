# arm.json 配置说明

程序默认读取同目录 `arm.json`。可通过总入口 `--config D:\某目录\arm.json` 使用独立配置。修改后重新启动程序加载；界面保存姿态则会同步更新本会话并原子保存到该路径。

| 字段 | 含义 | 允许修改 |
|---|---|---|
| schema | `arm-angle-control/1` | 不随意修改 |
| identity | 固件/HOME hash及两套标定表ID/hash | 当前只支持已核实dev9，换固件需重新适配 |
| servo_limits | ID11/12/13/14/15/1六组tick范围 | 只能收窄原profile |
| axes.base/shoulder/elbow/wrist/gripper | 相对原HOME的min_deg/max_deg | 只能收窄物理profile换算域 |
| motion.speed_deg_s | 普通动作默认速度 | 对应1–200tick/s，默认3.515625°/秒 |
| motion.acceleration_raw | 普通动作默认舵机加速度寄存器值 | 整数1–20，默认2 |
| safe_pose.type | board_home或custom | 通过界面/CLI保存并验证 |
| safe_pose.targets_ticks | 六舵机的安全目标 | board_home为原保存点；custom肩配对总和4096 |
| safe_pose.speed_ticks_s | 复位独立低速 | board_home固定40；custom为1–40 |
| safe_pose.acceleration_raw | 复位加速度原始值 | board_home固定2；custom为1–20 |

角度参考固定为原保存HOME：底座2040、肩主2040、肘2140、腕2567、夹爪2514。它表示界面角度原点，和“当前配置的复位目标”是两件事；保存新安全姿态不会悄悄改变角度参考。

校验顺序：读取schema与身份 → 六组profile交集 → 五轴角度域 → 普通速度加速度 → 安全目标/速度/肩配对。角度数值必须有限且不能是bool，在round之前就拦截越界。文件错误直接提示，不自动替换为机械零位或别的姿态。

用户本次选择“暂不改变初始位置”，交付 `arm.json` 保持原HOME安全姿态。2700/1800tick等整数可用于目标输入，不会自动成为新的初始位置。
# 工具坐标配置

`tool_frame.json`记录已确认的固定TCP定义与待测参数；null不是0。`tool_frame_simulation.json`是明确标记synthetic的仿真模型，100mm工具偏移、绕X180°安装旋转和−1000mm的TCP下界均只用于模拟。`tcp_floor_z_mm`只限制TCP，不表示整机避碰。

本次没有实际几何测量证据，实机XYZ不能通过修改verified/synthetic标记开启。工具轴的实际安装方向、工具参考中心偏移与关节映射需分别核验。原`arm.json`的HOME、角度定义、硬/软限位与安全姿态均保留。
