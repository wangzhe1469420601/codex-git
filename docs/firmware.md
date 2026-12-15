# 机械臂 2 固件

统一版 2.0.0-rc.9-dev.54-arm2 仅完成离线构建。默认环境 roarm_l0，协议 arm-rebuild/1，115200 波特 JSON 行。版本后缀区分独立分支。上电可能触发自动 HOME。本次没有刷机、接线或实机验收。

## 两个分支的差异与取舍

对照机械臂2 的 87e07be 和补偿项目 d945b55 的 outputs/continuous_home_1213/runtime/firmware。该目录与本机 1fbddf6 的目录逐文件一致。dev53 缺少机械臂2 所需的连续 Jog、主动 HOME、独立夹爪和短状态刷新，单靠升级电脑端不能提供这些板端行为。

| 文件 | 统一版处理 |
|---|---|
| controller.hpp | 继承 dev53 正反向独立响应记录、跨租约保持、逐轴复位进展、双肩配对制动与合法保持检查、测量保持证据、上电清除旧验停证据、通信积压停机。保留 dev50 的主动 HOME、夹爪、多关节 Jog、失联停止 |
| timed_trajectory.hpp | 保留 dev53 的观察时间扣除，加入 Jog 速度斜坡和单个待写目标。等待期间不累积位移 |
| protocol.hpp | 继承 dev53 实验版能力清单、恢复限制、response_wait 记录和超长故障包优先保留验停证据。增加 jog、poll、home、grip、fast_snapshot 五项能力和对应接口 |
| serial_pipeline.hpp、main.cpp | 复用 dev53 三槽按序回复与积压保护。保留本项目 40 ms 采样启动间隔，dev53 在上次采样结束后等待 50 ms |
| native/protocol_cli.cpp、native/check_jog.py | 保留机械臂2 的合成冷启动、跟随反馈、短回复和目标写入计数，补测 300 ms 边界。模拟器没有物理总线和真实原始寄存器采样 |
| platformio.ini | 保留 roarm_l0 默认环境。dev53 原目录默认环境为 roarm_original |
| 其余公共文件 | preserve_nvs.py 以及补偿库和表、总线、fast908、HOME 反馈和身份、普通保持、NVS、OLED、供电见证、终点反馈共 11 个头文件无源代码差异 |

dev53 控制器保留 32 tick 观察窗口、8 tick 同向进展、64 tick 累积跟踪限制。无响应或错向直接故障。正向进展不足时全轴冻结，最长 300 ms。仅新采样达到要求才继续。Jog 在冻结中收到速度变化，拒绝旧目标、结束控制并返回 jog_changed_during_wait。失联超时和停止命令继续生效。

## 连续运动

通过 hello 获取 status.session_id，begin 通过现场确认并成功接管后，用递增 seq 和当前 session_id 发送 op=jog。v 是底座、肩主、肘、腕的四个整数速度，单位 tick/s，范围 -40 至 40，肩从反向同步，夹爪固定。单轴退出将对应速度置零，其余轴原样续发。成功短回复含 seq、ok、error、p；p 是最近采样的六路位置，不代表新采样或到位。

板端按 20 ms 最小间隔积分，保留小数 tick。建议主机每 20 ms 发送最新向量，不排队补发。普通心跳不能替代 jog；150 ms 无有效 jog 触发 jog_timeout，单次上限 120 s。全松开立即发 stop，等待停止反馈 stop_evidence.verified，不能把收到 stop 回复当作已停。原定时轨迹与 jog 互斥；L0 的 completed 仅表示静稳及目标寄存器验证，不是位置精度合格。

每个积分周期各轴速度最多变化 10 tick/s；反向经过零速，单轴退出有短暂减速。全松开直接发 stop，不等速度渐变。建议仅使用原始 jog 短回复每 20 ms 续发；若同时请求完整快照，应按串口预算降低续发频率，例如每 40 ms 一次附 fast 的 jog。固件按 40 ms 采样起点间隔轮询，实际新帧率和实时性须另行测量。

## 主动复位与短反馈

接管后可发 home 或 grip（整数 tick）。两者均需通过静止和保持验证，夹爪使用独立 ID1，禁止在轨迹中改变。主动复位走同步 HOME 通路，不重新武装上电周期；主动动作结束后回到 manual，active=false，不表示精度达标。

poll 带 session_id，持有租约时续心跳，不替代 jog。begin、home、grip、jog、trajectory_begin、trajectory_append、stop 可附 fast:true 请求同格式快照。p / target / goal 分别为最新采样、物理目标、驱动目标，frame 为采样序号；voltage 为毫伏；traj、id、count 为轨迹状态、编号、缓冲已用点数。故障时以 fault 和 reason 为准。stop 后保留原会话号用于 poll，直到 state=ready、verified=true、lease=false；再以 hello 和 begin 重新接管。

## 离线复现

在 firmware 目录运行以下命令，使用本机已有的 ArduinoJson 头文件，未随仓库分发：

```powershell
g++ -std=c++17 -DEXPERIMENT_L0 -Iinclude -ID:/arms/outputs/home_compensation_20261210_dev9/firmware/.pio/libdeps/roarm_original/ArduinoJson/src native/protocol_cli.cpp -o unified.exe
python native/check_jog.py ./unified.exe
```

模拟器用合成冷启动和理想反馈，_sim.step_ms 推进合成时钟，_sim.track_goals 默认开启。测试覆盖主动复位、夹爪、多轴更新、变速、退出、通讯超时、正常停止与重新接管。连续 50 个 20 ms 步长验证速度斜坡和离散目标；相同目标不重复写总线。它不验证串口时延、实际 50 Hz 达标率、机械制动距离或 ESP32 总线驱动。

原项目 test_dev52_reversal.cpp 使用统一版头文件重新编译运行通过，覆盖 299、300、301 ms，双轴观察、失联、验停和换向。另在 Jog 模拟中测试仅 6 tick 进展，到 300 ms 时分别模拟达到 8 tick 和保持 6 tick，验证一次继续或故障，并验证等待中修改速度会停车。

## 补偿项目客户端

tools/compat/dev53-client.patch 只适用于上述补偿项目的 protocol.py。保留 dev53 原能力校验，新增统一版专用精确集合。没有应用到外部仓库，也不改变刷写清单或实验授权。以下命令从本仓库根目录运行，临时副本验证 dev53 旧记录、统一版 hello 和 status 回包及五类拒绝样本。跨项目部署前还需分别核对上层工具的固定版本检查。

```powershell
python tools/compat/check.py D:/arms-worktrees/p1p2-bf6749 D:/arms/work/robot_control/d53-1215/USB-184506941623.json
```
