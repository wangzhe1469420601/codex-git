# RoArm 固定 TCP：连续轨迹固件、服务及实测映射接入

2026-12-12。本目录接续已确认的固定TCP，不重选工具原点。**2.0.0-rc.9-dev.14 已写入真实主板，USB验证及接电HOME反馈验收通过**，工具运动验收仍待进行。部署证据见 `reports/deployment-usb-20261212/deployment-report.json`，接电结果见 `reports/power-return-acceptance.md`。

## 已实现

- 从已验证的dev13源码建立候选，保留原保存HOME、故障锁存、停止与扭矩保持。新增通用轨迹能力 `timed_trajectory_v1`，不伪造视觉观测，不循环阻塞move_pose。
- 32点滚动缓冲、每批最多8点，按板端毫秒时钟线性插补六轴目标，检查序号、时间、速度、限位、双肩目标互补和固定夹爪。首段从六只舵机真实反馈起步，不在t=0瞬间补齐双肩偏差。
- 连续按压时追加规划，释放走原优先停止。租约过期、缓冲耗尽、调度超过200ms、反馈失效、跟踪超限或目标写入失败会停止并保留故障。显式终点需真实反馈和目标寄存器确认，时间到不等于到位。
- 对应服务、串口编解码、取消、状态增量和反馈校验已实现。保持独立心跳；取消和停止不被下一段规划阻塞。名义目标更新20ms；当前应用的相邻航点至少100ms，适配115200波特率和约2s预填缓冲。不是硬实时保证，也不是已验证的舵机同步精度。
- 实测映射求解和验证使用 `qCAD = sign*(tick-reference_tick)*360/4096 + reference_delta_deg`。绝对基准、来源SHA、训练与留出、双肩反馈和已测区间均保留；生产接口拒绝合成记录或不完整映射。
- 已另行核实官方名义关系：前三轴CAD增量分别为 `-(tick11-2048)*360/4096`、`+(tick12-2048)*360/4096`、`+(tick14-2048)*360/4096`，以原装配相位和电气校零关系保留为条件。腕方向名义为+，安装相位单独待定；见 `reports/official-nominal-mapping.md`。名义分析不冒充实机已验收映射。
- 现有角度程序通过显式配置选择新运行时；每段工具规划绑定实测映射，保留X前/Y左/Z上与独立T。默认仍为Mock，不自动连接。

## 运行与文件

现有程序位于相邻 `angle_control_20261211`。本地解释器继续使用 `D:/arm-rebuild-20261129/.venv/Scripts/python.exe`，没有安装新依赖；本目录忽略的 `.venv` 连接仅供统一升级工具复用该环境。

```powershell
& D:/arm-rebuild-20261129/.venv/Scripts/python.exe ../angle_control_20261211/main.py --config ../angle_control_20261211/config/tool-trajectory.json gui

# 无设备访问：查看一个现场段的方向、幅度和停止条件
& D:/arm-rebuild-20261129/.venv/Scripts/python.exe tools/run_field_segment.py --axis X --direction 1

# 完成真实测量后，验证映射制品并导入新配置；不会连接设备
& D:/arm-rebuild-20261129/.venv/Scripts/python.exe tools/configure_tool_runtime.py --mapping path/to/measured-mapping.json
```

`start-tool-control.ps1`同样打开新配置的界面。`encoder_mapping:null`是当前真实状态，不要手填2048或把HOME角度作为CAD零位。

| 文件 | 用途 |
| --- | --- |
| `firmware/TRAJECTORY_WIRE.md` | 已实现的协议、状态、时间和停止契约 |
| `firmware/include/timed_trajectory.hpp`、`controller.hpp`、`protocol.hpp` | 板端缓冲、运动状态机和协议 |
| `client/control/service.py`、`trajectory.py` | 持续轨迹服务和有界输入队列 |
| `calibration/API.md`、`encoder_mapping.py` | 实测映射格式、求解与运行时验证 |
| `calibration/measurements.template.json` | 未填的真实测量模板 |
| `reports/mapping-audit.md` | 已有8姿态、24帧和CAD证据审计 |
| `reports/mapping-integration-review.md` | 接入复核与机械角测量操作单 |
| `reports/verification.json` | 最终离线验证与交付源哈希 |
| `reports/upgrade-release.json` | 与当前dev12镜像绑定的统一升级计划 |
| `现场实施与验收.md` | 当前阻碍、准备事项及受限批次 |

## 四种状态

| 状态 | 本次结果 |
| --- | --- |
| 已由CAD确定 | 已确认固定TCP、标准右手工具轴、名义连杆与偏置，继续复用 |
| 已通过离线验证 | 通用板端轨迹、服务、生产协议联调、工具控制接入、测量求解器和拒绝/停止回归；具体版本与结果以verification.json为准 |
| 待实物测量 | 前三轴已有官方名义关系，实际装配/校零对应待核实；腕安装相位尚未唯一确定；物理精度、肩主从动态与独立验收待完成 |
| 待现场验收 | USB部署与接电HOME反馈验收已通过；真实XYZ/T方向、连续运动与停止、独立TCP位移精度尚未验收 |

升级前的历史只读查询见 `reports/board-preflight-001.json`，不代表升级后的状态。USB部署记录确认一次刷写、完整读回一致、区外校验通过。用户随后接回12V：六组新鲜位置反馈一致，ready、静止、扭矩开启、无故障；相对保存HOME残差 `[-3,1,-1,6,1,-4] tick`，均在±8tick门限内。启动HOME一次、双肩反馈修正一次，目标寄存器读回与修正后命令一致。串口已关闭。

用户已确认断开12V并授权本批接电 HOME，不重复请求该授权。用户同时确认 CAD 准确，固定 TCP 与尺寸继续采用 CAD；不把 CAD 尺寸确认等同于实机电气零位已经注册。真实映射和运动验收尚未完成。现场脚本不提供故障恢复、HOME、自动重试或参数写入入口。
