# 角度控制与安全复位独立复核

复核者 `home_compensation_review_20261210`，内部子 agent；任务 `angle-review-20261211`。只修改本报告，不改实现、不访问串口或相机，不修改旧手动软件。

最终结论（2026-12-11）：当前角度控制与安全复位实现的独立复核通过，无剩余代码阻断，可以按默认 Mock、未连接的方式交付。结论覆盖离线/Mock/FakeService 与 GUI 生命周期验证，没有新增实机验收。主方正在补 README、来源清单和未连接窗口目视，最终交付说明需保留本报告列出的真实硬件边界。

独立精简计划：

1. 对照已保存 HOME 零点、4096tick/360deg、限位和肩配对规则，核对单轴/多轴映射及 Mock/硬件契约；明确这不是 DH 角和夹爪毫米开度。
2. 核对配置持久化和确认复位：board_home 只能原保存目标与 40/2，自定义 pose 需普通肩4096及限位；启动/连接/故障不得自动复位，README 如实说明板端接回12V的现有自动 HOME。
3. 核对 STOP 独立通道、预检后 epoch 防迟发、四类异常只尝试一次停止且锁定后续目标、线程与串口释放和界面不伪报停止；复用针对性测试结果，报告仅离线/Mock 验证，不声称新实机验收。

当前状态：已读主方计划并认领，等待模型/Mock、通信和主方方案互审及可审代码。尚未作可交付结论。

最小方案互审：模型/Mock 方 coord 401 的 HOME0、4096tick、先查角再量化、软限位只能收窄、board_home 40/2/custom4096、原子保存和异常锁存方案同意；通信方 coord 402 的冻结服务封装、单串口、本地 snapshot、真正 dispatch 前取消复核、失败原样交控制器一次 stop、close 失败不伪报释放方案同意。已静态读模型初稿，未见阻断，等待最终接口和针对性测试结果；没有运行实现中的测试或访问设备。

模型/Mock 最终静态审：角度映射和普通肩 profile 交集、round 前越界检查、bool/NaN/Inf 拒绝、原子保存、HOME/pose 区分正确。Mock 缺省未连接、连接不产生命令，仅插值；token/callback 在写前及执行/结束复核，故障锁存，断链不伪报停止或目标保持。已读交付与 41 项核心通过结果，不重跑。

硬件 Driver 最终静态审：构造/snapshot 不扫描或开端口；connect 要求现场 flags/CP210x/完整两表和 HOME 身份；move 只传原 tick，独立 STOP，不等待长任务 operation 锁，service 真正 dispatch 前再次取消复核；board_home 原保存点/40-2，custom 走配对 pose；异常原对象/code 向控制器上抛，不自动 recover/retry，关闭失败保留实际 owner。已读 25 个 FakeService 通过检查及代码，没有真实串口操作。低速复位上限和跨 controller/disconnect 的单次异常 stop 仍等主方集成路径核对。

更新：模型方按互审补充 custom safe reset 只能 1..40 tick/s 的失败复现与修正，最新 42 项模型/Mock 测试通过；普通 move 1..200、board_home 固定 40/2 不变。

控制器 13:41 开发快照存在两项阻断，已通过 coord 430/431 通知主方和 Driver 方：stop 将 not_connected/stop_verified=false 当作“已停止”，不符合断连后停止未知事实；controller.disconnect 先 stop 再调用内部也 stop 的 driver.disconnect，故障自动 stop 后再断开会重复停止，需跨层保留已尝试事实和真实计数。配置确认/保存、低速复位与 token 准备路径已静态读，待这两项及最终 GUI/CLI 集成完成后复核。

最新集成修正已静态确认：controller 不再接受 not_connected 作为已停止，异常后 stop_attempted 保留并禁止新目标；Driver stop 以每动作缓存结果/原失败，disconnect 不再次调用底层停止，新显式动作重置。signal_stop 只改代次和 Event，不争用服务持有 I/O 的状态锁；30 个 FakeService 针对项已通过（含停止失败不重试、跨层计数与锁占用时 UI 无阻塞），未重跑。GUI 默认 Mock/未连接，tick/deg 可切换，单/多轴和安全姿态保存/复位分别确认；poll 只读本地健康快照，不显示温度。CLI 复位确认在连接前检查，正常/故障没有自动 reset。Mockdemo 最初 priority_stop 结果字段判定失败已被修正为共同 interrupted 契约，最新 reports/mock-demo.json passed=true；这是离线结果，不是实机精度证据。

最终集成重点复核：

- 当前 controller 的 stop 只接受实际 stopped 或 stop_verified=true；not_connected/verified=false 不再产生“已停止”事件。错误对象/code 锁存，后续目标被拒绝，连接、启动、故障均没有自动 reset/recover/retry。停止验证失败与通信端口释放是不同事实；已实际关闭但旧 sticky error 仍抛出时，保留错误并如实显示端口已释放；仍连接时保留 driver owner/fault，不伪报关闭。
- controller stop_attempted 与硬件 driver 每动作一次 stop 缓存配合，异常自动 stop 后 disconnect 不再重复实际 service.stop；失败也缓存而不自动重试。新用户显式动作才重置，排队动作 token/callback 在实际发送边界复核。signal_stop 不取服务随 I/O 持有的锁，长动作和复位等待不阻塞优先 stop。
- 单关节和五逻辑轴同步输入使用同一模型/软限位；整数 tick 与角度可切换，速度显示 deg/s、加速度显示原始值。六舵机五通道及主/从肩反馈分开，角度 0 是原保存 HOME 编码器参考，不是 DH 或夹爪毫米。普通肩 pose 的 4096 和 board_home 的 4089 分开。
- 配置保存和实际复位是分离的确认动作，GUI askyesno 显示安全目标及速度，CLI --confirm 在连接前校验。保存输入为软件安全姿态不执行运动，也不改板端原 HOME。board_home 仍 exact `[2040,2040,2049,2140,2567,2514]`、40 tick/s（3.515625deg/s）和加速度2；custom 安全 pose 低速上限40tick/s、普通肩和4096并经过全六轴限位，原目标 ±8 仍由冻结服务验收。
- GUI 默认 Mock 未连接、无端口枚举/打开或未连接串口轮询，poll/check_health/snapshot 只读本地状态；设备操作在 worker/priority，温度没有作为界面项目显示。Mock 只插值，不能证明真实机械动力学、负载适用性或补偿精度。硬件多轴 pose 不声称已具备全域补偿。

验证证据：主方本轮一次 `pytest tests -q` 为 88 passed、5 subtests（42 模型/Mock、30 硬件 Driver Fake、16 controller/GUI）。已阅读对应测试的边界与当前代码，包含 mapping/limits、保存确认持久化、单/多轴、复位、停止并发、五类注入异常、锁后续目标及 GUI 默认 Mock 生命周期；未重跑已通过套件。`reports/mock-demo.json` 最新 11 项 checks 全 true、passed=true，real_hardware_access=false。初次 demo priority_stop=false 是判定误以为 Mock 总有 status=interrupted，改用共同 interrupted bool/结果契约后通过，未修改模型运动行为，也未把初次失败算成功。

`reports/runtime-sources.json` 的 8 个 runtime 文件与原 manual 程序来源逐一计算 SHA256，源和目标均匹配清单、0 差异，证明复用冻结服务且没有改旧软件。审计辅助脚本一次用系统默认 GBK 读取 UTF-8 GUI 文本报 UnicodeDecodeError，改显式 encoding=utf-8 后检查通过；该读取错误没有更改实现或触发设备动作。

交付边界必须保留：软件启动/连接/故障不自动复位，板端固件已有“接回12V后自动 HOME”行为仍然存在，本次没有刷机或修改该行为；未知方向/幅度/负载、广域多轴精度与新的实机验收不能从 Mock 通过推出。README 和最终窗口目视由主方完成，无需为本复核追加硬件动作。只读独立复核任务至此完成。
