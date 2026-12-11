# 完整任务推进记录：同步采集已建立，肘部实机故障阻塞剩余任务

日期：2026-12-12（Asia/Shanghai）。用户要求完成全部离线与实机工作；本轮据此实际开发、测试并采点，没有把计划当成完成。

## 已完成

- 当日Orbbec Gemini 2 RGB/Depth/对齐及内参复检通过；dev12控制板电压12.116V、无故障、六轴有效反馈和扭矩开启。
- 新实现米制完整候选T_base_ee，从实际六舵机ticks计算腕部刚体坐标；独立保留肩从动反馈和TCP未知状态。
- 新实现停稳采样：相机独立进程运行，主进程在有限窗口内读取机器人状态；要求至少4组新鲜反馈、六轴窗口漂移≤2tick、无lease、无写计数变化、相机帧处于同主机时间窗口内。SDK旧帧先丢弃，原始RGB/Depth及哈希、角点、timestamps全部保存。
- 实际取得8个有效采样姿态：sample-001、003、004、005、006、007、008、009。每个3帧RGB-D，共24帧；每帧22个角点。1个姿态的重拍不能计为多个独立姿态。
- 成功执行7次本轮采样运动，包含腕、底座和肘正向动作；普通运动速度22tick/s、加速度寄存器1，每个目标变化≤30tick，夹爪未开合。ID12/13未主动采样变化。
- 独立验证模块可评估留出闭环mm/deg、机器人预测重投影、深度点一致性；会话工具检查原始帧哈希、稳定窗口与模型来源，数据不足不导出外参。
- 8姿态的28对相对转角对比：平均差0.2403°，最大差0.5103°；最大机器人相对转角12.8599°。只表示旋转共轭一致性，不是完整手眼精度。
- 深度角点相对RGB PnP预测的有符号Z偏差，各姿态约-3.20至-3.59mm；3D角点RMS约3.40至3.80mm。它是RGB/Depth传感通道一致性，不是独立机械Base绝对坐标测量。

## 失败与处理

1. sample-000：相机本身成功取流，但SDK启动时共享进程的串口观察超时，另有启动阶段时间戳异常；没有运动。该组剔除。改用独立相机进程后sample-001及后续8组窗口验证通过，保留原失败记录。
2. sample-002：begin暂态stop_evidence更新positions/reference_goal却保留旧residual，严格解析拒绝；目标未发送，end后停稳且无位置变化。源码复核后不放松数值检查：只有精确识别的dev12未验证stopping ACK才另读一次新status，绝不重发begin或采用错误姿态。sample-010的原始脱敏begin回复实际捕获并确认了这个原因。
3. 一次离线FK比较调用漏传model参数，报TypeError，补正后运行成功。
4. sample-010：肘ID14从2190请求2160tick时，寄存器确实接受2160，但在2188停滞；未叠加补偿，供电12.092V。新故障event_id=2，随后的heartbeat因租约释放返回no_lease。标准status.fault仍是历史event1的ID12，已用fault_event(event_id=2)读到当前ID14详细记录，未混淆。

## 最终实机状态与未完成项

sample-010停止保持验证通过，六轴最终位置[2137,2059,2029,2195,2663,2510]（ID顺序11/12/13/14/15/1）；六路有效反馈、扭矩开启，stationary=true、lease=false，port_closed=true；活动故障stalled，event2。停止后的肘保持参考2188，位置2195在8tick容差内。该容差不等于无漂移或外部实测精度。最后只读故障查询未下发任何控制命令。

该意外故障后没有自动recover、再次驱动肘、提高速度/力矩或回零，剩余批次未继续。需要现场检查肘部、连杆、线缆或标定板是否受阻；根据目标寄存器、反馈和电压，不能离线确定机械阻挡、摩擦/回差、负载或舵机控制原因。

当前只有7个拟合姿态、1个留出姿态（按sample编号能被5整除的固定划分，求解之前确定）。会话输出insufficient_data，T_base_cam保持null、grasp_ready=false。没有放宽15姿态最小值，没有输出8姿态伪标定结果。

仍未完成：排除实机停滞并在明确现场条件下处理故障；补足多姿态及留出样本；核验模型的肩/肘/改装腕轴与连杆几何；求解外参并验证；独立Base实测点偏差；正式抓取精度结论。TCP仍为预留参数，未测值不填零。

## 文件与复现

- 原始证据：evidence/calibration-20261212/，NPZ/PNG只保留本地。
- 整理样本与分析：evidence/analysis-20261212/samples.json、report.json。
- 当前故障：evidence/calibration-20261212/fault-after-sample010.json。
- FK：handeye/robot_kinematics.py及config/robot_kinematics.json。
- 采样：handeye/acquisition.py；有限批次：handeye/batch_capture.py。
- 分析：handeye/session.py；独立评估：handeye/validation.py。

最终全套93项离线测试通过，记录evidence/tests-final-20261212.txt。真实证据验证8个停稳姿态、24帧哈希、sample-010只发一次move_axis、停止已验证且串口关闭、event2确认为ID14、无recover/home、未导出伪标定矩阵。当前文档明确记录任务未全部完成，不把软件实现、取流成功或一次运动通过说成手眼标定完成。

独立审阅docs/partial-data-review-20261212.md对全部24帧而非每姿态中间帧计算：527个有效深度角点、1个无效点，3D角点RMS3.557mm，平均Z偏差-3.353mm。docs/elbow-event2-diagnosis.md确认目标2160确已送达、方向正确、22/1未启用40/2专用补偿，停滞根因尚不能确定。完整统计与中间帧会话报告的样本口径不同，不能混用。
