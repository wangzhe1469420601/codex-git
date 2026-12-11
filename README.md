# Eye-to-Hand 手眼标定

当前状态（2026-12-12）：**相机、受限运动与同步停稳采样已实测，取得8个有效采集姿态；新发生的肘关节ID14停滞故障中断了剩余采点。尚未完成真实手眼标定。**
8个姿态具有真实RGB-D和稳定窗口内的关节反馈；FK仍为来源参数模型，尚未通过充分的物理精度核验。当前分为7个拟合姿态和1个留出姿态，未达到至少15拟合＋5留出的门槛，因此`T_base_cam`、`T_ee_target`、`T_ee_tcp`仍未知。不会用单位矩阵代替未知外参。

最新完整进展、失败原因与待完成项见[2026-12-12执行记录](docs/completion-status-20261212.md)。此前2026-12-11记录按历史事实保留。标定板尺寸已经用户确认，无需重复确认。

## 已验证相机

2026-12-11 实测 Orbbec Gemini 2，序列 AY6M86300C8，USB3.0，固件1.4.92，Python SDK2.1.3。Windows UVC/WinUSB 驱动状态OK。
先用既有采集程序读取30帧，随后用本项目工具读取20帧，记录原始深度、彩色和对齐深度。设备已释放。

- RGB：1280×720@30配置；原始深度：1280×800@30配置；对齐到RGB后1280×720。配置帧率不是本脚本实际吞吐量。
- RGB及对齐深度：fx=688.1889038，fy=688.0108643，cx=643.1464844，cy=359.2247925。
- 原始深度：fx=fy=612.7163086，cx=637.9296265，cy=392.6452332。
- 深度比例：0.001米/原始单位；0为无效。这里的d是沿光轴Z的深度，不是到光心的欧氏距离。
- 彩色畸变模型为Brown rational K6。OpenCV顺序为[k1,k2,p1,p2,k3,k4,k5,k6]，完整数值见camera.json。不可忽略畸变或交换系数顺序。
- 数值证据：[camera.json](evidence/camera-complete/camera.json)；初次30帧：[capture.json](evidence/camera-preflight/capture.json)。原始NPZ和RGB/深度PNG只保留本地。

## 坐标约定

所有4×4矩阵使用列向量左乘，`T_a_b` 将b系坐标变为a系坐标。平移为米，角度计算为弧度，报告误差用毫米/度；四元数顺序xyzw。

- **Cam**：RGB光学坐标系，X向图像右、Y向图像下、Z朝前。对齐深度按该网格使用对应内参和畸变。
- **Base**：最终确认的机械臂模型基座坐标系。现有模型X/Y在水平面、Z向上，但实物原点与轴向还需核验，不能默认是底板中心。
- **EE**：明确固定于腕部/法兰的右手坐标系。必须固定定义，禁止混合虚拟腕中心、法兰中心与夹爪尖端。
- **TCP**：夹爪实际抓取中心。`T_ee_tcp` 包含固定旋转和平移，未测量时保留null，不能默认零偏置。
- **Target**：本项目OpenCV生成的ChArUco板坐标系，板平面Z=0，角点坐标由board对象生成；保存角点及ID，不能在采样途中翻转定义。板必须刚性固定在EE上。

令A_i=T_base_ee，B_i=T_cam_target，X=T_base_cam，Y=T_ee_target：

```text
A_i @ Y = X @ B_i
T_ee_cam  = inverse(T_base_ee) @ T_base_cam
T_base_tcp = T_base_ee @ T_ee_tcp
T_tcp_cam = inverse(T_base_tcp) @ T_base_cam
p_base = T_base_cam @ p_cam
p_ee   = T_ee_cam @ p_cam
```

相机相对Base保持静止，所以X固定；EE移动后T_ee_cam实时变化。求解器使用OpenCV PARK，机器人输入为inv(A_i)，视觉输入为B_i，已通过非平凡真值的合成方向测试。

## 需要先完成的实物准备

1. **确认标定板**：推荐本仓库[ChArUco图](board-175x125mm.png)，7×5格，方格25 mm，marker18 mm，DICT_4X4_50，实际图案175×125 mm。打印图案必须指定该物理尺寸，保留外侧白边，不能“适合页面”；尺量多个方格累计长度及marker尺寸，再更新config/board.json。贴在平整、轻量刚性板上；固定在腕部或夹爪固定基体，不能滑动，采样期间不改变夹爪开度。若已有板，先提供类型、格数、实测格长和marker长，不能套用推荐尺寸。
2. **核验FK**：[机械臂接口审计](docs/robot_interface_audit.md)。当前角度GUI不提供完整T_base_ee，GUI的HOME相对角不等于几何关节角；现有模型geometry/mapping/tcp_verified均未通过。先核对关节方向、零位、连杆尺寸、腕轴及Base定义，再由当前串口持有者导出实测ticks和带时间的完整位姿。新程序不能靠重新connect抢租约取姿态。
3. **保持相机和Base固定**；移动相机、基座、改变分辨率/光学配置后，应重新核验适用性。变更板安装会改变Y，不能将变更前后样本混合。

## 采样和待确认运动提案

目标20组拟合姿态，另留5组完全不参与拟合的验证姿态；最终拟合内点至少15组。每组到位停稳后采样，保存实测T_base_ee和同一稳定时间窗内的T_cam_target、角点、重投影误差、原图、深度和原始反馈。

本机为四个姿态关节加夹爪，无法独立实现任意roll/pitch/yaw。不要求不存在的独立滚转；需要不同底座方位、不同总俯仰，以及不同远近和高度。固定底座仅动肩肘腕会共轴退化。

**以下是等待现场确认的初始边界，不是已执行路径，也不是已核验可达的目标：**以确认时的当前姿态为中心，底座±10°、肩±8°、肘±10°、腕±12°；关节速度上限2°/s，每次单关节相对步进不超过3°，夹爪开度保持不变。按“单个动作—停稳—检查—采集”执行，不自动回零。全套动作同时受既有软限位、线缆和桌面/机身碰撞边界约束。若可见性或第二旋转轴激励不足，先重新提出范围，不能擅自扩大。

采样可按5个可见空间位置（中、左、右、近、远/高）×4个可实现的偏航/俯仰组合规划。它们需由已核验FK和现场检查落实为逐点关节目标，不能直接把“左/近”解释为机器人运动命令。验证位姿放在未用于拟合的中间区域。

停止运动后至少稳定0.5 s，检查多帧新鲜实测反馈和图像，再清空相机缓冲并取帧。记录稳定窗口的主机monotonic时间。相机和机械臂设备时钟未完成映射，不能直接相减，也不能用“收到快照的时间”冒充曝光时间。

## 使用方式

2026-12-12新增入口：`handeye.robot_kinematics`从原始ticks生成带来源的候选腕部位姿；`handeye.acquisition`提供有界单关节动作及独立进程相机＋同主机停稳窗口采样；`handeye.session`整理证据、固定划分拟合/留出并在数据充足时求解、验证。当前故障未处理，**不要直接重跑已中止批次**。保存的数据可离线分析，示例：

```powershell
& 'D:\orbbec-gemini2\.venv\Scripts\python.exe' -B -m handeye.session evidence/calibration-20261212 evidence/new-analysis-directory
```

输出目录必须不存在。数据不足时只保存报告和样本，绝不导出可用于抓取的外参。采集目前先保留真实原始证据及`fk_verified=false`，与旧`add-sample`的已核验FK入库路径区分，不能手工改true绕过核验。

使用现有环境，无需新安装：

```powershell
Set-Location 'D:\codex\机械臂\eye_to_hand_20261211'
$py = 'D:\orbbec-gemini2\.venv\Scripts\python.exe'
& $py -B -m unittest discover -s tests -v
& $py -B -m handeye --help
# 只有camera子命令访问相机；目录必须是新的。
& $py -B -m handeye camera evidence/new-camera-run --frames 20
# 离线检测已有帧，画面必须有对应的ChArUco板。
& $py -B -m handeye detect evidence/new-camera-run/camera.json
# 以下需要控制持有者提供真实pose.json；本轮尚无该导出接口。
& $py -B -m handeye add-sample evidence/new-camera-run/camera.json pose.json samples.json
& $py -B -m handeye solve samples.json calibration.json
```

pose.json契约：T_base_ee、units="m_rad"、fk_verified=true、stationary_verified=true、frame_definition、robot_identity、fk_model_sha256、target_mount_id、camera_mount_id；还需与相机一致的host_clock_id及camera_capture_id，以及stationary_interval_host_monotonic_ns=[start,end]和camera_buffer_flushed_in_stationary_interval=true。确认项必须为JSON布尔true，身份项为非空字符串。应保留原始ticks、舵机采样时间、主机接收时间、反馈有效性、几何版本和验证证据；布尔值是导出方的声明，不能手工改true代替实测。

新的相机采集会记录主机启动周期标识、流启动和启动后丢弃帧的时间；启动后至少丢弃10组且等待1秒。入库要求：稳定窗口开始≤流启动≤清缓冲完成≤所选帧接收≤稳定窗口结束，两路相机时间戳都晚于最后丢弃帧。旧版前置诊断帧缺少完整时序契约，不得事后补造为标定样本。同一会话保持FK、相机及板安装身份不变。机器人导出接口仍待实现，不以这些声明代替现场校验。

`add-sample`核对身份、稳定窗口、板实物确认、文件哈希和重投影；拒绝重复帧。工具不生成机器人位姿，不负责实时控制。没有真实位姿时应等待接口补齐。

## 抓取坐标转换API

```python
import json
from handeye.api import target_coordinates

calibration = json.load(open("calibration.json", encoding="utf-8"))
# T_base_ee必须由控制程序提供最新实测位姿；这不是一个默认单位矩阵。
result = target_coordinates(calibration, T_base_ee,
                            pixel=(u, v), depth=raw_depth, depth_unit="raw")
# 或 point_cam=[x,y,z] (m)，或 pose_cam=T_cam_object (4×4)。
# T_ee_tcp可显式传入，也可来自calibration配置；未知时保持None。
p_base = result["point_base"]
offset_ee = result["point_ee"]
offset_tcp = result["point_tcp"]
T_ee_cam = result["T_ee_cam"]
```

输入像素或3D点时只能输出位置，无法仅凭一个点推断物体/夹爪姿态。输入完整物体位姿才返回pose_base/pose_ee/pose_tcp；抓取所需T_object_grasp、接近方向、碰撞检查和IK需由后续抓取流程指定。EE/TCP偏移是对应局部坐标系表达的几何向量，不是自动执行的运动指令。

## 误差验收与独立测试点

工具报告闭环A_iY与XB_i的平移残差（mm）、旋转残差（deg），分别列所有样本/最终内点的RMS、P95、最大值，以及PnP重投影误差。剔除索引和理由保留。软件默认5 mm/1°是鲁棒内点筛选阈值，不是抓取合格证。采样入口要求重投影≤1 px，建议目标≤0.5 px。

真实精度必须用留出姿态和独立物理点检验。建议先以留出点位置误差≤5 mm、姿态误差≤1°作为待确认的初始目标；夹取间隙更小时需要更严标准。最终按夹爪尺寸、物体余量和机器人重复定位误差共同确定。

1. 在不反光的桌面贴一个清晰小十字，独立测出它相对已定义Base的xyz；使用多个空间位置，不能只测一个点。
2. 对同一点拍摄10–20帧，保留单像素和邻域有效深度，排除边缘、透明/镜面及混合表面。通过RGB内参和Brown畸变去除计算p_cam，再用X得p_base。
3. 与独立测量值比较ex/ey/ez、欧氏误差；记录多帧标准差和最大偏差。不得用参与拟合的板位姿自身作为唯一真值。
4. 在新的停稳EE姿态下算p_ee和p_tcp。需要用实体指针接近测试点核对时，另列碰撞路径、接近距离及速度并取得运动确认。

误差较大时分别检查：打印缩放/板翘曲；模糊和反光；旋转激励不足；相机/基座/板移动；关节零位/方向与连杆错误；回差/负载挠曲；帧和反馈错配；mm/m混用；RGB与原始深度内参混用；忽略畸变；TCP未测量。训练残差小但独立点误差大，优先检查几何系统误差和外部测量基准。

本轮只记录了相机端示例点，见evidence/test-point-camera-only.json；没有Base实测参考，因此base/ee输出保留null，不能报告抓取精度。

## 验证与来源

以本项目tests中的合成数据验证数学和异常行为，以evidence记录当前相机实采。历史方案仅用于找到既有SDK与对齐设置；本次相机状态已重新实测。
方法参考：[OpenCV手眼标定与PnP](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)、[OpenCV ChArUco](https://docs.opencv.org/4.x/df/d4a/tutorial_charuco_detection.html)、[Orbbec Python SDK](https://github.com/orbbec/pyorbbecsdk)。本实现依据本机OpenCV5.1接口实际测试，未声称外部文档在本轮全部逐页核验。
