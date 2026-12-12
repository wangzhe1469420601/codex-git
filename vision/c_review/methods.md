# C组 | 眼在手外求解器对照与合成验证

2026-12-12。离线诊断，禁止据此签发实机外参。真实数据指标见同批回放报告，以下数值仅为合成对照。

## 坐标与输入

列向量，左乘，米。B 为 T_base_ee，C 为 T_cam_board，X 为 T_base_cam，Y 为 T_ee_board。固定相机与刚性末端板满足 B Y = X C。每个停稳姿态仅取一组中间帧及其反馈，留出不参与拟合、初始化或调参。

- OpenCV calibrateHandEye 输入 inv(B)、C，直接返回 X；将 inv(B) X C 的平移取均值、旋转均值用 SVD 投影到 SO(3) 得 Y。至少两次非平行轴旋转，姿态数不能代替轴和角度分布。
- OpenCV calibrateRobotWorldHandEye 的 A X' = Z B' 中令 A=B、B'=C，返回顺序为 Y、X；不再对 B 取逆。至少三姿态；同轴运动仍无法充分约束。Shah 分离旋转和平移，Li 联合线性求解。
- JOINT 以 Park 初值同时调整 X、Y 共 12 参数，用 OpenCV projectPoints 和原始畸变将 inv(X) B Y 预测的板角点投到彩色图；NumPy 阻尼最小二乘，每角点同权，不更改内参、FK 或深度。该实现是局部优化，可能吸收模型偏差，异常角点需先按预设标准检查。此处未用深度参与拟合。
- 位移为 B Y 与 X C 两个板原点之差，角度为相对旋转角；rms_px 是机器人链预测与检测角点的二维欧氏 RMS，不是每帧独立 PnP 自拟合。loo_max_mm/deg 是逐一删去拟合姿态、重算 X 后与全拟合 X 的最大平移/旋转变化；同时检查成功次数，失败不能按零计。三者均不是外部量具测得的基座精度。

## 合成试验

Python 环境为项目已有 OpenCV 5.1.0 与 NumPy。test_methods.py 设非平凡 X、Y 和 24 个平面角点，已验证六种闭式方法无噪声双矩阵误差在 1e-8 数值容差内；将仅留出图像整体平移 (6,8) px，七法留出 RMS 均为 10 px、拟合 RMS 小于 1e-5 px。另对一个 PnP 输入加 2 mm 偏移，JOINT 在无噪声像点下恢复留出重投影。

噪声对照 noisy_trial：固定随机种子 43，先 15 拟合、后 5 留出，旋转向量每分量分别均匀分布在 ±0.06 或 ±0.48 rad，平移分布不变，图像每轴独立高斯噪声标准差 0.25 px，再 solvePnP。机器人位姿无误差；合成姿态不是实际可达姿态。各列依次为留出平均闭环 mm / 留出重投影 RMS px / 删一最大 X 平移变化 mm。

|方法|小转角|大转角|适用性|
|---|---:|---:|---|
|Tsai-Lenz|拒绝|0.934 / 0.838 / 1.996|5.1.0 需至少两对双方 2sin(θ/2) 在 [0.3,1.7]，约 17.25° 至 116.42°；历史最大 12.86° 不够|
|Park-Martin|1.318 / 1.522 / 52.030|0.944 / 0.849 / 1.974|旋转对数分离求解，弱轴会放大平移误差；既有基线|
|Horaud|1.318 / 1.523 / 52.028|0.944 / 0.847 / 1.980|四元数分离解，适合交叉核对，不能消除弱轴|
|Daniilidis|2.747 / 3.149 / 80.051|1.175 / 1.205 / 2.498|双四元数联合解，平移和旋转噪声耦合，需检查有限值与稳定性|
|Shah|1.124 / 1.418 / 25.482|0.605 / 0.425 / 1.374|双变换交叉核对，旋转噪声传到平移|
|Li|26.947 / 7.608 / 17.078|4.894 / 1.280 / 2.288|本次尺度和噪声下偏差大，保留为对照|
|JOINT|1.026 / 0.346 / 0.499|0.532 / 0.345 / 0.093|像点充分、机器人位姿可信时作为精化候选，依赖初值|

一次受控对照仅说明弱转角下局部闭环可能掩盖外参不稳定。下轮先在拟合集内部比较删一稳定性、分区偏差和收敛率，冻结 Park 基线、Shah 交叉检查与 JOINT 精化选择，再一次性评估 5 个新留出与独立基座检查点；看过留出后若改模型需另留新集。未核验刚性与机器人映射、无实测检查点时，不发布任何一种解。

## 复现与来源

在本目录执行：

```powershell
D:/orbbec-gemini2/.venv/Scripts/python.exe -m unittest test_methods -v
D:/orbbec-gemini2/.venv/Scripts/python.exe -c "from test_methods import noisy_trial; print(noisy_trial(.06)); print(noisy_trial(.48))"
```

核对本机 cv2.calibrateHandEye 和 cv2.calibrateRobotWorldHandEye 接口文档，以及 [OpenCV 5.1.0 实现](https://github.com/opencv/opencv/blob/5.1.0/modules/calib/src/calibration_handeye.cpp) 中的角度过滤和失败分支。[OpenCV 官方标定文档](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html) 列出各方法论文与方向约定。JOINT 为本项目离线对照实现，不是 OpenCV 额外闭式求解器。
