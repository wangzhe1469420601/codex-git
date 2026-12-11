# 固定 TCP 程序子任务交接

2026-12-11；独立 worktree `D:/arms-worktrees/tcp-code-01a26545`，分支 `task/tcp-code-01a26545`，起始提交 `e21018b`。仅修改本目录分配文件，主 agent 按最终回复中的 commit cherry-pick；未 push。

实现与约定：

- `app/tcp_calibration.py` 提供 `evaluate_calibration(record)` 与 `read_calibration(path=None)`，默认路径 `config/tcp_measurements.json`。不创建 controller、driver 或硬件会话。
- `main.py tool-calibration [record.json]`（别名 `tcp-calibration`）报告 missing/incomplete/invalid/complete、missing 路径、来源、SHA256 和变换结果。complete 退出码 0，其他状态 1。
- `tool_info()` 加入 calibration、calibration_summary；GUI 支持离线载入并显示 synthetic 100 mm 与 CAD/实测资料独立。
- `source.kind` 支持 cad、measured、synthetic、recorded、configuration、user_confirmed。模板 HOME=2514 明确来自程序常量 configuration，未知几何与安装变换保持 null。
- 完整记录只计算固定偏移和安装旋转，不替换 synthetic 运动模型，不改变实机 XYZ 门禁。硬件仍需实际测量与轴向验收、同步轨迹能力；本次没有实现实机笛卡尔伺服。
- [接口说明](tcp-calibration.md) 给出明确 P/C/T 坐标系和矩阵方向。程序 `tool_offset_mm` 是工具轴分量，计算为 `transpose(R_PT) * c_P`，不是直接复制腕坐标。

主计划评审保存在 [独立计划](tcp-calibration-plan.md)。主 agent 已明确接受该方案和 offset 公式，并要求加入 recorded/configuration/user_confirmed 来源，已落实。主 agent 负责提供默认 `config/tcp_measurements.json` 和编辑 `config/tool_frame.json`；本子任务只提供空模板，没有把未经确认的 CAD 量写入可执行模型。

验证使用已有解释器 `D:/arm-rebuild-20261129/.venv/Scripts/python.exe`，命令为 `-m pytest tests -q --capture=sys`：

| 阶段 | 结果 |
| --- | --- |
| 未改动全量基线 | 216 passed, 27 subtests passed |
| 首批新增测试先运行 | 预期失败：新模块尚不存在，ModuleNotFoundError: app.tcp_calibration |
| 新模块首批回归 | 21 passed |
| GUI、四状态与完整回归 | 246 passed, 27 subtests passed |
| 来源扩展和默认路径后的最终回归 | 250 passed, 27 subtests passed |

新增共 34 项测试。覆盖不同顺序的非交换旋转、非零平移、工具轴偏移、欧拉奇异姿态、T 独立性、缺失字段、不完整姿态、非数值/溢出、反射/缩放/非正交矩阵、错误坐标变换方向、原 HOME tick、重合点、来源保留、四状态 CLI、默认路径、verified 不开硬件门禁、导入不替换仿真模型、返回报告副本隔离、隐藏 Mock GUI 载入/取消/布局。

具体可手算例子：CAD 两点 `[100,20,30]` 与 `[100,-20,30]`；R_CT 为绕 Z +90°，R_PC 为绕 X +90°，t_PC=`[10,20,30]`。得到 c_P=`[110,-10,30]`，offset_T=`[30,-110,10]`；测试通过原 `ToolFrameModel` 的 Euler 安装方式重组矩阵并核对 T 改变时固定 TCP 不变。

CLI 空模板实跑返回 incomplete 和退出码 1，符合未补全资料的预期；该非零退出不表示工具执行崩溃。全量 GUI 测试使用隐藏 Mock 窗口或禁止设备访问的 factory，没有启动硬件 UI。没有串口、相机、固件、设备参数、HOME 操作；原 drivers/controller/runtime/arm.json/模拟配置及核心 IK 均未修改。既有 +T 张开、按住持续、松开停止测试全数通过。
