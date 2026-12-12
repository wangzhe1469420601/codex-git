# dev14 真实主板 USB 升级记录

2026-12-12，Asia/Shanghai。用户已确认断开12V并允许接电后的HOME；按本批授权执行一次升级。用户确认CAD准确，固定TCP和几何尺寸继续使用既有CAD。

## 已完成的实机步骤

使用 `D:/arms/releases/firmware_upgrade/upgrade.ps1` 的 Plan 和 Run，发布清单为本目录上两级的 `reports/upgrade-release.json`。现有 Arm Studio 在执行前为断开、无控制者、无活动运动或任务；没有退出其他程序或抢占串口。

| 检查项 | 真实结果 |
| --- | --- |
| 升级前固件 | 2.0.0-rc.9-dev.12 |
| 升级前供电 | 40mV，waiting_power，无租约 |
| 应用镜像 | 379328字节，SHA256 `87e4ad22ab540a40b1c1867263ca6ba2681e126ce4c54b8fbea99c49e7b7d467` |
| 写入 | 一次，14个块全部完成 |
| 完整读回 | 380928字节，含填充区，逐字节一致 |
| 区外检查 | 通过，应用区前后数据未改变 |
| USB启动 | 2.0.0-rc.9-dev.14，waiting_power，40mV |
| 通用接口 | 主板实际报告 timed_trajectory_v1 |
| 原HOME | IDs11/12/13/14/15/1 = 2040/2040/2049/2140/2567/2514，原哈希一致 |
| USB阶段舵机动作 | 主机舵机写指令0；新启动目标写入0、保持写入0、启动HOME次数0 |
| 最终控制状态 | fault_active=false、lease=false，串口已关闭 |
| 用时 | 101.833秒 |

本记录没有宣称屏幕内容经过人眼确认，也没有宣称接电HOME或工具运动已通过。USB-only下没有有效舵机角度，不能使用零占位反馈计算“当前实机TCP坐标”。

## 下一步

接回12V后发生已授权的启动HOME，保存目标不变，40tick/s、加速度raw2。接电后读取健康状态、实际到位误差及故障事件，再继续编码器到CAD对应及工具控制验收。不重复请求HOME授权；出现新故障不自动恢复或重试。

CAD继续确定固定TCP和机械几何。舵机电气角与CAD关节角之间的正负号、零位关系单独核查官方控制定义、安装基准和既有记录；不把保存HOME读数直接声明为CAD零位。

## 文件

`deployment-report.json` 是最终脱敏报告；`attempts/0001.json` 保留唯一尝试记录；`app-only-plan.json` 是部署计划。私有备份只保留在本机升级运行目录，不进入本交付或Git。

原始运行目录：`D:/arms/work/robot_control/firmware-upgrades/2.0.0-rc.9-dev.14-20261212-150714-8b03ff`。
