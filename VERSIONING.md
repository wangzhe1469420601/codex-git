# 本地 Git 版本管理

用户于2026-11-28要求版本信息使用Git管理。仓库根目录为D:/arms，主分支main。当前源代码、测试、配置、版本说明和发布校验摘要由Git记录。

## 当前版本

源码标签为 arm-studio/v1.0.12、servo-console/v0.3.12。

Arm Studio 1.0.12 已本地安装，servo-console 0.3.12 为离线候选，实际主板仍 0.3.11。新版在停止清理前保留首次健康异常检查项和完整样本，停止后刷新与明确手动接管仍可查看原值。真实 0.3.11 中断的具体原因尚未知，本候选的实机回位待验收。保存绝对目标为 IDs11/12/13/14/15/1 = 2044/2009/2087/2080/2562/2522 tick，原记录 SHA256 保留。四组有限速度起点已验证回到同一组绝对目标，最终精度为 ±8 tick。

短时限手动请求采用无损定序反馈，所有字段解包后执行原有验证。仅 0.3.12 的 T530 回执期限为 400 ms，心跳 300 ms、板端看门狗 500 ms。100 ms 处理余量的串口模型、故障后手动接管与真实网页验收已通过。21 个 C++ 程序共 23 次运行、231 项电脑端回归、12 项原生协议联调、6 项快照与时限测试、15 项部署工具及 4 项部署联调通过。安装备份、五份文件保留与两个桌面入口已核验。

交付证据见 work/robot_control/startup-health-snapshot-1.0.12/verification.md，实机计划见 releases/hardware-plan-health-snapshot-1.0.12.md。视觉任务继续排队。

## 首次基线标签与发布记录

- `arm-studio/v1.0.6`：电脑端1.0.6源码、测试和构建配方；该EXE已安装并通过仿真启动核验。
- `servo-console/v0.3.6`：大范围控制固件0.3.6源码及编译清单；创建标签时为已验证候选，尚未刷入主板。
- `releases/2026-11-28.json`：各组件版本、制品SHA256、验证结果以及真实部署状态。
- `CHANGELOG.md`：用户可读的行为变化及已知限制。

这是现有状态的首个Git基线。原目录中的0.3.3～0.3.5固件来源与相关升级脚本保留在基线里，以支持当前升级链的来源核对；其存在不代表补造了历史提交。标签标记代码快照，是否部署以发布记录及实际验收为准。

## 后续修改

每次开始先用git status核对改动及协作资源。按完整且可验证的变更提交；版本变化同时更新代码版本号、CHANGELOG及releases记录，验证后创建新的附注标签。已交付标签不移动、不覆盖。硬件刷写后的部署状态用新提交记录，不修改旧标签。

常用只读命令：

```powershell
git -C D:\arms status --short
git -C D:\arms log --oneline --decorate -n 10
git -C D:\arms tag --list
git -C D:\arms show arm-studio/v1.0.6
git -C D:\arms show servo-console/v0.3.6
```

版本一致性检查：运行 `releases/check_version.py`，核对代码版本、固件源文件与联合验证脚本的哈希、附注标签及发布记录；本机存在 EXE 或固件镜像时也核对其哈希。检查不访问设备。

运行数据、会话令牌、.env、设备私有闪存备份、迁入聊天、缓存和EXE/固件二进制不纳入提交。原文件仍在本机保留；Git只保存对应源码及制品哈希。每次提交前检查暂存区，不使用未经检查的全目录提交。

## 构建与验证入口

电脑端源码：outputs/robot_control/Arm-Studio-1.0。固件：outputs/firmware/servo-console-0.3.9/firmware。电脑端构建配方在releases/ArmStudio.spec；主聊天联合测试源代码在releases/validation/startup-home-1.0.9。构建输出放入被忽略的work目录，避免覆盖正式安装程序。

本机使用Python D:/orbbec-gemini2/.venv/Scripts/python.exe；ESP32构建解释器D:/arms/references/calibration_project/work/firmware-venv/Scripts/python.exe。所需环境和私有升级备份不随Git复制。新环境应按项目依赖安装；缺少设备专属备份时，升级工具应拒绝执行。Git版本回退只改变代码，不刷写设备，也不恢复机械臂姿态。

仓库建立在本机。远程地址和发布流程需另行确定。
