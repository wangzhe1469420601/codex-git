# 本地 Git 版本管理

用户于2026-11-28要求版本信息使用Git管理。仓库根目录为D:/arms，主分支main。当前源代码、测试、配置、版本说明和发布校验摘要由Git记录。

## 当前版本

源码标签为 arm-studio/v1.0.11、servo-console/v0.3.11。Arm Studio 1.0.11 已安装，0.3.11 主板固件为离线候选。实际主板 0.3.10 上次接电时肘部剩余 20 tick 报无进展，12V 最近确认接通。候选继续一次下发六个保存目标，保留 ±8 tick 最终精度。当短程轴剩余 9–24 tick 且长程轴仍取得可量化进展时，允许有界观察。详见 releases/hardware-plan-group-progress-1.0.11.md、发布清单及 work/robot_control/startup-group-progress-1.0.11/verification.md。实机验收待办。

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
