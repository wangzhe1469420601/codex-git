# 1.0.14 / 0.3.14 离线修复与安装验收

执行者 resume_coord_20261128，任务 envelope-recovery-20261129-fix，协调者 hold_coord_20261128。2026-11-29 完成。电脑 1.0.14 已实际安装，主板仍是 0.3.13。本轮没有打开真实串口、查询设备、刷写、复位、切换扭矩、运动或启动相机。

## 根因和改动

旧 .13 在起点 [2050,2027,2065,2095,2568,2515] 下只允许肩部目标 [2059,2033]。实际肩部到 [2063,2028]，越过起点 ±32 tick；全机反馈 [2050,2063,2028,2103,2568,2515] 虽健康静止且在绝对限位内，仍被 observed_envelope_exceeded 锁定，T542 白名单不接受，范围开关又要求 ready。reproduce_0313.cpp / baseline.log 在真实 .13 C++ 中重现，预期失败退出码 3。

.14 将该故障加入明确接管白名单，三轮新鲜、健康、全扭矩、静止及绝对限位检查后，一次写当前位置保持目标，并核验目标和真实静止。失败不重写，保留原点、startup 首故障、原保存目标；manual_fault 记录原故障和六轴原点/目标/反馈。紧凑回执缓存已验证的历史证据，不扩大短时限报文。

正常网页和 CLI 的开始控制统一确认本次全范围许可。固件 .14 连续运动入口没有许可就拒绝，不能回退到 32 tick；每次按住一次完整合法方向端点，松手或看门狗最多一次当前位置保持。结束后重新开始仍使用相同流程。旧板的截图故障显示升级提示，不误称可恢复。历史受限路径 API 保持隔离。

T546 仍需单独确认六轴目标和路径；电脑在本次动作内撤销范围许可，仅成功到位后恢复许可；停止、故障或取消释放会话，不自动重启。双肩配对、绝对关节/EEPROM边界、速度、加速度、PID、死区及 ±8 tick 自动回位精度未调整。末端晃动和 .13 精确到位残差仍待后续。

## 真实执行的验证

| 验证 | 结果和证据 |
| --- | --- |
| 原生固件 | 26 个 C++ 程序、28 次运行全通过。cpp-frozen.log 及 outputs/firmware/servo-console-0.3.14/evidence/frozen/report.json |
| 新故障回归 | 精确现场恢复一次保持、原点/诊断不变、无许可拒绝、双肩超32tick、结束重开；十种异常零写入拒绝、目标读回失败一次写入不重试。test_envelope_recovery.cpp |
| 后端 | 235项全部通过，含CLI一次开始确认、历史版本和仿真兼容；最终证据backend-passed.log。之前backend-frozen.log的1次HTTP失败保留 |
| 真实 C++ / 生产客户端和服务 | 33 项：原有13、范围2、T546四项、快照/115200baud时限6、新现场恢复8；全部禁用 serial.Serial。native-frozen.log |
| 停止/竞争/断链 | T540回执后取消、丢失回执、两个begin竞争、断链500ms看门狗一次保持和明确重入；主聊天另验证T542和T540已接受后与真实stop竞争均不留控制会话、许可或重试 |
| 部署工具 | 16 项全部通过，实际 .13 部署证据链、镜像篡改拒绝、区外不变、写失败不重试。deploy-frozen.log |
| 部署状态联调 | 4 项真实 C++ USB状态测试，新manual_entry_policy及空manual_fault、低压确认、零写入、原目标哈希检查。native-deploy.log；OLED外围状态单独stub，不声称实机显示检查 |
| 真实 Chrome 页面 | .14截图故障恢复5项、旧.13拒绝/提示2项、上电停止及T546流程7项、首健康故障保留7项、仿真五轴5项。网页均运行隔离端口和内存总线，屏蔽正式8766。相应web日志和releases/validation/envelope-recovery-1.0.14截图/JSON |
| 编译 | ESP32成功，RAM36692/327680、Flash356385/1310720。platformio.log |
| 打包 | PyInstaller成功，独立端口启动、静态资源哈希一致、五轴超过64tick后停止、实际记录保存和重启读取六组验收通过（含实际EXE未授权POST返回403且无控制状态变化）。package-final.log / release-acceptance.json |
| 安装 | 旧程序无设备/相机会话，先切离线仿真避免退出打开串口，再正常退出安装。installed.json；5份data/profiles文件完整保留，原初定SHA256一致；shortcuts.json核验通用入口与1.0.14入口。旧1.0.13完整安装保留于installed-before-1.0.14；首次1.0.14保留于installed-before-final-1.0.14，最终安装证据installed.json |

网页截图 envelope-fault.png / envelope-product-integration.png / old-envelope-fault.png 已保留，恢复后的五轴方向、范围说明和可达停止按钮已目视核对；无第二步范围开关。主聊天独立报告为 work/robot_control/startup-home-review/envelope-review.md，消息157/158/160/164通过原生、服务和取消竞争检查，待最终制品审查。

## 失败和修正记录

- 基线 g++ 的 PowerShell -I 参数解析失败，改为 Python subprocess 参数数组后完成真实旧版失败复现。
- 初轮234后端有8错误、1失败：新门槛误套历史仿真入口，以及旧版本白名单断言；修正 .14/正常新入口的能力判定并保留历史路径兼容后全通过。
- 初轮两个C++旧断言未申请新许可。运输故障测试改为明确授予全范围并使用真实EEPROM收窄限位；没有改动产品边界。新的现场导入测试曾调用私有fault方法，改为导入真实锁存状态；最终26程序通过。
- 新联调曾未在直接协议停止后推进有限速度仿真的静止反馈，立即结束被servos_not_stationary拒绝；测试先取得真实静止再结束，没有删掉保护。另一个复制测试漏confirm_range，补明确确认。
- 网页首轮在诊断任务完成前点被禁用的begin，等待DOM实际可用后通过。保留web-envelope.log原失败。
- 部署复制测试先用了错误旧镜像文件名，随后仍期待 .13 的限位变更标记；按本版绝对边界未变的实际语义修正。所有失败日志保留，最后deploy-frozen.log为16项通过。
- 最终235项曾在旧HTTP缺token用例发生WinError10053，单独9项同样复现。拒绝分支在未消费请求体时关闭连接，Windows可reset而隐藏403；加最大1MB/1s有界读取，仍鉴权先于dispatch、不解析未授权内容。短/8KB/stop请求全部403，控制状态不变，9项定向及完整235项通过。主聊天消息172审查接受，最终EXE已重新构建/验收/安装；原backend-frozen.log和http-investigation.log失败不覆盖。
- 安装发现通用快捷方式实际不存在，已创建并核验；旧1.0.13版本快捷方式备份后改为1.0.14。

## 固定制品和实机边界

固件 outputs/firmware/servo-console-0.3.14/artifacts/roarm-servo-console-0.3.14.bin：356752字节，SHA256 d0410ab2266e4a42a976e6b7e003c3494472ade13ea3c98cfce8326212bb4955。

已安装EXE：outputs/robot_control/Arm-Studio-1.0/dist/ArmStudio/ArmStudio.exe，SHA256 4d7ac8cb9742827f8af46d0d6be1e4e424aa76616729b2d99511a4f1c5db6cf8。

原两份初定文件SHA256均为40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f，IDs11/12/13/14/15/1=2044/2009/2087/2080/2562/2522，时间北京时间2026-11-28 20:04:30。没有重新采样覆盖。

默认离线部署计划已生成，deployed=false。具体实机计划 releases/hardware-plan-envelope-recovery-1.0.14.md。Git标签只冻结源码，不能代替 .14 写板或实机运动验收。本次仅完成离线实现、安装和版本交付，不把旧实机失败或整机未完成验收标done。
