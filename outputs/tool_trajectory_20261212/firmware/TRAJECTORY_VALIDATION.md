# 固件通用定时轨迹：离线交付记录

日期：2026-12-12。版本：`2.0.0-rc.9-dev.14`。
主机运行配置：`tool-trajectory-dev14`，能力：`timed_trajectory_v1`。

本任务只修改候选 `firmware/`。没有连接设备、串口、相机，没有刷写、安装、
下载、提交或推送。服务端、应用、实际编码器映射和最终制品冻结由主任务负责。
本记录不代表实机已安装此版本，也不代表已验证机械臂实际同步响应或末端精度。

## 已实现

- `trajectory_begin` / `trajectory_append` 共用原会话序号和租约；轨迹 ID 在板端
  生命周期内递增。完整状态提供 `last_trajectory_id`，切换其他模式后仍可分配新 ID。
- 最多 32 个未来点、每次最多 8 点的滚动队列。批次全部验证通过才入队；点序号
  连续，`t_ms` 是板端起点的绝对相对时间。板端使用 `millis()` 做分段线性插值，
  不等待每个姿态停稳；跨过的点出队，不补发密集的追赶写入。
- `start_ticks` 与新鲜实际位置逐轴相差不超过 2 tick，从实际六轴位置起步。
  首次写入前再次检查六轴漂移，超过 2 tick 以 `trajectory_start_drift` 停止保持。
  不在 t0 瞬间修正双肩；第一段按各轴速度约束逐渐到达互补肩目标。
- 夹爪目标固定为实际初始位置；所有 waypoint 双肩目标和为 4096。逐轴检查
  机械/EEPROM 限位和段平均速度，包含第一段肩部残差修正。
- 保留原有健康反馈、扭矩、供电、900 ms 租约、停止观察和保持语义。断流、
  调度超时、截止时间、目标写失败及运行健康异常中止队列，不自动恢复或回 HOME。
- `duration_ms` 是最大运行时限，最长 120000 ms；final 可以提前封口，空 final
  可封已有未来尾点。末点进入 settling，最多 2500 ms，需要三个各舵机采样时间
  都前进的静止帧、目标寄存器匹配和 8 tick 内位置残差才报告 completed。
- `compact_trajectory` 回包保留完整动态安全字段，由服务端恢复完整状态。
  未使用轨迹或切换其他运动模式时 trajectory 为 null；详细字段见 TRAJECTORY_WIRE.md。

原保存 HOME、`home_feedback`、停止保持和
`disabled-static-home-dev13` 表标识/哈希保持不变。没有运行旧版 `export_candidate.py`；
主任务使用 `tools/freeze_trajectory.py` 生成新制品清单。

## 验证结果

原生测试使用已安装 g++，选项为 C++17、`-Wall -Wextra -Werror -pedantic -O2`。
入口：`python firmware/tests/run_trajectory_tests.py`。

| 测试组 | 通过用例 |
| --- | ---: |
| 定时轨迹：插值、滚动补点、起点/漂移、原子拒绝、序号、限位、速率、超时、故障、取消、实测完成、时钟回绕、协议、线长及模式切换身份 | 26 |
| HOME feedback | 14 |
| Stop precision | 11 |
| Terminal feedback | 15 |
| 原有停止分发优先级 | 4 |
| dev13 旧控制器兼容回归 | 40 |
| dev13 HOME 迁移/保持观察回归 | 5 |
| 历史故障状态及事件回包 | 3 |
| 审查者 review_tests/test_review_controller.cpp 主用例 | 5 |
| 审查者同毫秒采样边界用例，参数 same-millisecond | 1 |

共 124 个用例通过。原有 terminal 测试还通过 151272 组软件属性检查，
不作为物理精度证据。

完整命令/退出码/输出在 `native-build/trajectory-native-results.json`，
对应文本日志 `native-build/trajectory-native.log`。同毫秒附加用例的最终单独运行记录
在 `native-build/review-same-ms-green.log`；后续统一入口也已包含此附加用例。

回包长度检查覆盖 raw=255、十位板端时钟和 session_id 的较大字段情况：
轨迹故障完整回包最大 5366 字节，旧故障与终端反馈回包 5525 字节，均未放宽
原有 5700 字节边界。未选择的中性 terminal 故障诊断可表示为 null；原始
fault_event 保留完整内容。服务端执行者另有独立串口传输模型测试，结果由主任务汇总。

## PlatformIO 构建

使用已有 `D:/arm-rebuild-20261129/.venv/Scripts/python.exe -m platformio`，
PlatformIO 6.2.0、已安装 espressif32 6.10.0 和既有 ArduinoJson。
命令：`-m platformio run -d firmware -e roarm_original`。最终构建成功。

- 日志：`native-build/platformio-build.log`。
- RAM：21880 / 327680 bytes。
- Flash：378969 / 1310720 bytes。
- 镜像：`.pio/build/roarm_original/firmware.bin`，379328 bytes。
- SHA256：`87e4ad22ab540a40b1c1867263ca6ba2681e126ce4c54b8fbea99c49e7b7d467`。

现有平台和工具链在 C 盘，本任务仅使用它们，没有新增安装或迁移。

## 调度源码依据及边界

`src/main.cpp:158` 的 loop 每轮先采集必要反馈并执行 `controller->tick(millis())`，
然后通过 `min(Serial.availableForWrite(), remaining)` 分块发送主机回包
（约 164–165 行）。生产路径不使用阻塞式 `Serial.println` 排空完整回包。
回包约 235 ms 的线缆传输时间不等于一次 235 ms 的调度停顿。

反馈在 `BoardHardware::sample` 顺序读取六只舵机；源码设置每次读事务
12000 us、帧循环 120 ms，控制器拒绝时长超过 140 ms 的反馈。I2C 设置
10 ms 超时。这些是代码中的边界，不能把它们简单相加当成实测最坏时延证明。
目标更新间隔 20 ms 是名义值；运行中超过 200 ms 调度间隔会停止，尚未进行
实板负载下时序测量。建议 waypoint 间隔至少 100 ms、未来点约覆盖 2 秒。

`include/bus_protocol.hpp:18` 的目标包写入地址 41 开始的加速度、位置、
时间零值、speed 寄存器；speed 是舵机自身的位置模式速度参数。
板端按时间更新目标，不构成各轴实际同时到达的保证。

## 验证期间发现并修复的问题

1. 首次严格编译：heartbeat 缩进告警和测试使用弃用 containsKey；修复后通过。
2. 默认 Python 与相机虚拟环境没有 platformio 模块；找到既有控制项目环境后构建成功。
3. 初始无条件输出 idle 轨迹对象使旧故障回包达到 5819 字节；改为 null 后通过。
4. 大 raw/长时钟轨迹故障回包达到 5789 字节；压缩完全未使用的中性 terminal
   捕获诊断，保留所选策略及完整 fault_event，最终 5366 字节。
5. 重复舵机采样时间被误算为多帧末点验收；先复现失败，再要求各轴时间严格前进。
6. 缓冲阶段起点漂移仍能发首个目标；先复现失败，再逐轴核查 2 tick，审查测试
   证明夹爪和臂轴漂移时轨迹目标写入数为零，仅执行原有保持。
7. 同一毫秒采集的旧 goal register 被视为写入后的反馈；审查测试复现后，改为
   采样时间必须严格晚于写入，附加用例通过。

失败复现分别保存在 `native-build/repeated-sample-red.log`、
`wire-size-red.log`、`start-drift-red.log`、`review-controller-red.log`。
所有源码更改后的相关测试和最终板端构建均已通过；没有遗留的固件测试失败。

## 改动路径

新增：TRAJECTORY_PLAN.md、TRAJECTORY_WIRE.md、TRAJECTORY_VALIDATION.md、
include/timed_trajectory.hpp、tests/test_timed_trajectory.cpp、tests/run_trajectory_tests.py。

修改：include/controller.hpp、include/protocol.hpp、native/protocol_cli.cpp。
protocol_cli 增加 `_sim.track_goals`，仅服务于离线生产协议联调。

构建/验证输出位于 firmware/native-build/ 和 firmware/.pio/。
本工作树分支 `task/tcp-01a26545`；按本轮明确要求没有 commit/push，交主任务整合。
