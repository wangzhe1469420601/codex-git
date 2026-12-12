# 官方条件名义编码器—CAD 映射

日期：2026-12-12。工作树 `D:/arms-worktrees/tcp-01a26545`，分支 `task/tcp-01a26545`。本成果复用现有准确 CAD，提供前三轴的官方条件名义映射；腕只有条件名义正方向，绝对相位未知。独立于 `encoder_mapping.py` 实测映射验证器，不修改其配置、格式或生产门控。

## 使用和输出

纯函数：`official_nominal_mapping.map_actual_ticks(actual_ticks)`。输入 list/tuple，按 ID `[11,12,13,14,15,1]` 排列的六个实际反馈整数，每个在 `[0,4095]`；拒绝 bool、浮点数、字符串、越界值及错误数量。不强制双肩反馈和为4096，不把机械行程检查混入反馈角换算。函数不能认证读数是否真实采集、是否新鲜；调用方需提供 actual feedback，不能拿目标替代。

在工作树根目录执行，JSON 仅写标准输出，不产生文件：

```powershell
& 'D:/arm-rebuild-20261129/.venv/Scripts/python.exe' -B outputs/tool_trajectory_20261212/calibration/official_nominal_mapping.py 2040 2040 2049 2140 2567 2514
```

结果固定标注 `status=nominal_conditional`、`conditions_verified=false`、`hardware_xyz_ready=false`、`measured_mapping_validated=false`。`current_tcp=null`；不计算完整当前 TCP、不提供运动目标或腕零点参数。`joints.wrist` 的 `sign=+1`，`zero_tick/offset_deg/angle_deg` 均为 null。`T.actual_tick` 原样保留 ID1，不重新解释原 T 通道角度、开度或控制定义。ID13 独立保留，配对和仅作为原始读数算术显示，不声称通过配对验收。

## 公式与适用条件

令 `k=360/4096=0.087890625°/tick`。CAD 增量相对保存 STEP：base 绕 +B.Z，肩/肘/腕绕随上游旋转的 +Y，均采用右手规则。

| 轴 | 官方反馈关节角 | CAD 名义增量 | 符号 | 数学零点 tick |
| --- | --- | --- | --- | --- |
| base / 11 | `b=180-k*n11` | `qB=-k*(n11-2048)` | - | 2048 |
| shoulder / 12 | `s=k*n12-180` | `qS=+k*(n12-2048)` | + | 2048 |
| elbow / 14 | `e=k*n14-90` | `qE=e-90=+k*(n14-2048)` | + | 2048 |
| wrist / 15 | 官方 EOAT `h=k*n15` | 改装相位未确定，不输出角度 | +，有条件 | null |

官方 `official-module.h:39-52` 给出反馈公式；`:244-294` 给出底座正角向左、肩正角前倾、肘正角向下；`:524-526` 的腕型 FK 支持保留原舵机方向时腕正角绕 +Y。`official-config.h:188-191` 给出名义初始关节角 `(0,0,90,180)`，不是把肘的90°直接当 CAD 增量。

成立条件是前三轴保留原厂机械装配相位、电气中位和方向，未后来重校零或重新分度；当前保存 CAD 姿态对应官方前三关节角 `(0,0,90)`。已核文件没有完整闭合本机安装/校零历史，所以“名义有来源”不等于“实机已验收”。无需因缺少仪器数据而抹去这个名义模型，也不能把它冒充实测映射制品。

官方上臂参数为竖直236.82 mm、前偏30 mm，腕型前臂215.99 mm（config:74-106）。CAD 对应236.815132922、30.002399267、215.986170645 mm（cad_axes:255-259）。肩零姿态的轴心连线固有前倾约7.220406°已在 CAD 内，不能再加一次编码器零偏。

## 2047 与 2048

官方 config:67 的发目标中位为2047，module:247、268-269 的底座/双肩目标使用它；官方反馈公式却以2048为底座和肩的数学零点，差1 tick（0.087890625°）。本模块明确采用反馈口径。官方肘90°目标是1024+1024=2048。官方肩目标和4094、当前普通控制目标和4096、保存 HOME 反馈和4089含义不同，本模块不调整其中任何值。

## 腕部 +45° 相位歧义

builder:103-106 将保留舵盘绕 +Y 转45°用于孔型配合；这对应512 tick的角量。review:115、161 明确缺少花键齿数/可用分度证据，且四孔对称不能唯一辨别正负45°，也不能判定实物是转动输出轴还是重新安装花键实现。不得把 CAD 孔位几何作为已知电气零点。

仅作为文档条件候选：若原官方 STEP 舵盘姿态确实对应反馈2048、+45°完全由输出轴实际转动获得、没有重装分度或重新校零，则 CAD 腕零点候选为 `2048+512=2560`。现有证据未同时证明这些条件；程序不包含或接受此候选零点，不据此给腕角。

## 保存 HOME 的可计算结果

2026-12-03T16:29:44+08:00 保存的六路 HOME 为 `[2040,2040,2049,2140,2567,2514]`。home_record:5、15 说明它来自用户要求重新记录当前位置，以及八组健康静止反馈；没有独立机械角度证明 HOME 等于 STEP。

函数输出前三轴 CAD 名义增量 `[+0.703125,-0.703125,+8.0859375]°`，腕角 null，T tick2514；双肩反馈和4089原样保留。输入应为实际反馈；此 HOME 示例仅重放已保存数值，不触发回位或宣称当前设备在 HOME。

## 来源与 SHA256

以下为本轮读取的原始文件字节 SHA256，不是实物对齐证明。官方 GitHub 固定提交 `c6ccc5bda2eb92df2f0850d3e63cc42b81557f4f`，仓库 https://github.com/waveshareteam/roarm_m2 。本地副本与固定提交关系引用 provenance 第7行，本轮没有联网重新核对远端。程序输出同一份冻结来源信息，运行时不打开这些路径。

| 来源 | 本地文件、具体行号 | SHA256 |
| --- | --- | --- |
| module | `D:/arms/work/robot_control/official-range-1.0.13/official-module.h`：39–52、244–294、524–526、695–717 | `cf7cdd01326e725aaf40abcf792054a9e38b3af26ae1035fefdd5260c4e9b579` |
| config | `D:/arms/work/robot_control/official-range-1.0.13/official-config.h`：61–106、188–191 | `3ef848297d91d1b1b8f15a164cd5df5e6c248854b6fdcdbf7f82f04c1da4a552` |
| provenance | `D:/arms/work/robot_control/startup-home-review/official-range-task.md`：7 | `b8856341fcf12bb7cb0c0312a708a96a62afaa0b00701a29c26ecfa26f4b83d4` |
| cad_axes | `D:/arms-worktrees/tcp-01a26545/outputs/tcp_calibration_20261211/field/cad-arm-axis-constraints.json`：255–259 | `01b567b327709a28f81acbef0aa6b98bde8b26ed15245741db4f3e31ea1d3a9d` |
| builder | `D:/arms-worktrees/gripper-cad-01a2645c/outputs/gripper_cad_20261211/build_assembly.py`：103–106、163–181 | `927d88c5a8b6ca0e50bd723b963b30a34eb1ceae341ab60a673b42dc112de576` |
| review | `D:/arms-worktrees/gripper-cad-01a2645c/outputs/gripper_cad_20261211/installation-review.md`：115、161 | `ea46c917c69fb76e4391a79b1588feff842cfbf9aec62a8fed7c5b23196cbf6e` |
| home_record | `D:/arms/collaboration/plans/official-home-rerecord-deputy-20261203.md`：5、15 | `b0664c0286537e6d8f45d3dad7c0b10f99bc2a0b251c3075f13bb0d69fd61623` |

## 离线验证与交接

测试命令（`-B` 禁止生成字节码缓存）：

```powershell
& 'D:/arm-rebuild-20261129/.venv/Scripts/python.exe' -B outputs/tool_trajectory_20261212/calibration/test_official_nominal_mapping.py -v
```

覆盖官方弧度反馈方程到 CAD 增量转换、2047/2048口径、保存 HOME、从肩独立值、T独立性、腕未知与TCP不可用、六通道无效值拒绝、CLI成功及失败路径。使用上述指定Python执行，10项测试全部通过（0.408秒，退出码0）；三个文件UTF-8无BOM、LF核查通过，7份源文件SHA256逐一重算匹配。本任务仅新增指定三个文件，不提交Git、不连接设备、不启动其他agent；由主agent整合、提交和同步。
