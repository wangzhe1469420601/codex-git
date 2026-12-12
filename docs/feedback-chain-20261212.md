# 腕部编码器与 CAD 反馈链验证（2026-12-12）

本轮结论：实际记录中的腕部读数已接入用户选定的 45° 名义映射并完成坐标计算验证；完整实时反馈链未通过，物理安装零位及方向未独立实测确认。

## 腕角对应关系

采用现有冻结配置 `config/robot_cad.wrist45.json`，保持 Base=B_shoulder_height、EE=G_body、固定 TCP，不修改来源 CAD 模型。

```text
q_base_deg     = -(tick11 - 2048) * 360 / 4096
q_shoulder_deg = +(tick12 - 2048) * 360 / 4096
q_elbow_deg    = +(tick14 - 2048) * 360 / 4096
q_wrist_deg    = +(tick15 - 2048) * 360 / 4096 - 45
               = (tick15 - 2560) * 360 / 4096
```

这里的角度均为相对保存 STEP 姿态的几何角增量，接口内部转成 rad；平移使用 m。2560 是所选名义映射的参考值，不是本轮测出的电气零点。45°只在编码器转腕角时减一次，不在 CAD 或 TCP 上重复补偿。ID13 保留原始肩从动反馈，不与 ID12 平均；ID1 保留 tick，不推测开度。

## 真实记录复算

控制方原始文件：`D:/arms/worktrees/dev14-precision-20261212/outputs/motion_precision_acceptance_20261212/reports/stage-a-safety-final-readonly.json`，记录时间 **2026-12-12 16:12:22 +08:00**。本轮复制允许字段至 `evidence/feedback-chain-20261212/recorded-safety-extract.json`，记录原路径和 SHA256，没有复制会话凭据，也未修改原记录。

三帧均含 ID `[11,12,13,14,15,1]`，反馈 `[2047,2049,2041,2171,2568,2512]`，逐轴 valid、feedback_valid 及严格解析均通过。逐轴采样时刻持续前进，六轴读数峰峰值均为0。该记录没有主机逐请求起止时间，不能据此认证当前墙钟新鲜度或完整状态；它也不等于六轴同一瞬间采样。

| 关节 | 实测 tick | 名义 CAD 角度 deg |
|---|---:|---:|
| Base | 2047 | +0.087890625 |
| Shoulder 主轴 | 2049 | +0.087890625 |
| Elbow | 2171 | +10.810546875 |
| Wrist | 2568 | +0.703125 |

腕部电气角 `(2568-2048)*360/4096=45.703125°`，减45得到0.703125°；加45会得到90.703125°，不符合当前选定映射。

这批记录的名义 EE 原点 Base 坐标为 `[0.242457161925,-0.000408080818,0.195932609392] m`；名义 TCP 为 `[0.346722584093,-0.000248139538,0.164106544649] m`。这是历史实际 ticks 驱动的 CAD 计算值，不是本轮新鲜实机定位结果或外部测量。

## 本轮实机只读结果

协调消息567请求窗口，568由控制负责人明确释放且确认无刷机/运动，569通知开始。随后复用其只读工具 `D:/arms/outputs/tool_trajectory_20261212/tools/read_power_return.py`：

- 只发送一次 `hello`，立即 `ProtocolError`，程序退出码1。
- `read_completed=false`，`observations=[]`，`serial_closed=true`。
- 没有发送 status/safety 或 fault_event，没有恢复、运动、HOME、刷机或相机访问。
- 原工具隐藏了 transport 异常细节，本轮未保存新原始回包，因此不将历史 `terminal_reply_too_large` 冒称为本轮新测确定代码。
- 具体的 `terminal_reply_too_large` 和 event1 来自上述16:12原证据及控制方16:09补查；当前故障原因、完整状态和扭矩仍未知。

新证据 `evidence/feedback-chain-20261212/live-readonly.json` 保存本轮时间和失败结果。消息570已通知控制方串口关闭；没有重试或自行修复控制固件。

## 代码和验证

新增 `handeye.feedback_audit.audit_recording(recording)`，只读离线输入，使用每轴 **position** 字段，显式验证 ID 顺序、有效位、严格解析标记和采样时间推进；使用现有 `pose_from_ticks`、SE(3) 和 Base/EE/TCP 接口。`strict_decode=passed` 是来源记录的声明，本审计没有重新解析原始串口字节。缺路、无效、顺序错误、非整数 ticks 或陈旧时间戳拒绝。协议错误与成功 safety 计算分开记录，不提升物理通过标志。

直接复算命令（输出路径须不存在）：

```powershell
Set-Location 'D:/codex/机械臂/eye_to_hand_20261211'
& 'D:/orbbec-gemini2/.venv/Scripts/python.exe' -B -m handeye.feedback_audit `
  evidence/feedback-chain-20261212/recorded-safety-extract.json `
  --output evidence/feedback-chain-20261212/audit-repeat.json
```

已有 `python -B -m handeye robot-state --actual-ticks 2047 2049 2041 2171 2568 2512 --point-base .3 .1 .2` 同样可离线计算，但只传数字不证明反馈来源；本审计保留来源和时间证据。

全套 **120 tests通过，0失败**。新增4个测试方法覆盖实际position与goal区别、名义角、禁止虚假物理通过、陈旧单轴、缺轴/乱序/无效位/非整数tick/解析失败、无有效帧。3帧×3非零点×2坐标系，共18次点往返：

| 项目 | 最大误差 |
|---|---:|
| Base→EE/TCP→Base 点往返 | 2.2887833992611187e-16 m |
| EE逆变换乘积与单位阵 | 3.3306690738754696e-16 |
| 旋转正交性 | 3.3306690738754696e-16 |
| T_base_ee @ T_ee_tcp 与 T_base_tcp | 0 |

这些是浮点计算一致性，不是物理定位精度。原116项测试继续覆盖CAD交叉核对、单位、开度不改变固定TCP等。记录审计器退出0表示离线审计完成，不代表现场通过；应读取 `live_feedback_chain_verified=false`。子agent只读复核，未连接设备或改文件。

## 剩余实机依赖

1. 控制负责人解决完整回包失败并辨明event1，按授权完成需要的故障处理；新的只读状态应完整包含固件身份、有效反馈、时间、fault、lease、扭矩和静止状态。
2. 用户所选45°已用于计算。独立确认实际腕角零位及正方向，需要已知机械参考姿态/角度测量与同步tick对应；若需要小幅运动，应先给出范围和速度并确认。静止2568读数本身不能排除相位或方向误差。
3. 核对其余关节映射条件与物理FK。全部物理验证标志保持false；完整反馈链与机械精度都未通过前，不启动手眼采样或求解T_base_cam。

仓库 `D:/codex/机械臂/eye_to_hand_20261211`，分支 `projects/eye-to-hand-calibration`，远端 `https://github.com/wangzhe1469420601/codex-git`。本轮只新增审计代码、测试、报告和独立证据；保留原模型配置及采样数据。提交号和远端核对见聊天最终交付及协作交接。
