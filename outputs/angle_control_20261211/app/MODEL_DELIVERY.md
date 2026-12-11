# 角度模型与 MockDriver 交付

范围仅为 app/model.py、app/mock_driver.py、对应两个测试文件及本文档。不修改冻结固件、旧程序、runtime 复制服务；没有硬件或串口访问，也没有安装依赖。

独立精简方案与主方、硬件客户端、复核方通过 coord 互审后实施：固定保存 HOME 作为逻辑主轴编码器角度0，4096tick/360deg，五轴映射到六舵机；软限位只能收窄 profile；HOME与普通肩配对分开。Mock仅作有限时长插值和错误/停止流程模拟，不能证明真实动力学、补偿精度或实机到位。

## 配置与模型 API

`default_config()` 返回独立新字典；`validate_config(config)` 返回校验并规范化的深拷贝，不修改输入；`load_config(path)` 读取失败或非法直接抛出异常，没有静默 fallback；`save_config(path, config)` 先验证，再同目录临时文件、flush/fsync、os.replace 原子替换，返回已验证字典。写失败清理临时文件并保留原文件。

固定 schema 为 `arm-angle-control/1`，配置字典结构：

```json
{
  "schema": "arm-angle-control/1",
  "identity": {
    "firmware": "2.0.0-rc.9-dev.9",
    "home_hash": "636754105121faf1c892be1582907b2a5916fdef77d53ed8b554bb1dbf5cbb5b",
    "ordinary_table_id": "all-axis-self-weight-20261210-v1",
    "ordinary_table_hash": "f017097f8bc50e331c7140f6d992b4b1f2eb324bdbbcb73ce34e4a0214332e05",
    "home_table_id": "home-self-weight-20261210-v2",
    "home_table_hash": "fedc2427c537564b3628e76baeb49c36120a19031cdd014b6226d19bf0a384d1"
  },
  "servo_limits": [[0,4095],[949,3071],[1023,3151],[512,3097],[700,3396],[2047,3150]],
  "axes": {
    "base": {"min_deg": "由default_config生成的数值", "max_deg": "由default_config生成的数值"},
    "shoulder": {"min_deg": "数值", "max_deg": "数值"},
    "elbow": {"min_deg": "数值", "max_deg": "数值"},
    "wrist": {"min_deg": "数值", "max_deg": "数值"},
    "gripper": {"min_deg": "数值", "max_deg": "数值"}
  },
  "motion": {"speed_deg_s": 3.515625, "acceleration_raw": 2},
  "safe_pose": {"type": "board_home", "targets_ticks": [2040,2040,2049,2140,2567,2514], "speed_ticks_s": 40, "acceleration_raw": 2}
}
```

上例 axes 的中文字符串仅解释字段，请始终用 `default_config()` 生成真实数值配置，不手写这些字符串。端口由 `connect(port=...)` 传入，非校准模型字段。

导出常量 `AXES`、`AXIS_INDEX`、`SERVO_IDS`、`HOME_TICKS`、`PROFILE_LIMITS`、`TICKS_PER_DEGREE`。逻辑 base/shoulder/elbow/wrist/gripper 分别对应 ID11、12+13、14、15、1。角度是编码器位移角，不是 DH 真实关节角；夹爪也不是 mm。

`angle_to_tick(config, axis, angle)` 在 round 前先校验有限数值、角软限位及 profile 交集，避免微小越界被 round 吞掉。`tick_to_angle(config, axis, tick)` 供真实反馈换算，验证编码范围但不以收窄的软角度范围掩盖越界反馈。`validate_pose(config, angles)` 必须传完整五轴角字典，返回六tick list，普通肩从轴始终为4096-主轴。所有数值拒 bool/NaN/Inf；raw tick 和 acceleration 必须整数。

`speed_to_ticks(config, speed_deg_s)` 先检查换算后的范围1..200再 round；默认40tick/s等于3.515625deg/s。`validate_acceleration(raw)` 接受1..20整数，不假造degree/s²换算。`validate_safe_pose(config, safe)` 校验独立复位定义：board_home必须exact原六tick、40/2，不能冒充可变速度；custom必须原六轴限位、角软限位、双肩和4096，速度仅允许1..40 tick/s，可低于板端HOME。原板端HOME主/从2040/2049总和4089不更改，普通零角pose的双肩2040/2056总和4096。

## MockDriver 与硬件 Driver 共用接口

```python
MockDriver(config=None, *, motion_duration_s=0.2, initial_positions=None)
connect(port=None, workspace_clear=False, physical_stop_ready=False) -> dict
snapshot() -> dict
prepare_motion() -> int
signal_stop() -> None
move_axis(axis, target_tick, speed_ticks_s, acceleration_raw, *, token=None, cancelled=None) -> dict
move_pose(targets_ticks, speed_ticks_s, acceleration_raw, *, token=None, cancelled=None) -> dict
reset(safe_pose_config, confirmed=False, *, token=None, cancelled=None) -> dict
stop() -> dict
disconnect() -> dict
inject_error(kind) -> None
```

Mock默认未连接，内部位置为原HOME，但创建、connect或snapshot都不写HOME或运动记录。`connect`不需要真实物理flags，因为它不打开硬件；真实Driver自行强制现场确认。现有板端固件接回12V后仍可能按既有电源周期规则自动HOME，新程序不改变该板端行为。

snapshot含mode/mock、connected、positions[6]、targets[6]、stationary、moving（是否内部模拟运动）、torque_on/torques（保持True）、fault(dict|null)、error(string|null)、feedback_valid、stop_verified、interrupted、reason、reached、state及身份/限位等。positions和targets是深拷贝。motion_log只记录本地目标/速度/rawacc及stop核验结果，不记录端口令牌/密钥/会话数据。

move同步等待，内部短周期释放锁，另一线程可调用stop。prepare_motion捕获epoch；signal_stop同步递增epoch并唤醒/取消活动运动。move在真正append motion_log前、loop和finish检查token与cancelled；取消返回interrupted状态、不抛故障、不清停止、不自动回位。旧queued令牌不能在STOP之后复活；新用户动作可以捕获新的令牌。rootcontroller独占排队/stop_pending和单次STOP。

注入timeout/disconnect/servo_error/arrival_timeout/stale作用于下一次move，抛 `MockError`（RuntimeError，带code/status）并锁存，不自动恢复、重试或清除；后续新目标被fault_latched拒绝。传输断开/timeout/stale后stop不能证明物理停止，返回stop_verified false/stationary false且保留最后已知目标，不伪造新hold寄存器；servo_error/arrival_timeout在可读Mock链路上可确认停止但保留fault。disconnect不自动发送HOME或stop；若正运动则锁存disconnect且不宣称停止已验证。

## 验证

运行命令：

```powershell
& D:/arm-rebuild-20261129/.venv/Scripts/python.exe -m pytest tests/test_model.py tests/test_mock_driver.py -q
```

最新结果：42 passed。自定义复位速度原来沿用普通200上限，客户端互审指出与低速复位要求不符；先新增41tick/s必须拒绝的测试，复现未拒绝失败后，将仅custom safe reset收窄为1..40，普通move仍1..200，修复后全部通过。覆盖角度精确边界和round前越界、profile/follower交集、非法类型和有限值、速度/rawacc、独立HOME/custom pose、配置identity/原子保存与替换失败、中途STOP/扭矩保持、旧queued令牌/取消callback，以及五类锁存错误和传输已断的stop_unverified。全部为离线软件验证，无物理精度结论。
