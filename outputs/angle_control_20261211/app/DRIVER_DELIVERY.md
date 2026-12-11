# 角度控制真实驱动

执行者 `board_compensation_client_20261210`（内部子 agent），任务 `angle-driver-20261211`。仅改 `app/drivers.py`、`tests/test_hardware_driver.py` 与本说明。开发及验证全部使用FakeService和假端口，无真实串口扫描、打开、复位或运动，未修改旧GUI或runtime。

精简独立方案已通过coord390/391/397/402提交主方和复核方，403互审同意；model/Mock方399/406/408确认配置和取消语义。复用冻结UnifiedControlService所有协议、扭矩、到位及HOME逻辑，驱动层负责配置身份、连接生命周期及控制器取消与真实发送边界衔接。

## 接口与配置

```python
driver = HardwareDriver(config)
driver.connect(port=selected_port, workspace_clear=True, physical_stop_ready=True)
driver.snapshot()  # local status copy only
token = driver.prepare_motion()  # optional at controller submission time
driver.move_axis("base", 1907, 40, 2, token=token, cancelled=cancelled_callback)
driver.move_pose([1907, 2040, 2056, 2140, 2567, 2514], 20, 1,
                 cancelled=cancelled_callback)
driver.reset(config["safe_pose"], confirmed=True, cancelled=cancelled_callback)
driver.signal_stop()  # synchronous, no serial I/O
driver.stop()  # priority thread, not motion worker queue
driver.disconnect()
```

`config` 使用model.validate_config返回的标准dict：identity包含固件、原HOME hash及普通/HOME两表身份；servo_limits、五轴axes角度软限位、motion、safe_pose.type等命名与Mock一致。connect没有串口默认硬编码：传port时核对唯一匹配；未传时必须恰有一个CP210x（VID10C4/PIDEA60），否则拒绝。构造、snapshot和prepare_motion不枚举串口。实际元信息枚举及serial导入延迟到明确connect。

connect需要两项现场确认，先创建一个service，open后核对config固件、保存原HOME、hash及两套表身份，确认后才begin。connect只接管/保持当前位置，不发目标或HOME。不设置主机offset，不自动recover/retry。

`snapshot`直接取冻结service的本地深副本，不发status/heartbeat交易。保留ids/home/positions/limits/samples/board_compensation/target_writes等原始字段，补connected、targets、motion_active、stop_verified、interrupted和error；fault仍为主板dict/null，driver_error保留异常code。独立心跳的service.failure/cleanup_error也在本地snapshot显示error/fault_active并使stop_verified=false，不需要一次move来暴露错误。断开时feedback_valid和stop_verified为false，不把旧反馈冒充当前验证。

普通移动速度为1..200tick/s，加速度为1..20寄存器值；所有原目标先过配置servo/角度软限位。pose双肩必须和4096。只传原tick目标及速度/加速度，API没有主机offset参数。主板实际驱动向量、规则和原目标到位结果由冻结service返回，驱动同时保留service原result和snapshot字段。

## 复位与连接生命周期

reset必须confirmed=True，并经过同一model.validate_safe_pose。board_home只接受原六HOME、40tick/s（约3.52°/s）和加速度2；调用原service.home，在同transport内结束lease/退出心跳、绑定HOME独立表并按原HOME±8、3新鲜帧、2秒保持和实际goal寄存器验收。HOME主从肩4089不替换为普通4096。custom调用原move_pose，速度只允许1..40tick/s（上限约3.52°/s，model统一验证）、使用普通肩配对，不写板端原点；普通移动仍可1..200。

HOME成功后driver仍connected，manual lease为false；下次明确用户move在原service内begin，再发该目标，不另开串口，也不在HOME后自动取得新lease。成功或故障均不自动回位。

disconnect先同步取消旧动作并尝试一次stop，再等本driver正在运行的operation完成（最多5秒）后close原service。operation未退出时抛motion_shutdown_timeout，不关闭仍被使用的对象。service.close出错且冻结service明确_opened=false时返回port_closed=true/stop_verified=false/cleanup_error(code,type,reason)，并保留原failure供记录；若仍打开则原异常上抛且snapshot.connected=true，不假称释放。停止反馈失败仍尝试close，但不会宣称已停。

## 停止与异常

stop不等待driver operation锁。signal_stop先增加driver epoch，再设置冻结service._interrupt线程Event，不争service的I/O相关锁；stop优先线程随后调用原service.stop，其中才按冻结逻辑更新service停止代次和发送停止指令。因此长axis/pose/HOME可由独立优先线程打断。

root控制器可传`cancelled`回调读取自己的提交epoch，并可用prepare_motion捕获token。旧token在driver入口拒绝；动作期间不清除回调或重置停止意图。驱动只在service实例上包一层_dispatch guard：在service原_control_state锁内、原预检完成后、真实发送前再次核对token/callback，取消时返回None，让原service走cancelled_before_dispatch路径。冻结文件和其余协议未改。目标已在有界串口交易中发出时，由原service优先停止路径终止，不声称可撤销已发字节。

取消正常返回interrupted=true，不锁存设备故障。真实service异常保持原对象、code和status原样上抛，驱动锁住后续目标；由root控制器记录并作一次stop。驱动不在运动异常里重复停、恢复或重试。stop用独立锁缓存本次动作的一次底层尝试及结果/原异常，控制器自动停止、断开前停止和driver.disconnect共用同一次尝试；失败也不自动重试，新的明确用户动作调用service前才重置缓存。

## 注入和验证

```python
HardwareDriver(config,
    service_factory=lambda port, *, expected_home_table_id, expected_home_table_hash: fake_service,
    port_provider=lambda: fake_metadata)
```

工厂返回尚未open、实现冻结公开service接口的对象；metadata元素有device、vid和pid。带_dispatch/_control_state的假service还可验证实际发送边界guard。

先新增测试并实际失败：缺少app.drivers模块。实现后初18项、扩展25项通过；最终 **30项通过（0.07秒）**。覆盖constructor/snapshot零交易、现场确认/CP210x、两表身份不符在begin前拒绝、原tick/参数透传、软限位和速度范围、HOME后同实例重begin、custom/boardHOME区分、原异常不改写/不恢复重试、活动move被独立stop打断、lease重取期间取消、旧token/发送前callback取消、关闭与停止失败事实。

测试命令：`python -B -m pytest tests/test_hardware_driver.py -q`。最终结果：`30 passed in 0.07s`。

只读比对冻结文件仍与已验证manual dev9来源逐字节相同：runtime/control/service.py SHA256 `5efd13a7518cdd59ab108855b3435f62d9503e60a282c62d506658c542519562`；protocol.py `4b140ca4ccfbbc80a204904c6faae09f7b8a906b5d23b92da1a7dc730e4a8a73`；transport.py `822b8fa3ad6158377e0f9c24e32e49025be5bd0e7574619821d02dbe4a62e676`。AST解析通过。真实硬件验收及新GUI集成由主方负责，现有板端上电HOME行为未改变。

新增集成失败复现记录：本地snapshot漏掉无move期间的独立心跳fault，以及端口实际已关但close抛旧fault仍被当作连接失败，两项先失败后修；跨层controller.stop→disconnect重复底层stop/失败重试三项先失败后修；冻结service正在持dispatch锁等待回执时同步signal_stop未在0.25秒内返回，一项先失败后修。最终30项均通过，未重跑原43项或接触硬件。
