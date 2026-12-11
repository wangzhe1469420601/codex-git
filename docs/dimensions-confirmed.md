# 标定板尺寸确认与机器人连接阻塞

2026-12-11，用户确认当前标定板尺寸正确。依据本聊天给出的规格，config/board.json记录physical_dimensions_confirmed=true：7×5格、方格25 mm、marker18 mm、图案175×125 mm。确认来源为用户，不把相机尺度交叉检查当成尺量。板已安装与相机/基座保持固定的确认继续有效；rigid_mount_confirmed仍未依据动态滑动检查置true。

19:48读取当前运行的Arm Studio 1.0.16-angle只读/api/status，发现hardware模式、COM3、connected=false、state=disconnected，报错Device response timed out; no retry, reset or torque release。firmware、feedback_age_ms、position_mm、pitch_deg均为空；geometry_verified与xyz_available均为false。这是应用缓存状态，不是一次新鲜串口查询，不能由此推断具体供电状态或故障原因。

当前实际运行程序已不是前次审计的angle_control GUI，而是outputs/robot_control/Arm-Studio-1.0/app.py。已经从实际源码确认GET /api/status读取本地状态，不打开设备或发送控制命令。初次按server.py/controller.py搜索报路径不存在，随后依据文件列表找到实际app.py/backend/control.py，没有使用不存在文件作为证据。

本轮未取新相机帧，未打开串口，未连接、恢复、复位或运动。没有新增有效手眼样本，也没有把尺寸确认扩展为运动授权。下一步先核实12V供电和控制器通信，再取得实测关节反馈、核验FK，最后按用户原要求确认具体运动范围和速度。

状态证据：evidence/robot-status-after-dimensions.json。只保存明确的状态字段，未保存会话令牌或控制租约。
