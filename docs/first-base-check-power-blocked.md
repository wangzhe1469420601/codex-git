# 首次底座验证：动力电压检查未通过，未下发运动

时间：2026-12-11 21:45（Asia/Shanghai）。用户已同意上一轮提出的单次底座动作与现场准备条件，本次依此运行已验证的一次性入口。该授权仅对应既定动作，不扩大到回零、故障恢复或自动重试。

实际结果：执行命令退出码1，错误Fresh healthy stationary feedback required。失败发生于open返回反馈后的检查、begin之前。请求日志仅hello和status，motion_attempts=0，无begin、move_axis、end、recover或home。串口已关闭，heartbeat线程未启动。

板上固件仍为2.0.0-rc.9-dev.10。hello报告48mV，随后status报告44mV，即0.044V；状态waiting_power，原因为waiting_stable_power，powered=false。六只舵机samples全部valid=false，feedback_valid=false。positions全0与torques全false属于当前无有效反馈状态，不可据此认定机械臂实际位于零位或精确断言各舵机扭矩状态。stop_verified=false表示本次未建立运动租约、未执行停止验收，不表示曾下发运动或停止失败。

两次反馈之间target_writes、hold_writes、startup_attempts变化全部为0。本次没有追加查询、自动重连、重试运动或复位。与20:10实测12.096V/ready相比，动力状态发生变化；仅凭软件不能判定是电源适配器、开关、接头、供电线路还是电压检测问题。

后续需用户检查电源指示和机械臂端供电连接，并确认现场支撑情况。重新接通动力可能涉及固件启动行为，应先核对而不是直接发回零或恢复指令。恢复供电后仍须重新读状态与起点；不能将过时起点2039tick当作当前事实。动作在检查前中止，未计为有效手眼样本。

验证：解析执行证据，断言请求恰好hello/status、motion_attempts=0、port_closed=true、三个写计数delta均0、六路反馈全部无效。摘要见evidence/first-base-check-execution-01-summary.json，完整脱敏记录见同目录first-base-check-execution-01.json。
