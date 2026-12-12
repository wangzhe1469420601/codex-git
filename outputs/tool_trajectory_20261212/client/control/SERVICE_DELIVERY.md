# dev13 统一控制服务

严格匹配 2.0.0-rc.9-dev.13；同一 transport、单一串口 owner、独立心跳及优先 stop。旧 service.home 和旧 home operation 已删除，唯一显式HOME为 home_feedback。

```python
result = service.home_feedback(workspace_clear=True, physical_stop_ready=True,
    expected_home_hash=HOME_HASH, empty_gripper_free_motion=True)
```

现场参数须来自当次授权。HOME在同实例结束已有lease、退出心跳、三帧验停，然后一次home_feedback；独立六原目标不做普通肩4096配对。当前保存HOME肩和4089。原目标±8、三独立新鲜帧及2秒保持由服务核对；每轴原方向最多32、每次最多16、最多2次。不叠加旧HOME静态表，不自动恢复、重试或回起点。

move_axis_feedback仍使用五逻辑轴，40/2，普通肩目标和4096；仅gripper允许empty_gripper_free_motion。maximum_displacement_ticks只约束leader原任务位移，多组runner额外核对所有受影响轴≤96、drive及反馈包络。

原任务参考、主板实际drive、编码器反馈、stop.reference_goal与stop.goal分别保留。STOP需三独立fresh quiet帧及有效停止参考±8，不能仅凭stationary。close失败、stop_verified及port_closed独立记录；新HOME成功不会自动被描述为独立stop已验证。当前和历史HOME身份记录在../home_identities.json，历史身份不能选作当前HOME。

本文件与多组runner均为离线候选，未执行真实硬件动作。
