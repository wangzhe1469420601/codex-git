// Target entry stays within the existing Arm Studio session and job transport.
export function numericInput(value, label, integer=false) {
  if (String(value).trim()==='') throw new Error(label+'不能为空');
  const number=Number(value);
  if (!Number.isFinite(number)||(integer&&!Number.isInteger(number))) throw new Error(label+'需要'+(integer?'整数':'有效数值'));
  return number;
}

export function connectionErrorText(message) {
  if(message.startsWith('Device protocol mismatch:')) return '主板回包使用 arm-rebuild/1，与当前 servo-console 控制协议不匹配。未发送运动目标；不会自动切换协议、重试或刷写。';
  if(message.startsWith('Device response timed out;')) return '设备请求超时：没有收到匹配的协议回包，当前位置与扭矩未确认。请核对主板协议和连接；程序未自动重试、复位或关闭扭矩。';
  return message;
}

export class AngleControl {
  constructor({command, notify, confirmReset, confirmSave, changed, root=document}) {
    Object.assign(this,{command,notify,confirmReset,confirmSave,changed,root});
    this.unit='ticks'; this.state=null; this.session=null; this.rows=new Map();
    this.node('angle-unit').addEventListener('change',()=>{
      this.unit=this.node('angle-unit').value;
      this.fillActual(); this.render(this.state);
    });
    this.node('angle-fill').addEventListener('click',()=>this.fillActual());
    this.node('angle-move').addEventListener('click',()=>this.run(()=>this.move()));
    this.node('safe-save').addEventListener('click',()=>this.run(()=>this.save()));
    this.node('safe-reset').addEventListener('click',()=>this.run(()=>this.reset()));
  }
  node(id) { return this.root.getElementById(id); }
  async run(fn) {
    try { await fn(); }
    catch(error) {
      if(['Motion cancelled; current position held with torque enabled','Pose cancelled; measured stop verified and torque preserved'].includes(error.message)) this.notify('动作已停止，保持当前位置与扭矩');
      else this.notify(error.message,true);
    }
  }
  row(axis) {
    if(this.rows.has(axis.key)) return this.rows.get(axis.key);
    const row=this.root.createElement('tr');
    const select=this.root.createElement('input');select.type='checkbox';select.setAttribute('aria-label','选择'+axis.label);
    const input=this.root.createElement('input');input.type='number';input.setAttribute('aria-label',axis.label+'目标');
    const actual=this.root.createElement('span'),target=this.root.createElement('span'),range=this.root.createElement('small');
    const name=this.root.createElement('label');name.append(select,this.root.createTextNode(axis.label));
    const identity=this.root.createElement('small');identity.textContent='ID '+axis.servo_ids.join(' / ');
    for(const nodes of [[name,identity],[actual,target],[input,range]]) {
      const cell=this.root.createElement('td');cell.append(...nodes);row.append(cell);
    }
    this.node('angle-rows').append(row);
    const result={row,select,input,actual,target,range};this.rows.set(axis.key,result);return result;
  }
  render(state,busy=false) {
    if(!state) return;
    const changedContext=this.session!==state.session_id||this.state?.mode!==state.mode;
    this.state=state;this.session=state.session_id;
    const panel=state.angle_control||{},enabled=Boolean(state.session_id&&panel.supported&&!panel.fault&&!state.busy&&!busy&&!state.continuous?.active);
    this.node('angle-capability').textContent=state.mode==='hardware'&&state.capabilities_known===false?'尚未完成设备握手，当前固件能力与位置均未确认。请先核对主板协议和连接状态。':panel.reason||(panel.supported?'选择关节并填写目标，可同时发送多个关节。':'正在读取角度控制能力');
    for(const axis of panel.axes||[]) {
      const r=this.row(axis),known=Number.isFinite(axis.actual_ticks);
      r.actual.textContent=known?`${axis.actual_ticks} tick / ${Number(axis.actual_deg).toFixed(3)}°`:'实际位置未知';
      r.target.textContent=Number.isFinite(axis.target_ticks)?`目标 ${axis.target_ticks} tick / ${Number(axis.target_deg).toFixed(3)}°`:'尚无目标';
      r.input.step=this.unit==='ticks'?'1':'any';
      const knownBounds=Number.isFinite(axis.min_ticks)&&Number.isFinite(axis.max_ticks);
      if(this.unit==='ticks'&&knownBounds) {r.input.min=axis.min_ticks;r.input.max=axis.max_ticks;} else {r.input.removeAttribute('min');r.input.removeAttribute('max');}
      r.range.textContent=knownBounds?`${axis.min_ticks}–${axis.max_ticks} tick`:'范围待核验';
      r.input.disabled=r.select.disabled=!enabled;
      if(changedContext)r.select.checked=false;
      if(changedContext||r.input.value==='') r.input.value=known?(this.unit==='ticks'?axis.actual_ticks:String(axis.actual_deg)):'';
    }
    for(const id of ['angle-move','angle-fill','angle-speed','angle-acceleration','angle-unit'])this.node(id).disabled=!enabled;
    const feedback=this.node('angle-servo-rows');
    feedback.replaceChildren();
    for(const motor of panel.servos||[]) {
      const row=this.root.createElement('tr');
      for(const value of [motor.id,motor.actual_ticks,motor.target_ticks,motor.error_ticks,motor.torque_enabled===true?'开启':motor.torque_enabled===false?'关闭':'未知']) {
        const cell=this.root.createElement('td');cell.textContent=value??'—';row.append(cell);
      }
      feedback.append(row);
    }
    this.node('safe-save').disabled=!state.session_id||state.busy||busy||Boolean(panel.fault)||Boolean(state.continuous?.active);
    this.node('safe-reset').disabled=!enabled||!panel.safe_pose;
    const pose=panel.safe_pose;
    this.node('safe-pose-status').textContent=pose?`已保存目标：${['11','12','13','14','15','1'].map(id=>`ID${id} ${(pose.positions||pose)[id]} tick`).join('；')}`:'未配置可用的安全初始姿态；不会自动生成或改写原 HOME。';
    const fault=panel.fault;
    this.node('angle-fault').hidden=!fault;
    this.node('angle-fault').textContent=fault?('动作已锁定：'+(typeof fault==='string'?fault:JSON.stringify(fault))+'；不会自动重试。'):'';
  }
  fillActual() {
    for(const axis of this.state?.angle_control?.axes||[]) {
      const r=this.rows.get(axis.key),value=this.unit==='ticks'?axis.actual_ticks:axis.actual_deg;
      if(r&&Number.isFinite(value)) r.input.value=this.unit==='ticks'?value:String(value);
    }
  }
  async move() {
    const targets={};
    for(const axis of this.state.angle_control.axes) {
      const r=this.rows.get(axis.key);if(!r.select.checked)continue;
      const value=numericInput(r.input.value,axis.label+'目标',this.unit==='ticks');
      if(this.unit==='ticks'&&(value<axis.min_ticks||value>axis.max_ticks))throw new Error(axis.label+'目标超出软限位');
      targets[axis.key]=value;
    }
    if(!Object.keys(targets).length)throw new Error('请先选择至少一个关节');
    const speed_ticks_s=numericInput(this.node('angle-speed').value,'速度',true);
    const acceleration_raw=numericInput(this.node('angle-acceleration').value,'加速度',true);
    this.changed();
    await this.command('angle_move',{session_id:this.session,targets,unit:this.unit,speed_ticks_s,acceleration_raw});
    this.notify('目标动作已结束，请查看实际位置与目标位置');
  }
  async save() {
    const sid=this.session;if(!sid)return;
    if(!await this.confirmSave())return;
    if(this.session!==sid)throw new Error('会话已变化，请重新确认保存');
    await this.command('safe_pose_save',{session_id:sid,confirm_save:true});
    this.notify('当前六舵机姿态已保存；保存不会移动机械臂');
  }
  async reset() {
    const sid=this.session,pose=this.state.angle_control.safe_pose;
    const expected_positions={...(pose.positions||pose)};
    const confirmed=await this.confirmReset(pose);
    if(!confirmed)return;
    if(this.session!==sid)throw new Error('会话已变化，请重新确认复位');
    this.changed();
    await this.command('safe_reset',{session_id:sid,confirm_reset:true,expected_positions,speed_ticks_s:40,acceleration_raw:3,...confirmed});
    this.notify('安全复位已结束，请核对六舵机实际反馈');
  }
}
