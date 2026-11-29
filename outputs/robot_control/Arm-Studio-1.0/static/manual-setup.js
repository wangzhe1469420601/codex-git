const $ = id => document.getElementById(id);
const names = {base:'底盘', shoulder:'肩部', elbow:'肘部', wrist:'腕部', gripper:'夹爪'};
const convention = 'roarm-existing-gripper-a-factory-v1';
const degree = value => Number.isFinite(value) ? value.toFixed(3) + '°' : '未知';
const modeName = mode => mode === 'hardware' ? '实机' : '仿真';

export function displayAngle(axis) {
  // Display the same factory definition even with an older backend's raw angle.
  if (axis?.key === 'gripper' && Number.isInteger(axis.ticks)) return (axis.ticks - 1024) * 360 / 4096;
  return axis?.angle_deg;
}

export class ManualSetup {
  constructor({getControl, isBusy, revision, command, notify, invalidate, changed}) {
    Object.assign(this, {getControl, isBusy, revision, command, notify, invalidate, changed});
    this.prompt = null;
    this.uncertain = false;
    $('range-enable').onclick = () => this.open('range');
    $('initial-save').onclick = () => this.open('save');
    $('range-disable').onclick = () => this.run('manual_range_disable', {});
    $('setup-confirm').onclick = () => this.confirm();
    $('setup-cancel').onclick = () => this.close();
    $('setup-dialog').addEventListener('cancel', event => { event.preventDefault(); this.close(); });
    for (const id of ['range-reviewed','range-workspace-clear','range-stop-ready','accept-actual']) {
      $(id).addEventListener('change', () => this.renderPrompt());
    }
    window.addEventListener('blur', () => this.cancelPrompt());
    window.addEventListener('pagehide', () => this.cancelPrompt());
    document.addEventListener('visibilitychange', () => { if (document.hidden) this.cancelPrompt(); });
  }

  get busy() { return Boolean(this.prompt); }
  active(control = this.getControl()) {
    return control?.manual_range?.enabled === true || control?.manual_range?.firmware_enabled === true;
  }
  blocksMotion(control = this.getControl()) {
    const range = control?.manual_range;
    return this.uncertain || (this.active(control) && (range.enabled !== true || range.requires_confirmation === true));
  }
  idle(control = this.getControl()) {
    return Boolean(control?.session_id) && !this.isBusy() && !this.uncertain &&
      control.state === 'ready' && !control.control_issue && control.torque_enabled === true && control.torque_verified === true;
  }
  canDisable(control = this.getControl()) {
    return Boolean(control?.session_id) && !this.isBusy() && !this.uncertain;
  }
  hasLimits(control) {
    return Object.keys(names).every(axis => {
      const range = control.manual_range?.limits_deg?.[axis];
      return Array.isArray(range) && range.length === 2 && range.every(Number.isFinite) && range[0] <= range[1];
    });
  }
  matchesTarget(control) {
    return ['shoulder','elbow'].every(key => {
      const value = displayAngle(control.axes?.find(axis => axis.key === key));
      return Number.isFinite(value) && Math.abs(value - 90) <= 4 * 360 / 4096 + 1e-9;
    });
  }
  context() {
    const c = this.getControl();
    return {session:c?.session_id, mode:c?.mode, revision:this.revision()};
  }
  contextValid(context) {
    const current = this.context();
    return context.session === current.session && context.mode === current.mode && context.revision === current.revision;
  }
  open(kind) {
    const c = this.getControl();
    if (!this.idle(c) || this.prompt || (kind === 'range' && (!c.manual_range?.supported || !this.hasLimits(c)))) return;
    if (kind === 'save' && !Object.hasOwn(c, 'initial_position')) return;
    this.prompt = {kind, ...this.context()};
    for (const id of ['range-reviewed','range-workspace-clear','range-stop-ready','accept-actual']) $(id).checked = false;
    $('setup-error').textContent = '';
    $('setup-dialog').showModal();
    this.changed();
  }
  close() {
    this.prompt = null;
    $('setup-dialog').close();
    this.changed();
  }
  cancelPrompt() {
    if (!this.prompt) return;
    this.close();
    this.notify('确认已取消；请核对当前状态后重新打开。');
  }
  refreshed() {
    if (!this.isBusy() && !this.getControl()?.busy) this.uncertain = false;
    this.changed();
  }
  renderPrompt() {
    if (!this.prompt) return;
    const c = this.getControl(), range = this.prompt.kind === 'range', matched = this.matchesTarget(c);
    const pose = JSON.stringify((c.axes || []).map(axis => [axis.key, axis.ticks, axis.angle_deg]));
    const limits = JSON.stringify(c.manual_range?.limits_deg);
    if (this.prompt.pose !== undefined && (this.prompt.pose !== pose || this.prompt.limits !== limits)) {
      for (const id of ['range-reviewed','range-workspace-clear','range-stop-ready','accept-actual']) $(id).checked = false;
      $('setup-error').textContent = '当前姿态或有效范围已变化，请重新核对并确认。';
    }
    this.prompt.pose = pose;
    this.prompt.limits = limits;
    $('setup-title').textContent = range ? '启用大范围手动控制' : '保存当前电脑端参考姿态';
    $('setup-description').textContent = range
      ? '以下为当前设备的有效范围。启用后按住移动、松开停止。'+(['roarm-servo-console-0.3.7','roarm-servo-console-0.3.8','roarm-servo-console-0.3.9','roarm-servo-console-0.3.10','roarm-servo-console-0.3.11','roarm-servo-console-0.3.12','roarm-servo-console-0.3.13'].includes(c.firmware)?'整机位置在启用前和退出或结束控制时检查；中途保持扭矩，并显示其他关节的偏差。':'')
      : `保存${modeName(c.mode)}实际姿态，仅作初始位置记录。肩部、肘部目标均为 90°；保存不会移动、校零或修改角度定义，也不会更新板端上电目标。`;
    $('setup-value-heading').textContent = range ? '大范围有效限位' : '目标与偏差';
    $('setup-values').replaceChildren();
    for (const [key, name] of Object.entries(names)) {
      const angle = displayAngle(c.axes?.find(axis => axis.key === key));
      const limits = c.manual_range?.limits_deg?.[key];
      const detail = range ? (limits ? limits.map(degree).join(' ～ ') : '尚未读取')
        : ['shoulder','elbow'].includes(key) ? `90°；偏差 ${degree(angle - 90)}` : '保存实际角度';
      const tr = document.createElement('tr');
      for (const text of [name, degree(angle), detail]) { const td = document.createElement('td'); td.textContent = text; tr.append(td); }
      $('setup-values').append(tr);
    }
    $('range-reviewed-row').hidden = !range;
    $('range-physical-checks').hidden = !range || c.mode !== 'hardware';
    $('accept-actual-row').hidden = range || matched;
    if (matched) $('accept-actual').checked = false;
    $('setup-note').textContent = range
      ? (c.manual_range?.observed_limits ? '肩肘范围包含本机静止实测端点，带动力行程待实机验收；已与设备限位取交集。双肩保持当前配对关系，共同端点（ID12/13，tick）：'+(c.manual_range.shoulder_pair_endpoints||[]).map(p=>p.join('/')).join(' ～ ')+'。启用和退出都不移动。' : '范围已结合设备限位；肩部从动关系可能使 90° 不可达。范围不代表已验证实际空间，启用和退出都不移动。')
      : matched ? '肩肘均在目标容差内。保存时会重新读取并检查稳定性。' : '未到 90°。可继续手动调整，或明确接受当前实际姿态；不会把实际角度标成 90°。';
    const confirmed = range ? $('range-reviewed').checked && (c.mode !== 'hardware' || ($('range-workspace-clear').checked && $('range-stop-ready').checked))
      : matched || $('accept-actual').checked;
    $('setup-confirm').disabled = !confirmed || !this.idle(c) || !this.contextValid(this.prompt);
    $('setup-confirm').textContent = range ? '启用大范围' : '确认保存当前位置';
  }
  async confirm() {
    const p = this.prompt;
    if (!p || $('setup-confirm').disabled || !this.idle() || !this.contextValid(p)) return;
    const range = p.kind === 'range', c = this.getControl();
    const payload = range ? {confirm_range:true, ...(c.mode === 'hardware' ? {workspace_clear:true, stop_ready:true} : {})}
      : {confirm_save:true, ...($('accept-actual').checked ? {accept_actual:true} : {})};
    this.close();
    await this.run(range ? 'manual_range_enable' : 'initial_save', payload, p);
  }
  async run(action, payload, context = this.context()) {
    if (!(action === 'manual_range_disable' ? this.canDisable() : this.idle()) || !this.contextValid(context) || this.prompt) return;
    try {
      await this.command(action, {session_id:context.session, ...payload});
      if (action !== 'initial_save') this.invalidate('手动范围已改变，请在退出大范围后重新检查路径。');
      this.notify(({manual_range_enable:'已启用大范围手动控制；按住移动，松开停止。', manual_range_disable:'已退出大范围；保持当前位置。', initial_save:'电脑端参考姿态已保存；未更新板端上电目标，机械臂未因保存而移动。'})[action]);
    } catch (error) {
      if (error.uncertain) this.uncertain = true;
      this.notify(error.message || String(error), true);
    } finally { this.changed(); }
  }
  render(c, busy) {
    const range = c.manual_range, active = this.active(c), available = range?.supported === true;
    const scope = `${c.mode}:${c.session_id || ''}`;
    if (this.scope !== scope) { this.scope = scope; this.uncertain = false; }
    if (this.prompt && (!this.contextValid(this.prompt) || busy)) this.close();
    $('range-badge').textContent = this.uncertain ? '待核对' : range?.enabled ? '已启用' : active ? '待重新确认' : '未启用';
    $('range-badge').className = 'badge ' + (active || this.uncertain ? 'amber' : 'blue');
    $('range-status').textContent = this.uncertain ? '操作结果未确认，请读取一次位置与扭矩，再重新操作。'
      : !range ? '当前程序未提供大范围控制信息，请升级配套程序。'
      : !available ? (c.capabilities_known===false?'尚未读取固件能力，请先开始控制或做一次只读检查。':'当前固件不支持大范围手动控制，需配套支持大范围的控制固件。')
      : !this.hasLimits(c) ? '有效范围尚未完整读取，暂不能启用。'
      : range.requires_confirmation && active ? '设备范围许可尚未在本次会话确认，请重新查看并确认范围。'
      : c.narrow_motion_available === false && !active ? '当前位置超出原小范围，请明确启用大范围后再调节；不会重设起点。'
      : active ? (['roarm-servo-console-0.3.7','roarm-servo-console-0.3.8','roarm-servo-console-0.3.9','roarm-servo-console-0.3.10','roarm-servo-console-0.3.11','roarm-servo-console-0.3.12','roarm-servo-console-0.3.13'].includes(c.firmware)?'手动操作中：保持扭矩；松开停止当前动作，退出或结束控制后核对整机位置。':'五个关节按有效范围调节；退出后继续保持当前姿态。')
      : '核对五个关节的有效范围后，可启用大范围长按调节。';
    const blocked = busy || this.busy || this.uncertain;
    $('range-enable').hidden = range?.enabled === true && !range.requires_confirmation;
    $('range-enable').disabled = blocked || !this.idle(c) || !available || !this.hasLimits(c);
    $('range-disable').hidden = !active;
    $('range-disable').disabled = blocked || !this.canDisable(c);
    $('joint-range').textContent = active
      ? '大范围手动模式：各关节有效范围见下方。路径执行功能暂停；松开、停止或退出均不自动回到起点。'
      : '当前为小范围：保留原保持起点 ±2.8125°（±32 tick）；停止不会重设起点。超出旧范围时需明确启用大范围。';
    for (const key of Object.keys(names)) {
      const limits = range?.limits_deg?.[key];
      $('range-' + key).textContent = Array.isArray(limits) && limits.length === 2 && limits.every(Number.isFinite)
        ? `${active ? '当前范围' : '大范围'} ${limits.map(degree).join(' ～ ')}` : '大范围尚未确认';
    }
    $('initial-save').disabled = blocked || !this.idle(c) || !Object.hasOwn(c, 'initial_position');
    $('initial-current').textContent = ['shoulder','elbow'].map(key => {
      const angle = displayAngle(c.axes?.find(axis => axis.key === key));
      return `${names[key]} ${degree(angle)}（距 90° ${degree(angle - 90)}）`;
    }).join('\n');
    const saved = c.initial_position;
    let savedText = `${modeName(c.mode)}初始位置：尚未保存`;
    if (saved) {
      if (saved.mode !== c.mode || saved.angle_convention !== convention) savedText = '初始位置记录与当前模式或角度定义不匹配，未采用。';
      else {
        const date = new Date(saved.saved_at);
        const time = Number.isFinite(date.getTime()) ? date.toLocaleString('zh-CN', {hour12:false}) : '时间未知';
        savedText = `${modeName(saved.mode)}初始位置 · ${time}\n` + Object.entries(names).map(([key,name]) => `${name} ${degree(saved.angles?.[key])}`).join('；') +
          (saved.target_matched ? '\n肩肘已达到目标容差。' : '\n已按实际姿态保存；肩肘未同时达到 90°。');
      }
    }
    if (c.initial_position_message) savedText += '\n' + c.initial_position_message;
    if (!Object.hasOwn(c, 'initial_position')) savedText = '当前程序未提供初始位置保存功能，请升级配套程序。';
    $('initial-saved').textContent = savedText;
    const boot=c.startup_home, node=$('startup-home-status');
    if(node){
      let text=boot?.message || '尚未读取主板上电回位配置。';
      if(boot?.profile){
        text+='\n板端目标 tick：'+boot.profile.ids.map((id,i)=>`ID ${id} = ${boot.profile.positions[i]}`).join('；');
        if(boot.residuals)text+='\n实测减保存目标（tick） '+boot.profile.ids.map((id,i)=>`ID ${id} = ${boot.residuals[i]}`).join('，');
        const phases={waiting_power:'等待有效供电',checking_pose:'检查起始姿态',verifying_hold_target:'核对保持目标',settling_hold:'确认保持稳定',moving_to_saved_pose:'正在回到保存姿态',complete:'回位已核验',stopped:'本次回位已停止',fault:'回位故障，未重试',emergency_released:'已明确释放扭矩'};
        text+='\n本次来源：'+(boot.trigger==='requested'?'用户明确请求回保存姿态':'上电自动回位');
        if(boot.previous_diagnostic)text+='\n已保留较早故障：'+boot.previous_diagnostic.reason+'（'+boot.previous_diagnostic.trigger+'），不代表该次动作完成。';
        text+='\n最近读取状态：'+(phases[boot.phase]||boot.phase)+'。实际状态以新反馈为准。';
      }
      node.textContent=text;
    }
    this.renderPrompt();
  }
}
