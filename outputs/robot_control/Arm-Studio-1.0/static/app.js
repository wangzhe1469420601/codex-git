import {Scene} from './scene.js';
import {HoldControl} from './hold-control.js';
import {ManualSetup, displayAngle} from './manual-setup.js';
import {AngleControl, connectionErrorText} from './angle-control.js';
const $=id=>document.getElementById(id);
const axisNames={base:'底盘',shoulder:'肩部',elbow:'肘部',wrist:'腕部',gripper:'夹爪'};
const axisIds={base:[11],shoulder:[12,13],elbow:[14],wrist:[15],gripper:[1]};
const app={token:'',status:null,points:[],selected:-1,plan:null,frozen:null,pixels:[],sample:null,cameraKind:'color',lastMessage:'',cameraObservation:null,closing:false,pendingControl:0,jogCapability:null};
const scene=new Scene($('scene'),point=>{if(app.points.length>=160)return;const last=app.points.at(-1);if(last&&Math.hypot(...point.map((v,i)=>v-last[i]))<6)return;app.points.push(point);app.selected=app.points.length-1;invalidate();renderPath();},selectPoint);
function log(text){const li=document.createElement('li'),t=document.createElement('time');t.textContent=new Date().toLocaleTimeString('zh-CN',{hour12:false});li.append(t,document.createTextNode(text));$('activity-log').prepend(li);while($('activity-log').children.length>30)$('activity-log').lastChild.remove();}
let toastTimer;function notify(text,error=false){$('toast').textContent=text;$('toast').className='toast'+(error?' error':'');$('toast').hidden=false;clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('toast').hidden=true,error?9000:4200);log(text);}
function errorText(error){const message=error.message||String(error);const issue=app.status?.control?.control_issue;if(issue&&message.includes(issue.code))return issue.title+'。'+issue.detail;return connectionErrorText(message);}
function safe(fn){return async()=>{try{await fn();}catch(e){notify(errorText(e),true);}};}
async function read(path,signal){const response=await fetch(path,{cache:'no-store',signal});const value=await response.json();if(!response.ok||!value.ok)throw new Error(value.error||'请求失败');return value.result;}
async function post(path,payload){
  const bounded=path==='/api/control'&&['manual_range_enable','manual_range_disable','initial_save'].includes(payload.action);
  const abort=bounded?new AbortController():null,timer=bounded?setTimeout(()=>abort.abort(),6000):null;
  let rejected=false;
  try{
    const response=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json','X-Arm-Token':app.token},body:JSON.stringify(payload),signal:abort?.signal});
    const value=await response.json();
    if(!response.ok||!value.ok){rejected=true;throw new Error(value.error||'操作失败');}
    let result=value.result;
    if(result?.job_id){for(;;){await new Promise(r=>setTimeout(r,160));const job=await read('/api/jobs/'+result.job_id,abort?.signal);if(job.state==='failed'){rejected=true;await refreshState(abort?.signal);throw new Error(job.error);}if(job.state==='completed'){result=job.result;break;}}}
    if(path!=='/api/shutdown')await refreshState(abort?.signal);return result;
  }catch(error){
    if(bounded&&!rejected){
      const uncertain=new Error('操作响应未确认；请读取一次位置与扭矩后核对结果，本次不会自动重试。');uncertain.uncertain=true;throw uncertain;
    }
    throw error;
  }finally{if(timer)clearTimeout(timer);}
}
const control=async(action,payload={})=>{
  if((hold.busy||app.pendingControl)&&!['stop','end'].includes(action))throw new Error('请先停止当前动作并等待反馈');
  if(setup.active()&&['plan','execute'].includes(action))throw new Error('请先退出大范围手动控制，再使用路径功能');
  app.pendingControl++;renderState();
  try{return await post('/api/control',{action,...payload});}
  finally{app.pendingControl--;renderState();}
};
// Lease requests bypass generic jobs and status refresh; stopping must never queue behind start.
async function leaseRequest(action,payload,keepalive=false){
  const abort=new AbortController(),timer=setTimeout(()=>abort.abort(),800);
  try{
    const response=await fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/json','X-Arm-Token':app.token},body:JSON.stringify({action,...payload}),keepalive,signal:abort.signal});
    const value=await response.json();
    if(!response.ok||!value.ok||value.result?.accepted===false||value.result?.job_id)throw new Error('Continuous control request rejected');
    return value.result;
  }finally{clearTimeout(timer);}
}
const camera=(action,payload={})=>post('/api/camera',{action,...payload});
const session=()=>app.status?.control?.session_id;
function finite(value,name){const n=Number(value);if(!Number.isFinite(n))throw new Error(name+'需要有效数值');return n;}
function invalidate(message='路径已修改，请重新检查整条路径。'){app.plan=null;$('execute').disabled=true;$('plan-result').textContent=message;$('plan-result').className='plan-result';app.cameraObservation=null;}
function selectPoint(i){app.selected=i;const p=app.points[i];if(p)['target-x','target-y','target-z'].forEach((id,n)=>$(id).value=p[n].toFixed(1));renderPath();}
function renderPath(){scene.points=app.points;scene.selected=app.selected;scene.render();$('path-count').textContent=`${app.points.length} 个路径点`;$('route-table').replaceChildren();app.points.forEach((p,i)=>{const tr=document.createElement('tr');if(i===app.selected)tr.classList.add('selected');[String(i+1),...p.map(v=>v.toFixed(1))].forEach(v=>{const td=document.createElement('td');td.textContent=v;tr.append(td);});const td=document.createElement('td'),b=document.createElement('button');b.textContent='×';b.title='删除这个点';b.addEventListener('click',e=>{e.stopPropagation();app.points.splice(i,1);app.selected=Math.min(app.selected,app.points.length-1);invalidate();renderPath();});td.append(b);tr.append(td);tr.addEventListener('click',()=>selectPoint(i));$('route-table').append(tr);});$('route-empty').hidden=app.points.length>0;$('update-point').disabled=app.selected<0;}
for(const key of Object.keys(axisNames)){const row=document.createElement('div');row.className='joint'+(key==='gripper'?' gripper-joint':'');row.innerHTML=`<div class="joint-top"><strong>${axisNames[key]}</strong><span>ID ${axisIds[key].join(' / ')}</span></div><div class="joint-controls"><button class="jog-button" data-axis="${key}" data-sign="-1" aria-label="${axisNames[key]}负向持续控制">${key==='gripper'?'张开':'−'}</button><div><div class="joint-angle" id="angle-${key}">—</div><div class="joint-ticks" id="ticks-${key}">等待状态</div></div><button class="jog-button" data-axis="${key}" data-sign="1" aria-label="${axisNames[key]}正向持续控制">${key==='gripper'?'闭合':'＋'}</button></div><p class="joint-effective-range" id="range-${key}">大范围尚未确认</p>`;$('joints').append(row);}
const continuousMode=()=>app.status?.control.continuous_supported===true;
const hold=new HoldControl({
  buttons:document.querySelectorAll('.jog-button'),enabled:continuousMode,
  canStart:()=>continuousMode()&&app.status?.control.motion_ready&&!setup.busy&&!setup.blocksMotion()&&!app.pendingControl&&!app.status.jobs.some(j=>j.group==='control')&&app.status.control,
  request:leaseRequest,changed:()=>renderState(),
  invalidate:()=>invalidate('关节控制已开始，请重新检查路径。'),
  settled:()=>refreshState().catch(()=>{}),
});
const setup=new ManualSetup({
  getControl:()=>app.status?.control,
  isBusy:()=>hold.busy||app.pendingControl>0||Boolean(app.status?.control.busy)||Boolean(app.status?.control.continuous?.active)||Boolean(app.status?.control.continuous?.stopping)||app.status?.jobs.some(j=>j.group==='control'),
  revision:()=>hold.revision, command:control, notify, invalidate, changed:()=>renderState(),
});
const anglePanel=new AngleControl({command:control,notify,
  changed:()=>invalidate('关节目标已改变，请重新检查路径。'),
  confirmSave:async()=>window.confirm('将当前六舵机实际姿态保存为安全初始姿态？这会更新电脑端配置，但不移动机械臂、不修改主板原 HOME。'),
  confirmReset:async pose=>{
    const positions=pose.positions||pose;
    const targets=Object.entries(positions).filter(([id])=>['11','12','13','14','15','1'].includes(id)).map(([id,tick])=>`ID ${id}：${tick} tick`).join('；');
    return confirmHardware('确认低速安全复位',targets+'。本次使用 40 tick/s、加速度 raw 3。',false,false,false,'移动到已保存的安全初始姿态；可随时点击顶部停止。不会重设双肩零点，异常后不重试。');
  },
});
function renderContinuous(c,busy){
  const supported=c.continuous_supported===true;
  const continuous=continuousMode(),state=c.continuous||{},p=hold.press;
  $('speed').disabled=busy;
  $('joint-mode-caption').textContent='按住移动，松开停止';
  $('joint-instructions').textContent=continuous?'按住方向按钮，或聚焦后按住空格 / Enter；松开、移出按钮或切走页面会请求停止。':(c.capabilities_known===false?'尚未识别固件能力；请开始控制或做一次只读检查。':'当前固件不支持持续控制，请更新配套固件。');
  for(const button of hold.buttons){
    const pressed=p?.button===button&&p.phase!=='stopping';
    button.disabled=pressed?false:!supported||!c.motion_ready||busy||setup.blocksMotion(c);
    button.classList.toggle('held',pressed);button.setAttribute('aria-pressed',String(pressed));
    button.setAttribute('aria-describedby','joint-instructions continuous-state');
    button.setAttribute('aria-label',axisNames[button.dataset.axis]+(button.dataset.axis==='gripper'?(button.dataset.sign==='1'?'闭合':'张开'):(button.dataset.sign==='1'?'正向':'负向'))+'按住移动，松开停止');
  }
  let text=hold.notice||(continuous?'持续控制就绪；按住按钮开始。':'持续控制能力尚未就绪'),kind=hold.noticeKind||'idle';
  if(!c.session_id&&!p){text='请先开始控制会话';kind='idle';}
  if(['boundary_reached','boundary','continuous_boundary'].includes(state.reason)){text=setup.active(c)?'已到当前关节的有效范围边界；本次持续控制已结束。':'已到原保持起点的运动范围边界；本次持续控制已结束。';kind='boundary';}
  else if(['lease_expired','lease_timeout','watchdog_timeout','watchdog','heartbeat_timeout','continuous_watchdog'].includes(state.reason)){text='输入续期超时，持续控制已结束；请先核对状态，再重新按住。';kind='boundary';}
  if(p?.phase==='starting'){text='正在请求持续控制；松开仍会立即取消。';kind='moving';}
  else if(p?.phase==='holding'||state.active&&!state.stopping){text=(axisNames[p?.axis||state.axis]||'关节')+'持续控制中 · 松开停止';kind='moving';}
  if(p?.phase==='stopping'||state.stopping){text=hold.notice||'已请求停止，等待停止与保持反馈。';kind=hold.noticeKind==='unknown'?'unknown':'stopping';}
  if(c.state==='fault'||c.control_issue){text='控制故障：'+(c.control_issue?.title||state.reason||'请查看反馈')+'；本次控制不会自动重试。';kind='fault';}
  $('continuous-state').textContent=text;$('continuous-state').dataset.state=kind;
}

function renderState(){if(!app.status)return;const c=app.status.control,v=app.status.camera,hardware=c.mode==='hardware',active=Boolean(c.session_id),deviceBusy=Boolean(c.busy)||Boolean(c.continuous?.active)||Boolean(c.continuous?.stopping)||hold.busy||app.pendingControl>0||app.status.jobs.some(j=>j.group==='control'),busy=deviceBusy||setup.busy;setup.render(c,deviceBusy);$('motion-warning').hidden=!c.motion_warning;$('motion-warning').textContent=c.motion_warning||'';document.body.classList.toggle('hardware',hardware);$('mode').value=c.mode||'simulation';$('mode').disabled=active||busy;$('port').disabled=active||busy;$('mode-badge').textContent=hardware?'实机模式':'离线仿真';$('mode-badge').className='badge '+(hardware?'amber':'blue');$('connection-state').textContent=active?`${c.owner==='codex'?'Codex':'手动'}控制中`:(hardware?'尚未建立控制会话':'模拟设备 · 无实机动作');const held=c.torque_enabled===true&&c.torque_verified===true;$('torque').className='torque-indicator'+(held?' verified':'');$('torque').lastElementChild.textContent=held?(hardware?'六只扭矩已确认开启':'模拟扭矩开启'):(c.torque_enabled===false?'扭矩未全部开启':'扭矩状态未确认');$('begin').disabled=active||busy;$('end').disabled=!active;$('owner').disabled=active;$('diagnose').disabled=active||busy;$('refresh').disabled=busy;$('refresh').textContent=active?'读取一次位置与扭矩':'只读检查位置与扭矩';renderContinuous(c,busy);anglePanel.render(c,busy);$('geometry-import').disabled=busy;$('diagnose-again').disabled=active||busy;$('check-path').disabled=busy;$('execute').disabled=!app.plan||!c.motion_ready||busy||setup.active(c)||setup.blocksMotion(c)||app.plan.can_execute===false;
  $('saved-home').disabled=!hardware||!active||busy||!c.motion_ready||(!c.full_range_entry_supported&&setup.active(c))||!c.startup_home?.request_supported;
  const pathBlocked=busy||setup.active(c)||setup.blocksMotion(c);
  for(const id of ['check-path','draw-tool','add-point','demo-path','path-import'])$(id).disabled=pathBlocked;
  $('update-point').disabled=pathBlocked||app.selected<0;
  if(setup.active(c)){scene.tool='orbit';$('draw-tool').classList.remove('active');$('orbit-tool').classList.add('active');}
  const issue=hardware?c.control_issue:null;
  $('control-issue').hidden=!issue;
  if(issue){
    $('issue-title').textContent=issue.title;
    $('issue-detail').textContent=issue.detail;
    $('issue-code').textContent='故障代码：'+issue.code;
    $('recover-hold').hidden=!(issue.can_recover_startup_hold||issue.can_recover_manual_hold);
    $('recover-hold').disabled=active||busy;
    $('issue-check').disabled=busy;
    $('issue-age').textContent=c.feedback_age_ms==null?'尚无有效反馈':'最近一次反馈：'+Math.floor(c.feedback_age_ms/1000)+' 秒前；界面刷新不轮询串口';
    $('issue-servos').textContent=(c.servo_feedback||[]).map(m=>`ID ${m.id}：${m.torque_enabled_raw?'扭矩开':'扭矩关'}，${m.moving_raw?'运动标志开启':'静止标志'}，速度 ${m.speed_steps_s} tick/秒`).join('；');
  }
  if(hardware&&!active&&issue)$('connection-state').textContent='控制未就绪 · '+issue.title;
  for(const axis of c.axes||[]){if(!axisNames[axis.key])continue;const n=displayAngle(axis);$('angle-'+axis.key).textContent=typeof n==='number'?n.toFixed(2)+'°':'—';$('ticks-'+axis.key).textContent=typeof axis.ticks==='number'?`${axis.ticks} tick`:'等待读取';}
  ['pos-x','pos-y','pos-z'].forEach((id,i)=>$(id).textContent=Array.isArray(c.position_mm)?c.position_mm[i].toFixed(1):'—');$('position-note').textContent=hardware?(c.geometry_verified?'采用已验证的末端工具模型':'工具尺寸未验证，实机末端坐标暂不可用'):'示例工具模型，仅用于仿真';scene.arm=Array.isArray(c.arm_points_mm)?c.arm_points_mm:[];scene.render();$('scene-label').textContent=hardware?(c.geometry_verified?'基座坐标系 · 单位 mm':'工具模型未验证 · 仅规划预览'):'仿真模型 · 单位 mm';const e=c.execution||{};$('progress').value=e.total?e.completed/e.total*100:0;$('progress-label').textContent=e.running?`执行中 ${e.completed||0} / ${e.total||0}`:(e.total?`已完成 ${e.completed||0} / ${e.total}`:'尚未执行');$('footer-status').textContent='版本 '+app.status.version+' · '+(c.message||'本机运行 · 状态刷新只读缓存');$('geometry-status').textContent=c.geometry_verified?'当前工具模型验证通过。':'实机夹爪安装尺寸仍未知；仿真使用明确标注的示例模型。';$('capability-text').textContent=hardware?`主板：${c.firmware||'尚未读取'}。${c.continuous_supported?'支持按住持续控制':'持续控制能力尚未确认'}；${setup.active(c)?'全范围手动控制已启用':c.full_range_entry_supported?'开始控制时确认全范围许可':'正常控制需升级主板至 0.3.14'}，停止不重设起点。`:'离线仿真可验证关节、路径和程序交互；不会打开串口。';
  if(!app.frozen&&(!v.running||v.age_ms===null||v.age_ms>2000)){$('camera-image').hidden=true;$('camera-empty').hidden=false;$('camera-empty').querySelector('strong').textContent=v.running?'等待新的同步画面':'相机画面已停止';}
  $('camera-fps').textContent=v.running?`${Number(v.fps||0).toFixed(1)} 帧/秒`:'未开启';$('camera-status').textContent=v.message||'相机尚未开启';$('camera-mode').textContent=app.frozen?'冻结画面':v.mode==='demo'?'演示画面 · 非真实相机':'Gemini 2 实时画面';$('camera-mode').hidden=!v.running&&!app.frozen;$('calibration-status').textContent=v.calibrated?`${v.calibration_provenance==='synthetic'?'演示标定（仅仿真）':'实测标定通过'}；检查误差 ${Number(v.calibration_error_mm||0).toFixed(2)} mm`:'尚未具备可用于实机的相机到基座标定。';$('freeze').disabled=!v.running;$('camera-live').disabled=v.running;$('camera-demo').disabled=v.running;$('camera-stop').disabled=!v.running;$('sample-image').disabled=!app.frozen||app.pixels.length===0;
}
let fetching=false;async function refreshState(signal){if(fetching||app.closing)return;fetching=true;try{const revision=hold.revision;app.status=await read('/api/status',signal);hold.observe(app.status.control,revision);renderState();}finally{fetching=false;}}
function confirmHardware(title,description,allowHold=false,requireHold=false,preserveTorque=false,note=null){return new Promise(resolve=>{const d=$('confirm-dialog');$('confirm-title').textContent=title;$('confirm-description').textContent=description;$('workspace-clear').checked=false;$('stop-ready').checked=false;$('allow-hold').checked=false;$('allow-hold-row').hidden=!allowHold;$('allow-hold-label').textContent=requireHold?'允许将六只舵机的当前位置设为保持目标，并开启保持扭矩':'若舵机当前已释放，允许在当前位置开启保持扭矩';$('confirm-note').textContent=requireHold?'此操作不会回零或运行路径；会改写保持目标并开启扭矩，可能出现小幅姿态调整。请先让机械臂有支撑。':'故障锁定不会自动清除；不会自动回零或闭合夹爪。';if(preserveTorque){$('allow-hold-label').textContent='允许把当前实测位置设为新的保持目标，保持扭矩开启';$('confirm-note').textContent='使用已有保持起点，首次接管时建立基准，不重放动作；保持目标调整可能使姿态小幅变化。';}const finish=value=>{d.close();$('confirm-ok').onclick=null;$('confirm-cancel').onclick=null;resolve(value);};$('confirm-ok').onclick=()=>{if(!$('workspace-clear').checked||!$('stop-ready').checked){notify('请确认工作区和停止条件',true);return;}if(requireHold&&!$('allow-hold').checked){notify('请明确确认允许当前位置保持',true);return;}finish({workspace_clear:true,stop_ready:true,allow_hold:$('allow-hold').checked});};$('confirm-cancel').onclick=()=>finish(null);d.oncancel=e=>{e.preventDefault();finish(null);};if(note)$('confirm-note').textContent=note;d.showModal();});}
$('saved-home').addEventListener('click',safe(async()=>{
  const c=app.status.control,boot=c.startup_home,sid=session();
  if(!sid||!boot?.request_supported||boot.active)return;
  const requestId=boot.request_id+1;
  const targets=boot.profile.ids.map((id,i)=>`ID ${id}：${boot.profile.positions[i]} tick`).join('；');
  const confirmed=await confirmHardware('回到板端保存的初始位置',
    '本次将移动六只舵机，包含夹爪。目标为 '+targets+'。',false,false,false,
    '保持已开启的扭矩，以设定速度回到这些绝对位置；途中可按停止。电脑端参考记录不会改写板端目标。故障后不会自动重试。');
  if(!confirmed)return;
  if(session()!==sid)throw new Error('控制会话已变化，请重新确认');
  invalidate('回保存姿态后请重新检查路径。');
  const result=await control('saved_home',{session_id:sid,request_id:requestId,confirm_saved_home:true,...confirmed});
  notify(result.message||'本次回保存姿态已结束，请核对反馈');
}));
$('mode').addEventListener('change',safe(async()=>{invalidate();await control('mode',{mode:$('mode').value,port:$('port').value.trim()});notify('已切换工作模式，尚未打开设备');}));
$('port').addEventListener('change',safe(async()=>{if(!session())await control('mode',{mode:$('mode').value,port:$('port').value.trim()});}));
$('begin').addEventListener('click',safe(async()=>{if(app.status.control.control_issue?.can_recover_startup_hold||app.status.control.control_issue?.can_recover_manual_hold)return recoverHold();let confirmation={};if(app.status.control.mode==='hardware'){confirmation=await confirmHardware('开始本次全范围控制','确认允许五轴在已核定的关节与设备限位交集内控制。按住方向按钮后持续朝该方向端点移动，松开停止。开始前检查六只舵机健康与保持扭矩。请核对下方有效范围和整个运动空间。',true);if(!confirmation)return;}await control('begin',{owner:$('owner').value,...confirmation,full_range_control:true,confirm_range:true});notify('控制会话已建立，扭矩开启状态已核验');}));
$('end').addEventListener('click',safe(async()=>{hold.stop('session_end');const result=await control('end',{session_id:session()});invalidate('控制会话已结束，重新执行前请再次检查路径。');notify(result.end_verified===false?(result.torque_verified?'控制已结束并释放串口；扭矩已核验，结束检查报告：':'控制已结束并释放串口；最终扭矩状态未确认：')+(result.error||'通信失败'):'控制已结束，已核验扭矩开启并释放连接',result.end_verified===false);}));
for(const id of ['stop','diagnostic-stop'])$(id).addEventListener('click',safe(async()=>{hold.stop('global_stop');await control('stop');notify('停止请求已提交；保持扭矩，等待状态反馈。这不是硬件制动。');}));
$('refresh').addEventListener('click',safe(async()=>{if(session()){await control('refresh',{session_id:session()});setup.refreshed();notify('已完成一次位置与扭矩读取');}else{await diagnose();}}));
async function recoverHold(){
  const manual=app.status.control.control_issue?.can_recover_manual_hold===true;
  const description=manual?'重新读取三次反馈，确认机械臂静止、健康且扭矩开启，再将当前位置设为保持目标。已有保持起点会保留，首次接管用当前位置建立基准，不重放刚才的运动；核验通过后交还手动控制。':'处理尚未初始化的上电保持故障。重新读取三次反馈，确认舵机静止、健康且扭矩关闭，再以当前位置建立保持。';
  const confirmation=await confirmHardware('恢复保持并开始全范围控制',description+' 同时授权本次五轴在已核定的关节与设备限位交集内控制：按住移动，松开停止。',true,true,manual);
  if(!confirmation)return;
  invalidate('当前位置保持已重新建立；原路径需要重新检查。');
  await control('begin',{owner:$('owner').value,...confirmation,full_range_control:true,confirm_range:true,...(manual?{recover_manual_hold:true}:{recover_startup_hold:true})});
  notify('当前位置保持已核验，控制会话已建立；请查看当前关节操作方式');
}
$('recover-hold').addEventListener('click',safe(recoverHold));
$('issue-check').addEventListener('click',safe(async()=>{if(session()){await control('refresh',{session_id:session()});notify('已通过当前连接完成一次只读检查');}else{await diagnose();}}));
async function diagnose(){if(!$('diagnostic-dialog').open)$('diagnostic-dialog').showModal();$('diagnostic-state').textContent='正在进行一次性查询；界面和相机可以继续使用。';$('diagnostic-results').replaceChildren();$('diagnose-again').disabled=true;try{const result=await control('diagnose');renderDiagnostics(result);log('舵机检测完成，诊断连接已关闭');}catch(e){$('diagnostic-state').textContent='检测未完成：'+e.message+'\n本次检测不会重试或抢占端口。';throw e;}finally{$('diagnose-again').disabled=false;}}
function renderDiagnostics(result){const rows=result.servos||result.results||result.devices||[],released=result.port_released??result.transport_closed??result.closed;$('diagnostic-state').textContent=(result.error?'检测结束，存在未确认项：'+result.error:(result.message||'一次性检测完成'))+(released===true?'\n串口已释放。':(app.status.control.mode==='simulation'?'\n模拟检测，没有打开真实串口。':''));if(result.controller_reason){const issue=app.status.control.control_issue;$('diagnostic-state').textContent+='\n'+(issue?issue.title+'。'+issue.detail:result.controller_reason);}for(const id of [11,12,13,14,15,1]){const item=rows.find(v=>(v.id??v.servo_id)===id)||{};const key=Object.keys(axisIds).find(k=>axisIds[k].includes(id));const status=item.connected===true||item.status==='connected'?'已连通':item.connected===false||item.status==='disconnected'?'未响应':'未知';const torque=item.torque_enabled??item.torque_enabled_raw;const tr=document.createElement('tr');[axisNames[key]+(id===13?'从动':''),id,status,torque===1||torque===true?'开启':torque===0||torque===false?'关闭':'—',item.voltage_v!=null?Number(item.voltage_v).toFixed(1)+' V':'—',item.temperature_c!=null?item.temperature_c+' ℃':'—'].forEach(v=>{const td=document.createElement('td');td.textContent=v;tr.append(td);});$('diagnostic-results').append(tr);}}
$('diagnose').addEventListener('click',safe(diagnose));$('diagnose-again').addEventListener('click',safe(diagnose));document.querySelectorAll('[data-close]').forEach(b=>b.addEventListener('click',()=>$(b.dataset.close).close()));
$('orbit-tool').onclick=()=>{scene.tool='orbit';$('orbit-tool').classList.add('active');$('draw-tool').classList.remove('active');$('scene-help').textContent='拖动旋转 · 滚轮缩放 · 点击路径点进行编辑';scene.render();};
$('draw-tool').onclick=()=>{scene.tool='draw';$('draw-tool').classList.add('active');$('orbit-tool').classList.remove('active');$('scene-help').textContent='左键画路径 · 右键或 Shift 拖动旋转 · 切换平面可增加不同高度的点';scene.render();};
$('plane').onchange=()=>{scene.plane=$('plane').value;$('plane-label').textContent={xy:'Z',xz:'Y',yz:'X'}[scene.plane];scene.render();};$('plane-offset').oninput=()=>{scene.offset=Number($('plane-offset').value);scene.render();};$('view-reset').onclick=()=>scene.reset();
const target=()=>['target-x','target-y','target-z'].map(id=>finite($(id).value,id));
$('add-point').onclick=safe(()=>{const point=target();if(app.points.length>=160)throw new Error('路径最多160个编辑点，请适当减少');app.points.push(point);app.selected=app.points.length-1;invalidate();renderPath();});$('update-point').onclick=safe(()=>{if(app.selected<0)return;app.points[app.selected]=target();invalidate();renderPath();});$('pitch').onchange=()=>invalidate();$('speed').onchange=()=>invalidate();$('clear-path').onclick=()=>{app.points=[];app.selected=-1;invalidate('路径已清空。');renderPath();};
$('demo-path').onclick=safe(()=>{const p=app.status.control.position_mm;if(!p)throw new Error('当前没有有效末端坐标，先切换到离线仿真');app.points=[[p[0]+15,p[1],p[2]],[p[0]+15,p[1]+20,p[2]],[p[0],p[1]+20,p[2]+10],[...p]];$('pitch').value=Number(app.status.control.pitch_deg||90).toFixed(2);app.selected=0;$('plane-offset').value=p[2].toFixed(1);scene.offset=p[2];invalidate();renderPath();notify('已建立当前位置附近的三维示例路径');});
$('check-path').onclick=safe(async()=>{if(!app.points.length)throw new Error('请先画出路径或添加目标点');$('plan-result').textContent='正在检查整条路径、可达性和关节范围…';const observation=app.cameraObservation;try{app.plan=await control('plan',{session_id:session(),points_mm:app.points,pitch_deg:finite($('pitch').value,'俯仰角'),speed_deg_s:Number($('speed').value),...(observation?{camera_observation_id:observation}:{})});$('plan-result').textContent=app.plan.reason||`路径检查通过：${app.points.length} 个目标点，${app.plan.sample_count??app.plan.step_count??'已生成'} 个插补采样。执行仍需当前控制会话。`;$('plan-result').className='plan-result '+(app.plan.can_execute===false?'error':'valid');renderState();notify(app.plan.can_execute===false?'已完成预览检查；当前条件不允许实机执行':'整条路径检查通过');}catch(e){app.plan=null;$('plan-result').textContent=e.message;$('plan-result').className='plan-result error';throw e;}});
$('execute').onclick=safe(async()=>{if(!app.plan||!session())throw new Error('请先开始控制并检查整条路径');let confirmation={};if(app.status.control.mode==='hardware'){confirmation=await confirmHardware('执行已检查的路径',`本次 ${app.points.length} 个目标点。请确认实际路径及整个机械臂的运动空间；程序当前不提供自动避障。`);if(!confirmation)return;}const id=app.plan.plan_id;await control('execute',{session_id:session(),plan_id:id,...confirmation});invalidate('本次执行已结束；再次执行需要重新检查。');notify('路径任务已结束，请查看执行进度与反馈');});
function chooseJson(callback){$('file-input').value='';$('file-input').onchange=safe(async()=>{const file=$('file-input').files[0];if(!file)return;if(file.size>1000000)throw new Error('文件超过1MB');const value=JSON.parse(await file.text());await callback(value);});$('file-input').click();}
$('path-import').onclick=()=>chooseJson(value=>{if(value.schema!=='arm-studio-path/v1'||value.units!=='mm'||!Array.isArray(value.points_mm)||!value.points_mm.length||value.points_mm.length>160||value.points_mm.some(p=>!Array.isArray(p)||p.length!==3||p.some(n=>typeof n!=='number'||!Number.isFinite(n)||Math.abs(n)>1000)))throw new Error('路径文件格式或坐标不符合要求');app.points=value.points_mm;$('pitch').value=finite(value.pitch_deg,'俯仰角');app.selected=0;invalidate();renderPath();notify('已导入路径；执行前仍需重新检查');});
$('path-export').onclick=safe(()=>{if(!app.points.length)throw new Error('当前没有路径');const file={schema:'arm-studio-path/v1',units:'mm',frame:'robot_base',points_mm:app.points,pitch_deg:finite($('pitch').value,'俯仰角'),bottle_dimensions_mm:null};const url=URL.createObjectURL(new Blob([JSON.stringify(file,null,2)],{type:'application/json'}));const a=document.createElement('a');a.href=url;a.download='robot-path.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);notify('已导出路径文件');});
$('settings-open').onclick=()=>$('settings-dialog').showModal();$('geometry-import').onclick=()=>chooseJson(async value=>{await control('profile',{profile:value,document:value});invalidate();notify('工具参数已读取，实机可用性以验证结果为准');});$('calibration-import').onclick=()=>chooseJson(async value=>{await camera('calibration',{document:value});app.sample=null;app.cameraObservation=null;$('use-image-path').disabled=true;notify('标定数据已重新计算和检查');});$('demo-calibration').onclick=safe(async()=>{await camera('example_calibration');notify('演示标定已加载，仅用于仿真');});
function clearImage(){app.pixels=[];app.sample=null;$('use-image-path').disabled=true;$('image-result').textContent='尚未选取图像路径';drawOverlay();}
function unfreeze(){app.frozen=null;clearImage();$('unfreeze').hidden=true;$('freeze').hidden=false;updateCameraImage();}
$('camera-live').onclick=safe(async()=>{unfreeze();await camera('start',{mode:'live'});notify('已请求开启 Gemini 2，等待真实画面');});$('camera-demo').onclick=safe(async()=>{unfreeze();await camera('start',{mode:'demo'});notify('已开启演示画面，不代表真实相机');});$('camera-stop').onclick=safe(async()=>{await camera('stop');unfreeze();$('camera-image').hidden=true;$('camera-empty').hidden=false;notify('相机已关闭并释放');});
$('view-color').onclick=()=>{app.cameraKind='color';$('view-color').classList.add('active');$('view-depth').classList.remove('active');updateCameraImage();};$('view-depth').onclick=()=>{app.cameraKind='depth';$('view-depth').classList.add('active');$('view-color').classList.remove('active');updateCameraImage();};
$('freeze').onclick=safe(async()=>{app.frozen=await camera('freeze');clearImage();$('freeze').hidden=true;$('unfreeze').hidden=false;updateCameraImage();notify('已冻结同步画面，可在图像上点选或画出路径');});$('unfreeze').onclick=unfreeze;$('clear-image-path').onclick=clearImage;
const overlay=$('camera-overlay'),ctx=overlay.getContext('2d');let drawing=false;
function imageBox(){const r=overlay.getBoundingClientRect(),w=app.frozen?.width||app.status?.camera.width||640,h=app.frozen?.height||app.status?.camera.height||360,scale=Math.min(r.width/w,r.height/h);return{w,h,scale,x:(r.width-w*scale)/2,y:(r.height-h*scale)/2};}
function addPixel(e){if(!app.frozen)return;const b=imageBox(),u=Math.round((e.offsetX-b.x)/b.scale),v=Math.round((e.offsetY-b.y)/b.scale);if(u<3||v<3||u>=b.w-3||v>=b.h-3||app.pixels.length>=120)return;const last=app.pixels.at(-1);if(last&&Math.hypot(u-last[0],v-last[1])<12)return;app.pixels.push([u,v]);app.sample=null;$('use-image-path').disabled=true;$('image-result').textContent=`已标记 ${app.pixels.length} 个图像路径点`;$('sample-image').disabled=false;drawOverlay();}
overlay.addEventListener('pointerdown',e=>{if(!app.frozen)return;overlay.setPointerCapture(e.pointerId);drawing=true;addPixel(e);});overlay.addEventListener('pointermove',e=>{if(drawing)addPixel(e);});overlay.addEventListener('pointerup',()=>drawing=false);overlay.addEventListener('pointercancel',()=>drawing=false);
function drawOverlay(){const r=overlay.getBoundingClientRect(),d=devicePixelRatio||1;overlay.width=r.width*d;overlay.height=r.height*d;ctx.setTransform(d,0,0,d,0,0);ctx.clearRect(0,0,r.width,r.height);const b=imageBox();ctx.lineWidth=2.2;ctx.strokeStyle='#13d2c1';ctx.beginPath();app.pixels.forEach((p,i)=>{const x=b.x+p[0]*b.scale,y=b.y+p[1]*b.scale;i?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.stroke();app.pixels.forEach((p,i)=>{const x=b.x+p[0]*b.scale,y=b.y+p[1]*b.scale;ctx.beginPath();ctx.fillStyle=i===0?'#ffca6d':'#ffffff';ctx.arc(x,y,3,0,Math.PI*2);ctx.fill();});}
new ResizeObserver(drawOverlay).observe($('camera-wrap'));
let imagePending=false;function updateCameraImage(){if(!app.status||imagePending||(!app.status.camera.running&&!app.frozen))return;const kind=app.frozen?'frozen':app.cameraKind;if(app.frozen&&$('camera-image').dataset.frozen===String(app.frozen.frozen_id)&&!$('camera-image').hidden)return;imagePending=true;const image=$('camera-image');image.onload=()=>{imagePending=false;if(!app.frozen&&(!app.status.camera.running||app.status.camera.age_ms>2000)){image.hidden=true;$('camera-empty').hidden=false;return;}image.hidden=false;$('camera-empty').hidden=true;image.dataset.frozen=app.frozen?String(app.frozen.frozen_id):'';drawOverlay();};image.onerror=()=>{imagePending=false;if(!app.status?.camera.running){image.hidden=true;$('camera-empty').hidden=false;}};image.src='/api/camera.jpg?kind='+kind+'&t='+Date.now();}
$('clearance').addEventListener('input',()=>{app.sample=null;$('use-image-path').disabled=true;$('image-result').textContent='抬高距离已改变，请重新读取路径深度';});
$('sample-image').onclick=safe(async()=>{if(!app.frozen||!app.pixels.length)throw new Error('请冻结画面并标记路径');app.sample=await camera('sample',{frame_id:app.frozen.frame_id||app.frozen.frozen_id,pixels:app.pixels,clearance_mm:finite($('clearance').value,'抬高距离')});const p=app.sample.points_camera_mm?.[0];$('image-result').textContent=`${app.pixels.length} 个点已读取深度${p?`；首点相机坐标 (${p.map(v=>v.toFixed(1)).join(', ')}) mm`:''}\n${app.sample.reason||''}`;$('use-image-path').disabled=!app.sample.points_base_mm||(app.status.control.mode==='hardware'&&!app.sample.usable_for_robot);notify('图像路径深度读取完成');});
$('use-image-path').onclick=safe(()=>{if(!app.sample?.points_base_mm)throw new Error('尚无有效的相机到基座坐标转换');if(app.status.control.mode==='hardware'&&!app.sample.usable_for_robot)throw new Error(app.sample.reason||'图像路径不能用于实机');const observation=app.sample.observation_id;app.points=app.sample.points_base_mm;app.selected=0;invalidate();app.cameraObservation=observation;renderPath();notify('图像路径已加入三维规划，请检查可达性');});
$('shutdown').onclick=safe(async()=>{hold.stop('shutdown');await post('/api/shutdown',{});app.closing=true;$('footer-status').textContent='程序正在停止任务、核验扭矩并释放连接，可关闭此页面。';notify('正在结束并退出程序');});
document.addEventListener('keydown',e=>{if(e.key==='Escape'&&!e.repeat&&(hold.busy||!document.querySelector('dialog[open]'))){e.preventDefault();safe(async()=>{hold.stop('escape');await control('stop');notify('停止请求已提交，等待状态反馈；保持扭矩');})();}});
async function boot(){try{const init=await read('/api/bootstrap');app.token=init.token;app.status=init.status;renderState();renderPath();log('程序已启动，设备未自动连接');setInterval(()=>refreshState().catch(()=>{if(!app.closing)$('footer-status').textContent='本地服务连接中断；扭矩当前状态无法通过界面确认';}),600);setInterval(updateCameraImage,180);}catch(e){notify('无法连接本地服务：'+e.message,true);}}
boot();

