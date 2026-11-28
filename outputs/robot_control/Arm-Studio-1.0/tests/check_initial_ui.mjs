import fs from 'node:fs/promises';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {spawn} from 'node:child_process';
import assert from 'node:assert/strict';

const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
const evidence=path.join(root,'evidence/startup-ui-1.0.9');
const baseline=process.argv.includes('--baseline');
const pause=ms=>new Promise(resolve=>setTimeout(resolve,ms));
await fs.mkdir(evidence,{recursive:true});
const profile=await fs.mkdtemp(path.join(evidence,'browser-'));
const python=process.env.ARM_TEST_PYTHON||'D:/orbbec-gemini2/.venv/Scripts/python.exe';
const chromeCandidates=[process.env.ARM_TEST_CHROME,'C:/Program Files/Google/Chrome/Application/chrome.exe','C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe'].filter(Boolean);
let chromePath;
for(const candidate of chromeCandidates){try{await fs.access(candidate);chromePath=candidate;break;}catch{}}
assert.ok(chromePath,'No headless browser executable found');
const fixture=spawn(python,[path.join(root,'tests/serve_initial_fixture.py')],{windowsHide:true,stdio:['ignore','pipe','pipe']});
let chrome,socket,base,debugPort,sequence=0,inputEvents=[];
const pending=new Map(),errors=[],checks=[],evidenceCases=[],networkFailures=[];
function send(method,params={}){return new Promise((resolve,reject)=>{const id=++sequence;const timer=setTimeout(()=>{pending.delete(id);reject(new Error('CDP timeout: '+method));},8000);pending.set(id,{resolve:value=>{clearTimeout(timer);resolve(value);},reject:error=>{clearTimeout(timer);reject(error);}});socket.send(JSON.stringify({id,method,params}));});}
async function evaluate(expression){const result=await send('Runtime.evaluate',{expression,returnByValue:true,awaitPromise:true});if(result.exceptionDetails)throw new Error('Browser evaluation failed: '+(result.exceptionDetails.exception?.description||result.exceptionDetails.text)+' in '+expression);return result.result.value;}
async function waitFor(predicate,label,timeout=3500){const end=Date.now()+timeout;while(Date.now()<end){if(await predicate())return;await pause(30);}throw new Error('Timed out: '+label);}
const events=async()=>await(await fetch(base+'/fixture/events')).json();
const count=(data,action)=>data.events.filter(e=>e.action===action).length;
async function configure(options={}){
  await fetch(base+'/fixture/config',{method:'POST',body:JSON.stringify(options)});
  const marker='?case='+Date.now()+'-'+sequence;
  await send('Page.navigate',{url:base+'/'+marker});
  await waitFor(()=>evaluate(`location.search===${JSON.stringify(marker)} && document.getElementById('footer-status')?.textContent.includes('1.0.8-fixture')`),'UI ready');
  await evaluate("sessionStorage.removeItem('continuous-input-events')");
}
async function center(selector){return evaluate(`(()=>{const b=document.querySelector(${JSON.stringify(selector)});b.scrollIntoView({block:'center'});const r=b.getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2};})()`);}
const positive='.jog-button[data-axis="base"][data-sign="1"]';
async function mouseDown(selector=positive){const p=await center(selector);await send('Input.dispatchMouseEvent',{type:'mouseMoved',...p});await send('Input.dispatchMouseEvent',{type:'mousePressed',...p,button:'left',buttons:1,clickCount:1});return p;}
async function mouseUp(p){await send('Input.dispatchMouseEvent',{type:'mouseReleased',...p,button:'left',buttons:0,clickCount:1});}
async function held(){
  await waitFor(async()=>count(await events(),'jog_start')===1,'physical down starts continuous motion');
  await waitFor(async()=>count(await events(),'jog_keepalive')>=3,'held input renews',1100);
  const renewals=(await events()).events.filter(e=>e.action==='jog_keepalive');
  const gaps=renewals.slice(2).map((e,i)=>e.time_ms-renewals[i+1].time_ms);
  assert.ok(gaps.every(ms=>ms>=50&&ms<=220),'100 ms renewals stay within browser scheduling tolerance');
}
async function stopped(label){await waitFor(async()=>count(await events(),'jog_stop')===1,'stop request: '+label);await pause(180);const first=await events();await pause(430);const final=await events();assert.equal(final.active,false,label+' becomes inactive');assert.equal(count(final,'jog_start'),1,label+' cannot restart');assert.equal(count(final,'jog_keepalive'),count(first,'jog_keepalive'),label+' cancels renewal');evidenceCases.push({name:label,...final});}
async function key(type,key,code,extra={}){const vk={Space:32,Enter:13,Escape:27,Tab:9}[code];await send('Input.dispatchKeyEvent',{type,key,code,windowsVirtualKeyCode:vk,nativeVirtualKeyCode:vk,...extra});}
async function focus(selector=positive){await evaluate(`document.querySelector(${JSON.stringify(selector)}).focus()`);}
async function click(selector){const p=await mouseDown(selector);await mouseUp(p);}
const textOf=selector=>evaluate(`document.querySelector(${JSON.stringify(selector)}).textContent`);
const disabled=selector=>evaluate(`document.querySelector(${JSON.stringify(selector)}).disabled`);
const checked=selector=>evaluate(`document.querySelector(${JSON.stringify(selector)}).checked`);
async function state(value){await fetch(base+'/fixture/state',{method:'POST',body:JSON.stringify(value)});}
async function enableRange(mode='simulation'){
  await click('#range-enable');
  assert.equal(await checked('#range-reviewed'),false);
  assert.equal(await disabled('#setup-confirm'),true);
  await click('#range-reviewed');
  if(mode==='hardware'){
    assert.equal(await disabled('#setup-confirm'),true);
    await click('#range-workspace-clear');
    assert.equal(await disabled('#setup-confirm'),true);
    await click('#range-stop-ready');
  }
  await click('#setup-confirm');
}
async function screenshot(name){const result=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:!name.includes('review')});await fs.writeFile(path.join(evidence,name+'.png'),Buffer.from(result.data,'base64'));}
async function check(name,fn){inputEvents=[];await fn();checks.push(name);evidenceCases.push({name,input_events:inputEvents});console.log('PASS: '+name);}
async function inactiveUI(){await waitFor(()=>evaluate("!document.querySelector('.jog-button').disabled"),'stopped UI enabled');}
async function switchAway(){
  const target=await send('Target.createTarget',{url:'about:blank',background:false});
  const pages=await(await fetch(`http://127.0.0.1:${debugPort}/json/list`)).json();
  const other=new WebSocket(pages.find(p=>p.id===target.targetId).webSocketDebuggerUrl);
  await new Promise((resolve,reject)=>{other.onopen=resolve;other.onerror=reject;});
  other.send(JSON.stringify({id:1,method:'Page.bringToFront'}));
  await new Promise(resolve=>{other.onmessage=()=>resolve();});
  other.close();
  return async()=>{await send('Target.closeTarget',{targetId:target.targetId});await send('Page.bringToFront');};
}
try{
  const port=await new Promise((resolve,reject)=>{let output='';const timeout=setTimeout(()=>reject(new Error('Fixture startup timed out')),6000);fixture.stdout.on('data',data=>{output+=data;const line=output.split('\n')[0];try{const value=JSON.parse(line);clearTimeout(timeout);resolve(value.port);}catch{}});fixture.once('exit',()=>reject(new Error('Fixture exited before readiness')));});
  assert.notEqual(port,8766);base='http://127.0.0.1:'+port;
  chrome=spawn(chromePath,['--headless=new','--remote-debugging-port=0','--user-data-dir='+profile,'--no-first-run','--no-default-browser-check','--disable-background-networking','--disable-extensions','--disable-sync','about:blank'],{windowsHide:true,stdio:'ignore'});
  await waitFor(async()=>{try{debugPort=Number((await fs.readFile(path.join(profile,'DevToolsActivePort'),'utf8')).split('\n')[0]);return !!debugPort;}catch{return false;}},'isolated browser startup',10000);
  const pages=await(await fetch(`http://127.0.0.1:${debugPort}/json/list`)).json();
  socket=new WebSocket(pages.find(p=>p.type==='page').webSocketDebuggerUrl);
  await new Promise((resolve,reject)=>{socket.onopen=resolve;socket.onerror=reject;});
  socket.onmessage=event=>{const data=JSON.parse(event.data);if(data.id){const task=pending.get(data.id);pending.delete(data.id);if(task)data.error?task.reject(new Error(data.error.message)):task.resolve(data.result);}else if(data.method==='Runtime.exceptionThrown')errors.push(data.params.exceptionDetails.text);else if(data.method==='Runtime.bindingCalled')inputEvents.push(JSON.parse(data.params.payload));else if(data.method==='Network.loadingFailed')networkFailures.push({error:data.params.errorText,canceled:data.params.canceled||false,type:data.params.type});};
  await send('Page.enable');await send('Runtime.enable');
  await send('Runtime.addBinding',{name:'__continuousInputEvidence'});
  await send('Page.addScriptToEvaluateOnNewDocument',{source:`for(const type of ['pointerdown','pointerup','pointercancel','pointerleave','lostpointercapture','keydown','keyup','click','blur','visibilitychange','pagehide']) window.addEventListener(type,event=>{if(type==='pointerleave'&&!event.target?.matches?.('.jog-button'))return;const value={type:event.type,trusted:event.isTrusted,key:event.key,pointer_type:event.pointerType,hidden:document.hidden,target:event.target?.id||event.target?.tagName||'window'};sessionStorage.setItem('continuous-input-events',JSON.stringify([...JSON.parse(sessionStorage.getItem('continuous-input-events')||'[]'),value].slice(-100)));__continuousInputEvidence(JSON.stringify(value));},true);`});
  await send('Network.enable');
  await send('Network.setBlockedURLs',{urls:['http://127.0.0.1:8766/*','http://localhost:8766/*']});
  await send('Emulation.setDeviceMetricsOverride',{width:1440,height:1050,deviceScaleFactor:1,mobile:false});
  await check('wide_mode_controls_exist',async()=>{await configure();assert.equal(await evaluate("!!document.getElementById('range-enable') && !!document.getElementById('initial-save')"),true,'Wide mode and initial save controls must exist');});
  await check('pointer_hold_release',async()=>{await configure();const p=await mouseDown();await held();await mouseUp(p);await stopped('pointer_hold_release');});
  if(!baseline){
    await check('five_effective_ranges_and_factory_gripper',async()=>{
      await configure();
      const limits=await evaluate("Object.fromEntries(['base','shoulder','elbow','wrist','gripper'].map(k=>[k,document.getElementById('range-'+k).textContent]))");
      for(const value of Object.values(limits)){const numbers=[...value.matchAll(/-?\d+\.\d+/g)].map(x=>Number(x[0]));assert.equal(numbers.length,2);assert.ok(numbers[1]-numbers[0]>5.625);}
      assert.match(limits.shoulder,/88.945/);assert.match(limits.gripper,/89.912.*186.855/);
      assert.equal(await textOf('#angle-gripper'),'175.43°');
      assert.equal(await textOf('.gripper-joint [data-sign="-1"]'),'张开');
      assert.equal(await textOf('.gripper-joint [data-sign="1"]'),'闭合');
      await screenshot('initial-ready');
    });
    for(const mode of ['simulation','hardware'])await check('explicit_enable_'+mode,async()=>{
      await configure({mode});await enableRange(mode);
      await waitFor(async()=>count(await events(),'range_enabled')===1,'explicit range enable');
      await waitFor(async()=>await textOf('#range-badge')==='已启用','enabled status');
      assert.equal(count(await events(),'jog_start'),0);
      for(const id of ['check-path','execute','draw-tool','add-point'])assert.equal(await disabled('#'+id),true,id+' blocked in wide mode');
      assert.doesNotMatch(await textOf('#joint-range'),/±2.8125/);
      await screenshot('range-enabled-'+mode);
    });
    await check('range_review_cancel_and_hidden_invalidation',async()=>{
      await configure();await click('#range-enable');await click('#range-reviewed');
      const restore=await switchAway();try{await waitFor(()=>evaluate("!document.getElementById('setup-dialog').open"),'background cancels confirmation');}finally{await restore();}
      assert.equal(count(await events(),'manual_range_enable'),0);
      await click('#range-enable');assert.equal(await checked('#range-reviewed'),false);await click('#setup-cancel');
    });
    await check('disable_keeps_actual_angles_and_never_moves',async()=>{
      await configure({wide:true});const before=await textOf('#initial-current');await click('#range-disable');
      await waitFor(async()=>count(await events(),'range_disabled')===1,'range disabled');
      await waitFor(async()=>await textOf('#range-badge')==='未启用','disabled status');
      assert.equal(await textOf('#initial-current'),before);assert.equal(count(await events(),'jog_start'),0);assert.equal(count(await events(),'jog'),0);
    });
    for(const action of ['manual_range_enable','manual_range_disable'])for(const failure of ['failure','lost_reply'])await check(action+'_'+failure,async()=>{
      await configure({wide:action==='manual_range_disable',[action+'_'+failure]:true});
      if(action==='manual_range_enable')await enableRange();else await click('#range-disable');
      await waitFor(async()=>count(await events(),action)===1,'one request');
      await waitFor(async()=>(await textOf('#toast')).includes(failure==='failure'?'rejected':'未确认'),'failure visible');
      await pause(700);assert.equal(count(await events(),action),1);assert.equal(count(await events(),'jog_start'),0);
      if(failure==='lost_reply'){
        assert.match(await textOf('#range-status'),/未确认/);
        assert.equal(await disabled('#initial-save'),true);
        assert.equal(await disabled(positive),true);
        await click('#refresh');await waitFor(async()=>!(await textOf('#range-status')).includes('未确认'),'explicit refresh reconciles status');
      }
    });
    await check('orphan_grant_blocks_motion_until_review',async()=>{
      await configure({orphan:true});assert.equal(await disabled(positive),true);assert.match(await textOf('#range-status'),/重新查看/);
      await enableRange();await waitFor(async()=>!(await disabled(positive)),'explicit orphan confirmation');assert.equal(count(await events(),'jog_start'),0);
    });
    await check('wide_hold_blocks_save_enable_disable_and_stale_ack',async()=>{
      await configure({wide:true,start_ack_ms:550,activation_ms:250,stop_ms:400});const p=await mouseDown();await pause(20);
      for(const id of ['range-enable','range-disable','initial-save'])assert.equal(await disabled('#'+id),true);
      await mouseUp(p);await pause(120);assert.equal(await disabled('#initial-save'),true);
      await stopped('wide_hold_blocks_save_enable_disable_and_stale_ack');await inactiveUI();
      assert.equal(count(await events(),'manual_range_enable'),0);assert.equal(count(await events(),'initial_save'),0);assert.equal(count(await events(),'motion_started'),0);
    });
    for(const method of ['release','escape','blur','hidden','leave'])await check('wide_cancel_'+method,async()=>{
      await configure({wide:true});const p=await mouseDown();await held();let restore;
      if(method==='release')await mouseUp(p);
      if(method==='escape'){await key('keyDown','Escape','Escape');await key('keyUp','Escape','Escape');}
      if(method==='blur')await key('keyDown','Tab','Tab');
      if(method==='hidden')restore=await switchAway();
      if(method==='leave')await send('Input.dispatchMouseEvent',{type:'mouseMoved',x:p.x+80,y:p.y,button:'left',buttons:1});
      try{await stopped('wide_cancel_'+method);}finally{if(restore)await restore();await mouseUp(p);if(method==='blur')await key('keyUp','Tab','Tab');}
    });
    await check('save_actual_requires_unchecked_override_and_loads_on_restart',async()=>{
      await configure({wide:true});await click('#initial-save');
      assert.equal(await checked('#accept-actual'),false);assert.equal(await disabled('#setup-confirm'),true);
      assert.match(await textOf('#setup-values'),/29.619.*-60.381/);assert.match(await textOf('#setup-values'),/108.193.*18.193/);
      await screenshot('initial-save-review');await click('#accept-actual');await click('#setup-confirm');
      await waitFor(async()=>count(await events(),'initial_saved')===1,'initial actual saved');
      await waitFor(async()=>(await textOf('#initial-saved')).includes('175.430'),'saved actual angles');
      assert.equal(count(await events(),'jog_start'),0);assert.equal(count(await events(),'manual_range_enable'),0);
      assert.equal((await events()).events.find(e=>e.action==='save_flags').accept_actual,true);
      await send('Page.reload');await waitFor(async()=>(await textOf('#initial-saved')).includes('175.430'),'saved record reload');
      assert.match(await textOf('#initial-saved'),/仿真.*2026/);assert.equal(count(await events(),'jog_start'),0);
      await click('#initial-save');assert.equal(await checked('#accept-actual'),false);await click('#setup-cancel');await screenshot('initial-saved');
    });
    await check('save_matched_needs_no_actual_override',async()=>{
      await configure({positions:[2048,3072,1024,2048,2048,3150]});await click('#initial-save');
      assert.equal(await evaluate("document.getElementById('accept-actual-row').hidden"),true);assert.equal(await disabled('#setup-confirm'),false);
      await click('#setup-confirm');await waitFor(async()=>count(await events(),'initial_saved')===1,'matched save');
      assert.equal((await events()).events.find(e=>e.action==='save_flags').accept_actual,false);
      await waitFor(async()=>(await textOf('#initial-saved')).includes('186.855'),'closed endpoint is saved unchanged');
    });
    await check('save_failure_preserves_previous_record',async()=>{
      await configure();await click('#initial-save');await click('#accept-actual');await click('#setup-confirm');
      await waitFor(async()=>(await textOf('#initial-saved')).includes('175.430'),'first record');const previous=await textOf('#initial-saved');
      await state({positions:[2048,2400,1684,2250,2496,3150],options:{initial_save_failure:true}});await pause(700);
      await click('#initial-save');await click('#accept-actual');await click('#setup-confirm');
      await waitFor(async()=>(await textOf('#toast')).includes('initial_save rejected'),'save failure visible');
      assert.equal(await textOf('#initial-saved'),previous);assert.equal(count(await events(),'initial_saved'),1);
    });
    await check('save_lost_reply_blocks_new_operations',async()=>{
      await configure({initial_save_lost_reply:true});await click('#initial-save');await click('#accept-actual');await click('#setup-confirm');
      await waitFor(async()=>(await textOf('#toast')).includes('未确认'),'save unknown');assert.equal(await disabled('#initial-save'),true);
      await click('#refresh');await waitFor(async()=>!(await disabled('#initial-save')),'save rechecked');assert.equal(count(await events(),'initial_save'),1);
    });
    await check('simulation_hardware_records_are_separate',async()=>{
      await configure();await click('#initial-save');await click('#accept-actual');await click('#setup-confirm');await waitFor(async()=>count(await events(),'initial_saved')===1,'sim save');
      await state({mode:'hardware',connected:false});await pause(700);assert.match(await textOf('#initial-saved'),/实机初始位置：尚未保存/);
      await state({mode:'simulation',connected:true});await waitFor(async()=>(await textOf('#initial-saved')).includes('175.430'),'sim record returns');assert.equal(count(await events(),'jog_start'),0);
    });
    await check('corrupt_load_and_wrong_convention_visible',async()=>{
      await configure({load_error:'已忽略无效或不匹配的初始位置记录；请在当前模式重新保存'});assert.match(await textOf('#initial-saved'),/已忽略无效/);
      await configure({saved:{simulation:{mode:'simulation',angle_convention:'old-raw-angle'}}});assert.match(await textOf('#initial-saved'),/不匹配，未采用/);
    });
    await check('legacy_backend_and_unsupported_firmware',async()=>{
      await configure({legacy_backend:true});assert.equal(await disabled('#range-enable'),true);assert.equal(await disabled('#initial-save'),true);assert.match(await textOf('#range-status'),/未提供/);
      await configure({wide_supported:false});assert.equal(await disabled('#range-enable'),true);assert.match(await textOf('#range-status'),/不支持大范围/);assert.equal(await disabled(positive),false);
    });
    await check('save_prompt_invalidated_by_session_change',async()=>{
      await configure();await click('#initial-save');await click('#accept-actual');await state({connected:false});
      await waitFor(()=>evaluate("!document.getElementById('setup-dialog').open"),'session loss closes prompt');assert.equal(count(await events(),'initial_save'),0);
    });
    await check('outside_narrow_requires_explicit_wide_enable',async()=>{
      await configure({outside_narrow:true});assert.equal(await disabled(positive),true);assert.equal(await disabled('#range-enable'),false);
      assert.match(await textOf('#range-status'),/超出原小范围/);await click('#range-enable');await screenshot('range-review');await click('#setup-cancel');
    });
    await check('serialized_jobs_complete_and_failed_job_visible',async()=>{
      await configure({jobs:true});await enableRange();await waitFor(async()=>await textOf('#range-badge')==='已启用','range job completes');
      await click('#initial-save');await click('#accept-actual');await click('#setup-confirm');await waitFor(async()=>(await textOf('#initial-saved')).includes('175.430'),'save job completes');
      await configure({jobs:true,job_failure:true});await enableRange();await waitFor(async()=>(await textOf('#toast')).includes('Offline job rejected'),'job failure');assert.equal(count(await events(),'manual_range_enable'),1);
    });
    await check('job_timeout_does_not_retry_or_unlock_motion',async()=>{
      await configure({jobs:true,job_pending:true});await enableRange();await waitFor(async()=>(await textOf('#toast')).includes('未确认'),'job timeout',8000);
      assert.equal(await disabled(positive),true);assert.equal(count(await events(),'manual_range_enable'),1);
    });
    await check('job_status_failure_is_uncertain_not_rejected',async()=>{
      await configure({jobs:true,job_read_failure:true});await enableRange();await waitFor(async()=>(await textOf('#toast')).includes('未确认'),'missing job outcome');
      assert.equal(await disabled(positive),true);assert.equal(await disabled('#initial-save'),true);assert.equal(count(await events(),'manual_range_enable'),1);
    });
    await check('idle_fault_can_disable_without_recovery',async()=>{
      await configure({wide:true});await fetch(base+'/fixture/terminal',{method:'POST',body:JSON.stringify({reason:'continuous_stall',fault:true})});
      await waitFor(()=>evaluate("document.getElementById('continuous-state').dataset.state==='fault'"),'fault shown');
      assert.equal(await disabled('#initial-save'),true);assert.equal(await disabled('#range-disable'),false);
      await click('#range-disable');await waitFor(async()=>count(await events(),'range_disabled')===1,'idle fault grant cleared');
      assert.equal(await evaluate("document.getElementById('continuous-state').dataset.state"),'fault');assert.equal(count(await events(),'jog_start'),0);
    });
    await check('changed_pose_revokes_actual_acceptance',async()=>{
      await configure();await click('#initial-save');await click('#accept-actual');
      assert.equal(await disabled('#setup-confirm'),false);await state({positions:[2044,2390,1694,2255,2496,3020]});
      await waitFor(async()=>(await textOf('#setup-values')).includes('30.059'),'new actual pose displayed');
      assert.equal(await checked('#accept-actual'),false,'Changed actual pose must revoke the previous acceptance');
      assert.equal(await disabled('#setup-confirm'),true);await click('#setup-cancel');assert.equal(count(await events(),'initial_save'),0);
    });
    await check('all_five_axes_both_directions_in_wide_mode',async()=>{
      for(const axis of ['base','shoulder','elbow','wrist','gripper'])for(const direction of [-1,1]){
        await configure({wide:true});const p=await mouseDown(`.jog-button[data-axis="${axis}"][data-sign="${direction}"]`);
        await waitFor(async()=>count(await events(),'jog_keepalive')>=2,'wide hold renews');await mouseUp(p);await stopped('wide_'+axis+'_'+direction);
        const event=(await events()).events.find(e=>e.action==='jog_start');assert.equal(event.axis,axis);assert.equal(event.direction,direction);
        assert.equal(count(await events(),'jog'),0);
      }
    });
    await check('mobile_factory_close_endpoint_and_save_dialog',async()=>{
      await send('Emulation.setDeviceMetricsOverride',{width:390,height:844,deviceScaleFactor:1,mobile:true});
      await configure({wide:true,positions:[2044,2385,1699,2255,2496,3150]});
      assert.equal(await textOf('#angle-gripper'),'186.86°');assert.equal(await evaluate('document.documentElement.scrollWidth <= innerWidth'),true);
      const layout=await evaluate("(()=>{const c=document.querySelector('.gripper-joint .joint-controls'),a=document.getElementById('angle-gripper'),b=c.lastElementChild;return {angle:a.getBoundingClientRect().right,button:b.getBoundingClientRect().left}})()");
      assert.ok(layout.angle<=layout.button,'Factory close display does not overlap hold control');
      await screenshot('initial-mobile');await click('#initial-save');await screenshot('initial-mobile-review');await click('#setup-cancel');
      await send('Emulation.setDeviceMetricsOverride',{width:1440,height:1050,deviceScaleFactor:1,mobile:false});
    });
    await screenshot('continuous-ready');
    await check('continuous_default_and_idle_cache_only',async()=>{
      await configure();await pause(750);
      assert.equal(await evaluate("document.getElementById('jog-mode')"),null);
      assert.equal(await evaluate("document.getElementById('step-setting')"),null);
      assert.match(await evaluate("document.querySelector('.joint-range').textContent"),/±2.8125°/);
      assert.equal((await events()).events.length,0,'Idle status polling never calls device actions');
    });
    await check('long_hold_survives_status_refresh',async()=>{
      await configure();const p=await mouseDown();await held();await pause(1400);
      const data=await events();assert.equal(data.active,true);assert.equal(count(data,'jog_stop'),0);
      assert.ok(count(data,'jog_keepalive')>=14);assert.equal(count(data,'lease_expired'),0);
      assert.equal(await evaluate(`document.querySelector(${JSON.stringify(positive)}).disabled`),false);
      assert.equal(await evaluate(`document.querySelector(${JSON.stringify(positive)}).getAttribute('aria-pressed')`),'true');
      await mouseUp(p);await stopped('long_hold_survives_status_refresh');
    });
    await check('click_without_physical_down_is_ignored',async()=>{
      await configure();await evaluate(`document.querySelector(${JSON.stringify(positive)}).click()`);await pause(180);
      assert.equal(count(await events(),'jog_start'),0);assert.equal(count(await events(),'jog'),0);
    });
    await check('right_button_is_ignored',async()=>{
      await configure();const p=await center(positive);
      await send('Input.dispatchMouseEvent',{type:'mousePressed',...p,button:'right',buttons:2,clickCount:1});
      await send('Input.dispatchMouseEvent',{type:'mouseReleased',...p,button:'right',buttons:0,clickCount:1});
      await pause(180);assert.equal(count(await events(),'jog_start'),0);assert.equal(count(await events(),'jog'),0);
    });
    await check('busy_gate_and_stopping_feedback',async()=>{
      await configure({stop_ms:450});const p=await mouseDown();await held();
      assert.equal(await evaluate("['refresh','check-path','execute','speed','geometry-import'].every(id=>document.getElementById(id).disabled)"),true);
      assert.equal(await evaluate("document.getElementById('stop').disabled"),false);
      assert.equal(await evaluate("document.querySelectorAll('.jog-button:not(:disabled)').length"),1);
      await screenshot('continuous-moving');await mouseUp(p);await pause(90);
      assert.equal(await evaluate("document.getElementById('continuous-state').dataset.state"),'stopping');
      assert.equal(await evaluate("[...document.querySelectorAll('.jog-button')].every(b=>b.disabled)"),true);
      await screenshot('continuous-stopping');await stopped('busy_gate_and_stopping_feedback');await inactiveUI();
    });
    await check('pointer_leave_and_reentry',async()=>{
      await configure();const p=await mouseDown();await held();
      await send('Input.dispatchMouseEvent',{type:'mouseMoved',x:p.x-80,y:p.y,button:'left',buttons:1});
      await stopped('pointer_leave_and_reentry');
      await send('Input.dispatchMouseEvent',{type:'mouseMoved',...p,button:'left',buttons:1});await pause(150);await mouseUp(p);
      assert.equal(count(await events(),'jog_start'),1);
    });
    await check('capture_loss',async()=>{
      await configure();const p=await mouseDown();await held();
      await evaluate(`(()=>{const b=document.querySelector(${JSON.stringify(positive)});for(let id=1;id<30;id++)if(b.hasPointerCapture(id))b.releasePointerCapture(id);})()`);
      await stopped('capture_loss');await mouseUp(p);
      assert.ok(inputEvents.some(e=>e.type==='lostpointercapture'&&e.trusted));
    });
    for(const [name,touchType] of [['touch_release','touchEnd'],['touch_cancel','touchCancel']])await check(name,async()=>{
      await configure();await send('Emulation.setTouchEmulationEnabled',{enabled:true,maxTouchPoints:2});const p=await center(positive);
      await send('Input.dispatchTouchEvent',{type:'touchStart',touchPoints:[{...p,id:1}]});await held();
      await send('Input.dispatchTouchEvent',{type:touchType,touchPoints:[]});await stopped(name);
      assert.ok(inputEvents.some(e=>e.type===(touchType==='touchCancel'?'pointercancel':'pointerup')&&e.trusted&&e.pointer_type==='touch'));
      await send('Emulation.setTouchEmulationEnabled',{enabled:false});
    });
    await check('touch_move_outside',async()=>{
      await configure();await send('Emulation.setTouchEmulationEnabled',{enabled:true,maxTouchPoints:2});const p=await center(positive);
      await send('Input.dispatchTouchEvent',{type:'touchStart',touchPoints:[{...p,id:1}]});await held();
      await send('Input.dispatchTouchEvent',{type:'touchMove',touchPoints:[{x:p.x-80,y:p.y,id:1}]});
      await stopped('touch_move_outside');await send('Input.dispatchTouchEvent',{type:'touchEnd',touchPoints:[]});
      await send('Emulation.setTouchEmulationEnabled',{enabled:false});
    });
    for(const [name,letter,code] of [['space_hold_repeat',' ','Space'],['enter_hold_repeat','Enter','Enter']])await check(name,async()=>{
      await configure();await focus();await key('keyDown',letter,code);await held();
      for(let i=0;i<4;i++)await key('keyDown',letter,code,{autoRepeat:true});
      assert.equal(count(await events(),'jog_start'),1);await key('keyUp',letter,code);await stopped(name);
      assert.equal(count(await events(),'jog'),0,'No synthesized discrete click');
    });
    await check('unrelated_keyup_does_not_release',async()=>{
      await configure();await focus();await key('keyDown',' ','Space');await held();
      await key('keyDown','Enter','Enter');await key('keyUp','Enter','Enter');await pause(120);
      assert.equal(count(await events(),'jog_stop'),0);assert.equal(count(await events(),'jog_start'),1);
      await key('keyUp',' ','Space');await stopped('unrelated_keyup_does_not_release');
    });
    await check('keyboard_focus_loss',async()=>{
      await configure();await focus();await key('keyDown',' ','Space');await held();
      await key('keyDown','Tab','Tab');await key('keyUp','Tab','Tab');await stopped('keyboard_focus_loss');await key('keyUp',' ','Space');
    });
    await check('escape',async()=>{
      await configure();const p=await mouseDown();await held();await key('keyDown','Escape','Escape');await key('keyUp','Escape','Escape');
      await stopped('escape');assert.equal(count(await events(),'stop'),1);await mouseUp(p);
    });
    await check('window_blur_and_hidden_page',async()=>{
      await configure();const p=await mouseDown();await held();const restore=await switchAway();
      try{await waitFor(()=>evaluate('document.hidden'),'background page becomes hidden');await stopped('window_blur_and_hidden_page');
        assert.ok(inputEvents.some(e=>e.type==='blur'&&e.trusted));assert.ok(inputEvents.some(e=>e.type==='visibilitychange'&&e.trusted&&e.hidden));
      }finally{await restore();await mouseUp(p);}
    });
    await check('pagehide_navigation',async()=>{
      await configure();const p=await mouseDown();await held();await send('Page.navigate',{url:base+'/index.html?after-navigation'});
      await stopped('pagehide_navigation');
      const persisted=await evaluate("JSON.parse(sessionStorage.getItem('continuous-input-events')||'[]')");
      assert.ok(persisted.some(e=>e.type==='pagehide'&&e.trusted));inputEvents.push(...persisted);await mouseUp(p);
    });
    await check('release_before_start_ack_no_resurrection',async()=>{
      await configure({start_ack_ms:550,activation_ms:250});const p=await mouseDown();await pause(25);await mouseUp(p);
      await stopped('release_before_start_ack_no_resurrection');await inactiveUI();
      assert.equal(count(await events(),'motion_started'),0);assert.equal(count(await events(),'jog_keepalive'),0);
    });
    await check('late_keepalive_ack_no_resurrection',async()=>{
      await configure({keepalive_ack_ms:500});const p=await mouseDown();
      await waitFor(async()=>count(await events(),'jog_keepalive')===1,'keepalive in flight');await mouseUp(p);
      await stopped('late_keepalive_ack_no_resurrection');
    });
    await check('keepalive_failure_cancels_without_retry',async()=>{
      await configure({keepalive_failure:true});const p=await mouseDown();await stopped('keepalive_failure_cancels_without_retry');await mouseUp(p);
    });
    await check('stop_failure_shows_unknown_until_status',async()=>{
      await configure({stop_failure:true,status_delay_ms:400});const p=await mouseDown();await held();await mouseUp(p);await pause(100);
      assert.equal(await evaluate("document.getElementById('continuous-state').dataset.state"),'unknown');
      await stopped('stop_failure_shows_unknown_until_status');
      assert.ok(count(await events(),'lease_expired')>=1);
    });
    await check('stale_status_cannot_unlock_stopping',async()=>{
      await configure({status_delay_ms:450,stop_ms:350});
      await waitFor(async()=>count(await events(),'status_snapshot')>=1,'idle status snapshot in flight');
      const p=await mouseDown();await pause(20);await mouseUp(p);await pause(160);
      assert.equal(await evaluate("[...document.querySelectorAll('.jog-button')].every(b=>b.disabled)"),true);
      await stopped('stale_status_cannot_unlock_stopping');await inactiveUI();
    });
    await check('rejected_start_is_not_motion',async()=>{
      await configure({start_rejected:true});const p=await mouseDown();await stopped('rejected_start_is_not_motion');await mouseUp(p);
      assert.equal(count(await events(),'motion_started'),0);assert.equal(count(await events(),'jog_keepalive'),0);
    });
    for(const [name,reason,fault] of [['boundary','continuous_boundary',false],['watchdog','continuous_watchdog',false],['fault','continuous_stall',true]])await check('terminal_'+name,async()=>{
      await configure();const p=await mouseDown();await held();
      await fetch(base+'/fixture/terminal',{method:'POST',body:JSON.stringify({reason,fault})});await stopped('terminal_'+name);
      await waitFor(()=>evaluate(`document.getElementById('continuous-state').dataset.state===${JSON.stringify(fault?'fault':'boundary')}`),'terminal status label');
      if(fault)await screenshot('continuous-fault');await mouseUp(p);
    });
    await check('global_stop_remains_available',async()=>{
      await configure();await focus();await key('keyDown',' ','Space');await held();const p=await mouseDown('#stop');await mouseUp(p);
      await stopped('global_stop_remains_available');assert.equal(count(await events(),'stop'),1);await key('keyUp',' ','Space');
    });
    await check('session_end_cancels_renewal',async()=>{
      await configure();await focus();await key('keyDown',' ','Space');await held();const p=await mouseDown('#end');await mouseUp(p);
      await stopped('session_end_cancels_renewal');assert.equal(count(await events(),'end'),1);await key('keyUp',' ','Space');
    });
    await check('unsupported_firmware_has_no_motion_fallback',async()=>{
      await configure({supported:false});
      assert.match(await textOf('#joint-instructions'),/不支持持续控制/);
      assert.equal(await disabled(positive),true);
      const p=await mouseDown();await mouseUp(p);await pause(300);
      assert.equal(count(await events(),'jog'),0);assert.equal(count(await events(),'jog_start'),0);
    });
    await check('unknown_capability_is_not_reported_as_unsupported',async()=>{
      await configure({supported:false,wide_supported:false,capabilities_known:false});
      assert.match(await evaluate("document.getElementById('range-status').textContent"),/尚未读取固件能力/);
      assert.match(await evaluate("document.getElementById('joint-instructions').textContent"),/尚未识别固件能力/);
      assert.equal(await evaluate("document.getElementById('range-enable').disabled"),true);
    });
    await check('manual_offset_warning_is_visible_without_disabling_controls',async()=>{
      await configure({firmware:'roarm-servo-console-0.3.7',motion_warning:'手动操作中，位置偏差将在结束时统一核对：ID 14 偏差 -6 tick。'});
      assert.equal(await evaluate("document.getElementById('motion-warning').hidden"),false);
      assert.match(await evaluate("document.getElementById('motion-warning').textContent"),/ID 14/);
      assert.equal(await evaluate("document.querySelector('.jog-button').disabled"),false);
      await screenshot('session-offset-warning');
    });
    await check('discrete_controls_are_absent',async()=>{
      await configure();
      assert.equal(await evaluate("document.querySelector('#jog-mode, #step, #step-setting')"),null);
      assert.match(await textOf('#joint-mode-caption'),/按住移动/);
    });
    await check('capability_change_never_synthesizes_discrete_step',async()=>{
      await configure();await focus();await key('keyDown',' ','Space');await held();
      await fetch(base+'/fixture/capability',{method:'POST',body:JSON.stringify({supported:false})});
      await stopped('capability_change_never_synthesizes_discrete_step');
      assert.equal(await disabled(positive),true);
      await key('keyUp',' ','Space');await pause(150);assert.equal(count(await events(),'jog'),0);
    });
    await check('manual_fault_recovery_requires_explicit_confirmation',async()=>{
      const issue={code:'position_changed_while_holding',title:'当前位置保持偏差',detail:'Offline fixture',can_recover_manual_hold:true,can_recover_startup_hold:false,deviations:[]};
      await configure({mode:'hardware',connected:false,fault:true,control_issue:issue,firmware:'roarm-servo-console-0.3.8'});
      assert.equal(await disabled('#begin'),false);
      assert.equal(await evaluate("document.getElementById('recover-hold').hidden"),false);
      await click('#recover-hold');await click('#confirm-cancel');
      assert.equal(count(await events(),'begin'),0);
      await click('#recover-hold');await click('#confirm-ok');assert.equal(count(await events(),'begin'),0);
      await click('#workspace-clear');await click('#stop-ready');await click('#confirm-ok');assert.equal(count(await events(),'begin'),0);
      await click('#allow-hold');await click('#confirm-ok');
      await waitFor(async()=>count(await events(),'begin')===1,'explicit recovery submitted');
      const flags=(await events()).events.find(e=>e.action==='recovery_flags');
      assert.equal(flags.recover_manual_hold,true);assert.equal(flags.allow_hold,true);
      await waitFor(async()=>await disabled('#begin'),'new session established');
      assert.equal(count(await events(),'jog_start'),0);await screenshot('manual-recovery-ready');
    });
    await check('all_axes_and_directions',async()=>{
      for(const axis of ['base','shoulder','elbow','wrist','gripper'])for(const direction of [-1,1]){
        await configure();const p=await mouseDown(`.jog-button[data-axis="${axis}"][data-sign="${direction}"]`);
        await waitFor(async()=>count(await events(),'jog_start')===1,'axis start');await mouseUp(p);await stopped(axis+'_'+direction);
        const event=(await events()).events.find(e=>e.action==='jog_start');assert.equal(event.axis,axis);assert.equal(event.direction,direction);
      }
    });
    await check('mobile_layout_and_touch_hold',async()=>{
      await send('Emulation.setDeviceMetricsOverride',{width:390,height:844,deviceScaleFactor:1,mobile:true});await send('Emulation.setTouchEmulationEnabled',{enabled:true,maxTouchPoints:2});
      await configure();await evaluate(`document.querySelector(${JSON.stringify(positive)}).scrollIntoView({block:'center'})`);
      assert.equal(await evaluate('document.documentElement.scrollWidth <= innerWidth'),true);
      const p=await center(positive);await send('Input.dispatchTouchEvent',{type:'touchStart',touchPoints:[{...p,id:1}]});await held();
      await send('Input.dispatchTouchEvent',{type:'touchEnd',touchPoints:[]});await stopped('mobile_layout_and_touch_hold');await screenshot('continuous-mobile');
    });
  }
  assert.deepEqual(errors,[]);
  await fs.writeFile(path.join(evidence,baseline?'baseline-checks.json':'browser-checks.json'),JSON.stringify({result:'PASS',fake_hardware:true,browser:await send('Browser.getVersion'),checks,javascript_errors:errors,network_failures:networkFailures,cases:evidenceCases},null,2));
}catch(error){
  const current=base?await events().catch(()=>null):null;
  await fs.writeFile(path.join(evidence,baseline?'baseline-checks.json':'browser-checks.json'),JSON.stringify({result:'FAIL',fake_hardware:true,checks,error:error.message,javascript_errors:errors,network_failures:networkFailures,current,input_events:inputEvents,cases:evidenceCases},null,2));
  if(!baseline&&socket?.readyState===WebSocket.OPEN)await screenshot('failed-case').catch(()=>{});
  console.error(error.message);process.exitCode=1;
}finally{
  if(socket?.readyState===WebSocket.OPEN){try{await send('Browser.close');}catch{}socket.close();}
  if(chrome&&!chrome.killed)chrome.kill();
  fixture.kill();
  await pause(250);
  // This directory was created by this run beneath the owned evidence folder.
  if(path.dirname(profile)===evidence)await fs.rm(profile,{recursive:true,force:true,maxRetries:5,retryDelay:100}).catch(()=>{});
}

