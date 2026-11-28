import fs from 'node:fs/promises';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {spawn} from 'node:child_process';
import assert from 'node:assert/strict';

const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
const evidence=path.join(root,'evidence/continuous-ui');
const baseline=process.argv.includes('--baseline');
const pause=ms=>new Promise(resolve=>setTimeout(resolve,ms));
await fs.mkdir(evidence,{recursive:true});
const profile=await fs.mkdtemp(path.join(evidence,'browser-'));
const python=process.env.ARM_TEST_PYTHON||'D:/orbbec-gemini2/.venv/Scripts/python.exe';
const chromeCandidates=[process.env.ARM_TEST_CHROME,'C:/Program Files/Google/Chrome/Application/chrome.exe','C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe'].filter(Boolean);
let chromePath;
for(const candidate of chromeCandidates){try{await fs.access(candidate);chromePath=candidate;break;}catch{}}
assert.ok(chromePath,'No headless browser executable found');
const fixture=spawn(python,[path.join(root,'tests/serve_continuous_fixture.py')],{windowsHide:true,stdio:['ignore','pipe','pipe']});
let chrome,socket,base,debugPort,sequence=0,inputEvents=[];
const pending=new Map(),errors=[],checks=[],evidenceCases=[];
function send(method,params={}){return new Promise((resolve,reject)=>{const id=++sequence;const timer=setTimeout(()=>{pending.delete(id);reject(new Error('CDP timeout: '+method));},8000);pending.set(id,{resolve:value=>{clearTimeout(timer);resolve(value);},reject:error=>{clearTimeout(timer);reject(error);}});socket.send(JSON.stringify({id,method,params}));});}
async function evaluate(expression){const result=await send('Runtime.evaluate',{expression,returnByValue:true,awaitPromise:true});if(result.exceptionDetails)throw new Error('Browser evaluation failed');return result.result.value;}
async function waitFor(predicate,label,timeout=3500){const end=Date.now()+timeout;while(Date.now()<end){if(await predicate())return;await pause(30);}throw new Error('Timed out: '+label);}
const events=async()=>await(await fetch(base+'/fixture/events')).json();
const count=(data,action)=>data.events.filter(e=>e.action===action).length;
async function configure(options={}){
  await fetch(base+'/fixture/config',{method:'POST',body:JSON.stringify(options)});
  await send('Page.navigate',{url:base+'/'});
  await waitFor(()=>evaluate("!!document.querySelector('.jog-button') && !document.querySelector('.jog-button').disabled"),'UI ready');
  await evaluate("sessionStorage.removeItem('continuous-input-events')");
}
async function center(selector){return evaluate(`(()=>{const b=document.querySelector(${JSON.stringify(selector)});const r=b.getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2};})()`);}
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
async function screenshot(name){const result=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:true});await fs.writeFile(path.join(evidence,name+'.png'),Buffer.from(result.data,'base64'));}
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
  socket.onmessage=event=>{const data=JSON.parse(event.data);if(data.id){const task=pending.get(data.id);pending.delete(data.id);if(task)data.error?task.reject(new Error(data.error.message)):task.resolve(data.result);}else if(data.method==='Runtime.exceptionThrown')errors.push(data.params.exceptionDetails.text);else if(data.method==='Runtime.bindingCalled')inputEvents.push(JSON.parse(data.params.payload));};
  await send('Page.enable');await send('Runtime.enable');
  await send('Runtime.addBinding',{name:'__continuousInputEvidence'});
  await send('Page.addScriptToEvaluateOnNewDocument',{source:`for(const type of ['pointerdown','pointerup','pointercancel','pointerleave','lostpointercapture','keydown','keyup','click','blur','visibilitychange','pagehide']) window.addEventListener(type,event=>{if(type==='pointerleave'&&!event.target?.matches?.('.jog-button'))return;const value={type:event.type,trusted:event.isTrusted,key:event.key,pointer_type:event.pointerType,hidden:document.hidden,target:event.target?.id||event.target?.tagName||'window'};sessionStorage.setItem('continuous-input-events',JSON.stringify([...JSON.parse(sessionStorage.getItem('continuous-input-events')||'[]'),value].slice(-100)));__continuousInputEvidence(JSON.stringify(value));},true);`});
  await send('Network.enable');
  await send('Network.setBlockedURLs',{urls:['http://127.0.0.1:8766/*','http://localhost:8766/*']});
  await send('Emulation.setDeviceMetricsOverride',{width:1440,height:1050,deviceScaleFactor:1,mobile:false});
  await check('pointer_hold_release',async()=>{await configure();const p=await mouseDown();await held();await mouseUp(p);await stopped('pointer_hold_release');});
  if(!baseline){
    await screenshot('continuous-ready');
    await check('continuous_default_and_idle_cache_only',async()=>{
      await configure();await pause(750);
      assert.equal(await evaluate("document.getElementById('jog-mode').value"),'continuous');
      assert.equal(await evaluate("document.getElementById('step-setting').hidden"),true);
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
      assert.equal(await evaluate("['refresh','check-path','execute','speed','jog-mode','geometry-import'].every(id=>document.getElementById(id).disabled)"),true);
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
    await check('old_firmware_discrete_fallback',async()=>{
      await configure({supported:false});assert.equal(await evaluate("document.getElementById('jog-mode').value"),'discrete');
      assert.match(await evaluate("document.getElementById('joint-instructions').textContent"),/未提供持续控制/);
      assert.equal(await evaluate("document.getElementById('step-setting').hidden"),false);
      const p=await mouseDown();await pause(300);assert.equal(count(await events(),'jog'),0);await mouseUp(p);
      await waitFor(async()=>count(await events(),'jog')===1,'one legacy discrete step');
      await pause(300);assert.equal(count(await events(),'jog_start'),0);assert.equal(count(await events(),'jog'),1);await screenshot('legacy-discrete');
    });
    await check('optional_discrete_mode',async()=>{
      await configure();await focus('#jog-mode');await key('keyDown','ArrowDown','ArrowDown',{windowsVirtualKeyCode:40,nativeVirtualKeyCode:40});await key('keyUp','ArrowDown','ArrowDown',{windowsVirtualKeyCode:40,nativeVirtualKeyCode:40});
      assert.equal(await evaluate("document.getElementById('jog-mode').value"),'discrete');const p=await mouseDown();await mouseUp(p);
      await waitFor(async()=>count(await events(),'jog')===1,'chosen discrete step');assert.equal(count(await events(),'jog_start'),0);
    });
    await check('capability_change_never_synthesizes_discrete_step',async()=>{
      await configure();await focus();await key('keyDown',' ','Space');await held();
      await fetch(base+'/fixture/capability',{method:'POST',body:JSON.stringify({supported:false})});
      await stopped('capability_change_never_synthesizes_discrete_step');await inactiveUI();
      assert.equal(await evaluate("document.getElementById('jog-mode').value"),'discrete');
      await key('keyUp',' ','Space');await pause(150);assert.equal(count(await events(),'jog'),0);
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
  await fs.writeFile(path.join(evidence,baseline?'baseline-checks.json':'browser-checks.json'),JSON.stringify({result:'PASS',fake_hardware:true,checks,javascript_errors:errors,cases:evidenceCases},null,2));
}catch(error){
  const current=base?await events().catch(()=>null):null;
  await fs.writeFile(path.join(evidence,baseline?'baseline-checks.json':'browser-checks.json'),JSON.stringify({result:'FAIL',fake_hardware:true,checks,error:error.message,javascript_errors:errors,current,input_events:inputEvents,cases:evidenceCases},null,2));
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
