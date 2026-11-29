import fs from 'node:fs/promises';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {spawn} from 'node:child_process';
import assert from 'node:assert/strict';

const root=path.dirname(fileURLToPath(import.meta.url));
const observed=process.argv.includes('--observed-start');
const arrival=process.argv.includes('--arrival-residual');
const health=process.argv.includes('--health-pulse');
const failed=health||process.argv.includes('--field-failure');
const waiting=process.argv.includes('--waiting-power'),label=observed?'observed-range-product':health?'health-snapshot-product':arrival?'startup-arrival-product':failed?'field-fault-product':waiting?'startup-waiting-product':'startup-product';
const profile=await fs.mkdtemp(path.join(root,'product-browser-'));
const pause=ms=>new Promise(resolve=>setTimeout(resolve,ms));
const fixture=spawn('D:/orbbec-gemini2/.venv/Scripts/python.exe',['-X','utf8','-B',path.join(root,'serve_startup_fixture.py'),...(observed?['--observed-start']:health?['--health-pulse']:waiting?['--waiting-power']:failed?['--field-failure']:arrival?['--arrival-residual']:[])],{windowsHide:true,stdio:['ignore','pipe','pipe']});
let chrome,socket,base,sequence=0;
const pending=new Map(),errors=[],checks=[];
function send(method,params={}){return new Promise((resolve,reject)=>{const id=++sequence;const timer=setTimeout(()=>{pending.delete(id);reject(new Error('CDP timeout: '+method));},8000);pending.set(id,{resolve:value=>{clearTimeout(timer);resolve(value);},reject:error=>{clearTimeout(timer);reject(error);}});socket.send(JSON.stringify({id,method,params}));});}
async function evaluate(expression){const r=await send('Runtime.evaluate',{expression,returnByValue:true,awaitPromise:true});if(r.exceptionDetails)throw new Error('Browser evaluation failed');return r.result.value;}
async function waitFor(fn,label,timeout=5000){const end=Date.now()+timeout;while(Date.now()<end){if(await fn())return;await pause(40);}throw new Error('Timed out: '+label);}
async function state(){return (await(await fetch(base+'/api/status')).json()).result.control;}
async function point(selector){return evaluate(`(()=>{const e=document.querySelector(${JSON.stringify(selector)});e.scrollIntoView({block:'center'});const r=e.getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2};})()`);}
async function down(selector){const p=await point(selector);await send('Input.dispatchMouseEvent',{type:'mouseMoved',...p});await send('Input.dispatchMouseEvent',{type:'mousePressed',...p,button:'left',buttons:1,clickCount:1});return p;}
async function up(p){await send('Input.dispatchMouseEvent',{type:'mouseReleased',...p,button:'left',buttons:0,clickCount:1});}
async function click(selector){await up(await down(selector));}
async function ready(){await waitFor(()=>evaluate("!!document.querySelector('.jog-button') && !document.querySelector('.jog-button').disabled"),'joint controls ready');}
try{
  const port=await new Promise((resolve,reject)=>{let output='';const timer=setTimeout(()=>reject(new Error('Production fixture startup timeout')),8000);fixture.stdout.on('data',data=>{output+=data;try{const value=JSON.parse(output.split('\n')[0]);clearTimeout(timer);resolve(value.port);}catch{}});fixture.once('exit',()=>reject(new Error('Fixture exited before readiness')));});
  assert.notEqual(port,8766);base='http://127.0.0.1:'+port;
  chrome=spawn('C:/Program Files/Google/Chrome/Application/chrome.exe',['--headless=new','--remote-debugging-port=0','--user-data-dir='+profile,'--no-first-run','--no-default-browser-check','--disable-background-networking','--disable-extensions','--disable-sync','about:blank'],{windowsHide:true,stdio:'ignore'});
  let debugPort;
  await waitFor(async()=>{try{debugPort=Number((await fs.readFile(path.join(profile,'DevToolsActivePort'),'utf8')).split('\n')[0]);return !!debugPort;}catch{return false;}},'browser startup',10000);
  const pages=await(await fetch(`http://127.0.0.1:${debugPort}/json/list`)).json();
  socket=new WebSocket(pages.find(p=>p.type==='page').webSocketDebuggerUrl);
  await new Promise((resolve,reject)=>{socket.onopen=resolve;socket.onerror=reject;});
  socket.onmessage=event=>{const data=JSON.parse(event.data);if(data.id){const task=pending.get(data.id);pending.delete(data.id);if(task)data.error?task.reject(new Error(data.error.message)):task.resolve(data.result);}else if(data.method==='Runtime.exceptionThrown')errors.push(data.params.exceptionDetails.text);};
  await send('Page.enable');await send('Runtime.enable');await send('Network.enable');
  await send('Network.setBlockedURLs',{urls:['http://127.0.0.1:8766/*','http://localhost:8766/*']});
  await send('Emulation.setDeviceMetricsOverride',{width:1440,height:1050,deviceScaleFactor:1,mobile:false});
  await send('Page.navigate',{url:base+'/'});
  await waitFor(()=>evaluate("!!document.querySelector('.jog-button') && document.getElementById('footer-status')?.textContent.includes('1.0.13') && !document.getElementById('begin').disabled"),'begin ready');
  await click('#refresh');
  await waitFor(async()=>arrival?(await state()).startup_home?.phase==='complete':failed?(await state()).control_issue?.can_recover_manual_hold:waiting?(await state()).startup_home?.phase==='waiting_power':Boolean((await state()).startup_home?.active),'native startup active',8000);
  assert.equal((await state()).connected,false);
  assert.equal((await state()).startup_home.matches_reference,false);
  await waitFor(()=>evaluate("document.getElementById('startup-home-status').textContent.includes('与电脑端参考记录不同')"),'reference mismatch visible');
  const text=await evaluate("document.getElementById('startup-home-status').textContent");
  assert.ok(text.includes('2522')&&text.includes('板端目标已固化'));
  assert.equal(await evaluate("document.getElementById('initial-save').textContent"),'保存当前电脑端参考姿态');
  checks.push('production_native_profile_and_pc_reference_mismatch_visible');
  assert.equal(await evaluate("document.getElementById('step')"),null);
  assert.equal(await evaluate("document.getElementById('jog-mode')"),null);
  checks.push('continuous_only_controls_preserved');
  if(arrival){
    const completed=await state();
    assert.equal(completed.state,'ready');
    assert.deepEqual(completed.startup_home.residuals,[0,5,-4,8,2,0]);
    assert.equal(completed.startup_home.target_writes,1);
    assert.equal(completed.startup_home.stop_writes,0);
    assert.ok((await evaluate("document.getElementById('startup-home-status').textContent")).includes('ID 14 = 8'));
    checks.push('exact_six_goal_registers_plus_stable_eight_tick_arrival_visible');
  }else if(failed){
    const fault=await state();
    assert.equal(fault.control_issue.title,'已停稳，回位未完成');
    assert.ok(fault.control_issue.detail.includes('ID '));
    if(health){
      assert.equal(fault.startup_home.diagnostic.health_check,'voltage_low');
      assert.equal(fault.startup_home.diagnostic.fault_sample.voltage_decivolts,99);
      assert.ok(fault.control_issue.detail.includes('当时读数 99'));
      const text=await evaluate("document.getElementById('startup-home-status').textContent");
      assert.ok(text.includes('当时读数 99') && text.includes('ID 13'));
      assert.ok(text.includes('主板启动后'));
      const shot=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:true});
      await fs.writeFile(path.join(root,'health-snapshot-fault.png'),Buffer.from(shot.data,'base64'));
      checks.push('original_99_decivolt_fault_visible_after_healthy_cleanup');
    }else{
      assert.deepEqual(fault.startup_home.residuals,[-3,280,-289,11,5,-2]);
      assert.ok((await evaluate("document.getElementById('startup-home-status').textContent")).includes('ID 12 = 280'));
    }
    assert.equal(fault.startup_home.stop_verified,true);
    assert.equal(fault.startup_home.phase,'fault');
    checks.push('stationary_fault_diagnostic_and_explicit_recovery');
    await click('[data-close="diagnostic-dialog"]');
  }else{
  assert.equal(await evaluate("document.getElementById('diagnostic-stop').disabled"),false);
  await click('#diagnostic-stop');
  await waitFor(async()=>(await state()).startup_home.phase==='stopped','verified native stop',8000);
  const stopped=await state();
  assert.equal(stopped.startup_home.stop_verified,true);
  assert.equal(stopped.startup_home.target_writes,waiting?0:1);
  assert.equal(stopped.startup_home.stop_writes,waiting?0:1);
  assert.equal(stopped.connected,false);if(!waiting)assert.equal(stopped.torque_enabled,true);
  checks.push('stop_button_without_manual_session_waits_for_real_firmware_stillness');
  await click('[data-close="diagnostic-dialog"]');
  await pause(600);await click('#refresh');
  await waitFor(async()=>!(await state()).busy,'final readonly check');
  assert.equal((await state()).startup_home.target_writes,waiting?0:1);
  checks.push('readonly_refresh_does_not_repeat_full_target');
  await waitFor(()=>evaluate("document.getElementById('diagnostic-dialog').open"),'readonly results open');
  await click('[data-close="diagnostic-dialog"]');
  }
  if(!waiting&&!arrival){
    await waitFor(()=>evaluate("!document.getElementById('begin').disabled"),'manual takeover reachable');
    await click('#begin');
    await waitFor(()=>evaluate("document.getElementById('confirm-dialog').open"),'takeover confirmation');
    await click('#workspace-clear');await click('#stop-ready');if(failed)await click('#allow-hold');await click('#confirm-ok');
    await waitFor(async()=>Boolean((await state()).session_id),'explicit manual takeover');
    await waitFor(()=>evaluate("!document.getElementById('range-enable').disabled"),'range available');
    await click('#range-enable');
    if(observed){
      const text=await evaluate("document.getElementById('setup-note').textContent");
      assert.ok(text.includes('本机静止实测端点')&&text.includes('949/3151'));
      assert.deepEqual((await state()).manual_range.shoulder_pair_endpoints,[[949,3151],[3071,1029]]);
      const shot=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:true});
      await fs.writeFile(path.join(root,'observed-range-dialog.png'),Buffer.from(shot.data,'base64'));
      checks.push('observed_candidate_range_note_and_actual_shoulder_pair_endpoints');
    }
    await click('#range-reviewed');await click('#range-workspace-clear');await click('#range-stop-ready');
    await click('#setup-confirm');
    await waitFor(async()=>(await state()).manual_range.enabled,'manual range after verified startup stop');
    const taken=await state();assert.equal(taken.startup_home.target_writes,1);assert.equal(taken.startup_home.stop_writes,1);
    assert.deepEqual(taken.startup_home.profile.positions,[2044,2009,2087,2080,2562,2522]);
    if(health){
      assert.equal(taken.startup_home.diagnostic.fault_sample.voltage_decivolts,99);
      assert.ok((await evaluate("document.getElementById('startup-home-status').textContent")).includes('当时读数 99'));
      checks.push('first_fault_still_visible_after_explicit_manual_takeover');
    }
    checks.push('verified_stop_explicit_user_takeover_and_range_without_home_retry');
    await waitFor(()=>evaluate("!document.querySelector('.jog-button[data-axis=\"shoulder\"][data-sign=\"1\"]').disabled"),'manual direction available');
    const held=await down('.jog-button[data-axis="shoulder"][data-sign="1"]');
    await waitFor(async()=>(await state()).continuous.active,'manual press active');
    await pause(450);await up(held);
    await waitFor(async()=>!(await state()).busy&&!(await state()).continuous.active,'manual release verified');
    assert.equal((await state()).connected,true);
    checks.push('manual_full_endpoint_press_release_after_takeover');
    if(observed){
      await click('#range-disable');
      await waitFor(async()=>!(await state()).manual_range.enabled && !(await state()).busy,'range exit');
      await waitFor(()=>evaluate("!document.getElementById('saved-home').disabled"),'explicit saved home ready');
      await click('#saved-home');
      await waitFor(()=>evaluate("document.getElementById('confirm-dialog').open"),'saved home confirmation');
      const description=await evaluate("document.getElementById('confirm-description').textContent");
      assert.ok(description.includes('六只舵机')&&description.includes('2522'));
      await click('#confirm-cancel');
      const before=(await state()).startup_home.request_id;
      await click('#saved-home');await click('#workspace-clear');await click('#stop-ready');await click('#confirm-ok');
      await waitFor(async()=>(await state()).startup_home.trigger==='requested' && (await state()).startup_home.target_writes===1,'requested full target active');
      const requested=await state();assert.equal(requested.startup_home.request_id,before+1);
      assert.ok(requested.startup_home.previous_diagnostic);
      await click('#stop');
      await waitFor(async()=>!(await state()).session_id && !(await state()).busy,'requested stop releases session',8000);
      const stopped=await state();assert.equal(stopped.startup_home.stop_verified,true);
      assert.equal(stopped.startup_home.stop_writes,1);assert.equal(stopped.startup_home.target_writes,1);
      await waitFor(()=>evaluate("!document.getElementById('begin').disabled"),'manual begin available after requested stop');
      checks.push('explicit_six_target_confirmation_cancel_submit_and_stop_releases_control');
    }

  }else if(waiting){
    assert.notEqual((await state()).state,'ready');
    assert.equal((await state()).motion_ready,false);
    checks.push('unpowered_cancel_does_not_claim_ready');
  }
  const shot=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:true});
  await fs.writeFile(path.join(root,label+'-integration.png'),Buffer.from(shot.data,'base64'));
  assert.deepEqual(errors,[]);
  await fs.writeFile(path.join(root,label+'-integration.json'),JSON.stringify({passed:true,hardware_access:false,production_http_backend:true,checks,browser_errors:errors},null,2));
  console.log(JSON.stringify({passed:true,checks,hardware_access:false}));
}catch(error){await fs.writeFile(path.join(root,label+'-integration.json'),JSON.stringify({passed:false,error:String(error),checks,browser_errors:errors,control:base?await state():null},null,2));throw error;}
finally{
  if(socket?.readyState===1){try{await send('Browser.close');}catch{}}
  socket?.close();
  if(base){try{const info=(await(await fetch(base+'/api/bootstrap')).json()).result;await fetch(base+'/api/shutdown',{method:'POST',headers:{'Content-Type':'application/json','X-Arm-Token':info.token},body:'{}'});}catch{}}
  if(fixture.exitCode===null){await Promise.race([new Promise(resolve=>fixture.once('exit',resolve)),pause(3000)]);if(fixture.exitCode===null)fixture.kill();}
  if(chrome&&chrome.exitCode===null)chrome.kill();
}
