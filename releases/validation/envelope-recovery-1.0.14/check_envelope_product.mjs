import fs from 'node:fs/promises';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {spawn} from 'node:child_process';
import assert from 'node:assert/strict';

const root=path.dirname(fileURLToPath(import.meta.url));
const old=process.argv.includes('--old-board');
const profile=await fs.mkdtemp(path.join(root,'product-browser-'));
const pause=ms=>new Promise(resolve=>setTimeout(resolve,ms));
const fixture=spawn('D:/orbbec-gemini2/.venv/Scripts/python.exe',['-X','utf8','-B',path.join(root,'serve_startup_fixture.py'),'--envelope-failure',...(old?['--old-board']:[])],{windowsHide:true,stdio:['ignore','pipe','pipe']});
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
  await waitFor(()=>evaluate("!!document.querySelector('.jog-button') && document.getElementById('footer-status')?.textContent.includes('1.0.14') && !document.getElementById('begin').disabled"),'begin ready');
  await click('#refresh');
  await waitFor(async()=>(await state()).control_issue?.code==='observed_envelope_exceeded','field fault visible');
  assert.equal((await state()).control_issue.code,'observed_envelope_exceeded');
  await waitFor(()=>evaluate("document.getElementById('diagnostic-dialog').open"),'diagnostic modal');
  await click('[data-close="diagnostic-dialog"]');
  await waitFor(()=>evaluate("!document.getElementById('begin').disabled"),'begin enabled after diagnostic');
  const faultShot=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:true});
  await fs.writeFile(path.join(root,old?'old-envelope-fault.png':'envelope-fault.png'),Buffer.from(faultShot.data,'base64'));
  if(old){
    assert.equal((await state()).control_issue.can_recover_manual_hold,false);
    assert.equal(await evaluate("document.getElementById('recover-hold').hidden"),true);
    assert.ok((await state()).control_issue.detail.includes('0.3.14'));
    await click('#begin');await click('#workspace-clear');await click('#stop-ready');await click('#confirm-ok');
    await waitFor(()=>evaluate("document.getElementById('toast').textContent.includes('0.3.14')"),'old board upgrade error');
    assert.equal((await state()).connected,false);
    assert.equal((await state()).motion_ready,false);
    checks.push('real_0313_fault_upgrade_required_no_recovery_or_motion');
  }else{
  const before=JSON.stringify((await state()).servo_feedback);
  await click('#begin');
  await waitFor(()=>evaluate("document.getElementById('confirm-dialog').open"),'one recovery and range confirmation');
  assert.ok((await evaluate("document.getElementById('confirm-description').textContent")).includes('五轴'));
  await click('#confirm-cancel');
  assert.equal((await state()).connected,false);
  assert.equal(JSON.stringify((await state()).servo_feedback),before);
  checks.push('exact_field_fault_recoverable_and_cancel_has_no_mutation');
  await click('#begin');await click('#workspace-clear');await click('#stop-ready');await click('#allow-hold');await click('#confirm-ok');
  await ready();
  assert.equal((await state()).manual_range.enabled,true);
  assert.equal(await evaluate("document.getElementById('range-enable').hidden"),true);
  assert.equal(await evaluate("document.getElementById('range-disable').hidden"),true);
  const origins=(await state()).servo_feedback.map(m=>m.origin_ticks);
  assert.deepEqual(origins,[2050,2027,2065,2095,2568,2515]);
  assert.deepEqual((await state()).manual_fault.position_ticks,[2050,2063,2028,2103,2568,2515]);
  assert.deepEqual((await state()).startup_home.profile.positions,[2044,2009,2087,2080,2562,2522]);
  checks.push('one_confirmation_recovers_health_hold_and_full_range_without_home');
  await evaluate("document.getElementById('speed').value='7.03125'");
  for(const sign of ['1','-1']){
    const start=(await state()).axes.find(a=>a.key==='shoulder').ticks;
    const p=await down(`.jog-button[data-axis="shoulder"][data-sign="${sign}"]`);
    await waitFor(async()=>(await state()).continuous.active,'shoulder held');
    await pause(1150);await up(p);await ready();
    const value=await state();
    assert.ok(Math.abs(value.axes.find(a=>a.key==='shoulder').ticks-start)>32);
    assert.equal(value.torque_enabled,true);assert.equal(value.control_issue,null);
    assert.deepEqual(value.servo_feedback.map(m=>m.origin_ticks),origins);
  }
  checks.push('native_finite_speed_shoulders_both_directions_beyond32_release_stable');
  await click('#end');await waitFor(async()=>!(await state()).connected,'end releases session');
  await waitFor(()=>evaluate("!document.getElementById('begin').disabled"),'rebegin available');
  await click('#begin');await click('#workspace-clear');await click('#stop-ready');await click('#confirm-ok');await ready();
  assert.equal((await state()).manual_range.enabled,true);
  checks.push('normal_end_and_rebegin_retains_full_range_flow');
  }
  const shot=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:true});
  await fs.writeFile(path.join(root,(old?'old-envelope-product-integration.png':'envelope-product-integration.png')),Buffer.from(shot.data,'base64'));
  if(!old){await click('#end');await waitFor(async()=>!(await state()).connected,'session ended');}
  assert.equal((await state()).torque_enabled,true);
  checks.push('session_end_retains_torque');
  assert.deepEqual(errors,[]);
  await fs.writeFile(path.join(root,(old?'old-envelope-product-integration.json':'envelope-product-integration.json')),JSON.stringify({passed:true,hardware_access:false,production_http_backend:true,checks,browser_errors:errors},null,2));
  console.log(JSON.stringify({passed:true,checks,hardware_access:false}));
}catch(error){await fs.writeFile(path.join(root,(old?'old-envelope-product-integration.json':'envelope-product-integration.json')),JSON.stringify({passed:false,error:String(error),checks,browser_errors:errors},null,2));throw error;}
finally{
  if(socket?.readyState===1){try{await send('Browser.close');}catch{}}
  socket?.close();
  if(base){try{const info=(await(await fetch(base+'/api/bootstrap')).json()).result;await fetch(base+'/api/shutdown',{method:'POST',headers:{'Content-Type':'application/json','X-Arm-Token':info.token},body:'{}'});}catch{}}
  if(fixture.exitCode===null)fixture.kill();
  if(chrome&&chrome.exitCode===null)chrome.kill();
}
