import fs from 'node:fs/promises';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {spawn} from 'node:child_process';
import assert from 'node:assert/strict';

const root=path.dirname(fileURLToPath(import.meta.url));
const profile=await fs.mkdtemp(path.join(root,'product-browser-'));
const pause=ms=>new Promise(resolve=>setTimeout(resolve,ms));
const fixture=spawn('D:/orbbec-gemini2/.venv/Scripts/python.exe',[path.join(root,'serve_product_fixture.py')],{windowsHide:true,stdio:['ignore','pipe','pipe']});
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
  await waitFor(()=>evaluate("!!document.querySelector('.jog-button') && document.getElementById('footer-status')?.textContent.includes('1.0.8') && !document.getElementById('begin').disabled"),'begin ready');
  await click('#begin');await ready();
  assert.equal(await evaluate("document.getElementById('jog-mode')"),null);
  await click('#range-enable');
  await waitFor(()=>evaluate("document.getElementById('setup-dialog').open"),'range review open');
  assert.equal(await evaluate("document.getElementById('setup-confirm').disabled"),true);
  await click('#range-reviewed');await click('#setup-confirm');
  await waitFor(async()=>(await state()).manual_range.enabled,'wide mode confirmed');
  await ready();
  assert.equal(await evaluate("document.getElementById('step')"),null);
  assert.equal(await evaluate("document.querySelector('.jog-button[data-axis=gripper][data-sign=\"-1\"]').textContent"),'张开');
  checks.push('explicit_range_enable_and_factory_gripper_labels');
  await evaluate("document.getElementById('speed').value='7.03125'");
  for(const axis of ['base','shoulder','elbow','wrist','gripper']){
    const initial=(await state()).axes.find(a=>a.key===axis).angle_deg;
    const p=await down(`.jog-button[data-axis="${axis}"][data-sign="1"]`);
    await waitFor(async()=>(await state()).continuous.active,'real backend active');
    assert.equal(await evaluate("document.getElementById('initial-save').disabled"),true);
    await pause(1050);await up(p);await ready();
    const after=(await state()).axes.find(a=>a.key===axis).angle_deg;
    assert.ok(after-initial>64*360/4096,`${axis} travels beyond64 ticks`);
    await pause(180);assert.equal((await state()).axes.find(a=>a.key===axis).angle_deg,after);
  }
  checks.push('five_real_ui_http_service_axes_travel_beyond_old_envelope_release_stable');
  await click('#initial-save');
  await waitFor(()=>evaluate("document.getElementById('setup-dialog').open"),'save review open');
  assert.equal(await evaluate("document.getElementById('setup-confirm').disabled"),true);
  assert.equal(await evaluate("document.getElementById('accept-actual').checked"),false);
  await click('#accept-actual');await click('#setup-confirm');
  await waitFor(async()=>!!(await state()).initial_position,'actual pose saved');
  const saved=(await state()).initial_position;
  assert.equal(saved.mode,'simulation');
  assert.equal(saved.target_matched,false);
  assert.equal(saved.angle_convention,'roarm-existing-gripper-a-factory-v1');
  assert.equal(saved.angles.gripper,saved.positions['1']*360/4096-90);
  checks.push('real_readonly_save_requires_actual_pose_confirmation_and_persists_factory_angles');
  await send('Page.reload');
  await waitFor(()=>evaluate("document.getElementById('initial-saved')?.textContent.includes('已按实际姿态保存')"),'saved record displayed after page reload');
  assert.equal((await state()).continuous.active,false);
  checks.push('saved_pose_visible_after_reload_without_motion');
  const shot=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:true});
  await fs.writeFile(path.join(root,'product-integration.png'),Buffer.from(shot.data,'base64'));
  await click('#end');await waitFor(async()=>!(await state()).connected,'session ended');
  assert.equal((await state()).torque_enabled,true);
  checks.push('session_end_retains_simulated_torque');
  assert.deepEqual(errors,[]);
  await fs.writeFile(path.join(root,'product-integration.json'),JSON.stringify({passed:true,hardware_access:false,production_http_backend:true,checks,browser_errors:errors},null,2));
  console.log(JSON.stringify({passed:true,checks,hardware_access:false}));
}catch(error){await fs.writeFile(path.join(root,'product-integration.json'),JSON.stringify({passed:false,error:String(error),checks,browser_errors:errors},null,2));throw error;}
finally{
  if(socket?.readyState===1){try{await send('Browser.close');}catch{}}
  socket?.close();
  if(base){try{const info=(await(await fetch(base+'/api/bootstrap')).json()).result;await fetch(base+'/api/shutdown',{method:'POST',headers:{'Content-Type':'application/json','X-Arm-Token':info.token},body:'{}'});}catch{}}
  if(fixture.exitCode===null)fixture.kill();
  if(chrome&&chrome.exitCode===null)chrome.kill();
}
