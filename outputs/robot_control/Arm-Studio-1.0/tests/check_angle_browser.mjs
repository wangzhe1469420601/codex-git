// Production page exercised against serve_angle_fixture.py, which forbids hardware.
import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
const base='http://127.0.0.1:8878';
const targets=await fetch('http://127.0.0.1:9226/json/list').then(r=>r.json());
const tab=targets.find(t=>t.type==='page'&&!t.url.startsWith('chrome:'));
assert.ok(tab,'Start an isolated headless Chrome on port 9226');
const ws=new WebSocket(tab.webSocketDebuggerUrl);
await new Promise((resolve,reject)=>{ws.onopen=resolve;ws.onerror=reject;});
const pending=new Map();let sequence=0;
ws.onmessage=event=>{const data=JSON.parse(event.data);if(data.id&&pending.has(data.id)){const task=pending.get(data.id);pending.delete(data.id);data.error?task.reject(new Error(data.error.message)):task.resolve(data.result);}};
const send=(method,params={})=>new Promise((resolve,reject)=>{const id=++sequence;pending.set(id,{resolve,reject});ws.send(JSON.stringify({id,method,params}));});
const pause=ms=>new Promise(resolve=>setTimeout(resolve,ms));
async function evaluate(expression){const result=await send('Runtime.evaluate',{expression,awaitPromise:true,returnByValue:true});if(result.exceptionDetails)throw new Error(JSON.stringify(result.exceptionDetails));return result.result.value;}
async function waitFor(expression,label){const began=Date.now();while(Date.now()-began<6000){if(await evaluate(expression))return;await pause(50);}throw new Error('Timed out: '+label);}
const click=id=>evaluate(`document.getElementById('${id}').click()`);
const value=(selector,value)=>evaluate(`document.querySelector(${JSON.stringify(selector)}).value=${JSON.stringify(value)}`);
const checks=[];
try{
  await send('Page.enable');await send('Runtime.enable');
  await send('Emulation.setDeviceMetricsOverride',{width:1560,height:1050,deviceScaleFactor:1,mobile:false});
  await send('Page.navigate',{url:base});
  await waitFor("document.querySelectorAll('#angle-rows tr').length===5",'five target rows');
  assert.equal(await evaluate("document.getElementById('angle-move').disabled"),true);
  checks.push('startup_disconnected_and_five_axes');
  await click('begin');
  await waitFor("!document.getElementById('angle-move').disabled",'mock connection');
  const before=await evaluate("document.querySelector('#angle-rows tr input[type=number]').value");
  await evaluate("document.querySelector('#angle-rows tr input[type=checkbox]').checked=true");
  await value('#angle-rows tr input[type=number]','4096');await click('angle-move');
  await waitFor("document.getElementById('toast').textContent.includes('软限位')",'limit error');
  const status=await fetch(base+'/api/status').then(r=>r.json());
  assert.equal(status.result.control.angle_control.axes[0].actual_ticks,Number(before));
  checks.push('limit_rejected_without_motion');
  await value('#angle-rows tr input[type=number]',String(Number(before)+8));
  await click('angle-move');
  await waitFor(`document.querySelector('#angle-rows tr td:nth-child(2)').textContent.includes('${Number(before)+8} tick')&&!document.getElementById('angle-move').disabled`,'angle completion');
  checks.push('single_axis_actual_and_target_feedback');
  // Confirm through the real native browser confirmation.
  await send('Page.handleJavaScriptDialog',{accept:false}).catch(()=>{});
  const dialog=new Promise(resolve=>{
    const listener=async event=>{const message=JSON.parse(event.data);if(message.method==='Page.javascriptDialogOpening'){ws.removeEventListener('message',listener);await send('Page.handleJavaScriptDialog',{accept:true});resolve();}};
    ws.addEventListener('message',listener);
  });
  await click('safe-save');await dialog;
  await waitFor("!document.getElementById('safe-reset').disabled",'saved pose');
  checks.push('explicit_save_enables_reset');
  await value('#angle-rows tr input[type=number]',String(Number(before)+12));await click('angle-move');
  await waitFor("!document.getElementById('angle-move').disabled",'second move');
  await click('safe-reset');
  await waitFor("document.getElementById('confirm-dialog').open",'reset confirmation');
  await click('confirm-cancel');
  assert.equal((await fetch(base+'/api/status').then(r=>r.json())).result.control.angle_control.axes[0].actual_ticks,Number(before)+12);
  await click('safe-reset');
  await evaluate("document.getElementById('workspace-clear').checked=true;document.getElementById('stop-ready').checked=true");
  await click('confirm-ok');
  await waitFor(`document.querySelector('#angle-rows tr td:nth-child(2)').textContent.includes('${Number(before)+8} tick')&&!document.getElementById('angle-move').disabled`,'confirmed reset arrival');
  checks.push('reset_cancel_and_confirmed_saved_target');
  await value('#angle-rows tr input[type=number]',String(Number(before)+400));await click('angle-move');
  await pause(160);await click('stop');
  await waitFor("!document.getElementById('angle-move').disabled",'priority stop settles');
  const stopped=(await fetch(base+'/api/status').then(r=>r.json())).result.control;
  assert.ok(stopped.angle_control.axes[0].actual_ticks<Number(before)+400);assert.equal(stopped.torque_enabled,true);
  checks.push('stop_interrupts_and_preserves_torque');
  await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:true}).then(async result=>{if(process.argv[2])await fs.writeFile(process.argv[2],Buffer.from(result.data,'base64'));});
  await click('end');await waitFor("document.getElementById('angle-move').disabled&&!document.getElementById('begin').disabled",'disconnect');
  const ended=(await fetch(base+'/api/status').then(r=>r.json())).result.control;
  assert.equal(ended.connected,false);assert.equal(ended.torque_enabled,true);
  checks.push('disconnect_releases_and_preserves_torque');
  console.log(JSON.stringify({result:'PASS',hardware_access:false,checks}));
}finally{ws.close();}
