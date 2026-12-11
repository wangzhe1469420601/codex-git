import assert from 'node:assert/strict';
import {AngleControl,numericInput,connectionErrorText} from '../static/angle-control.js';

class Element {
  constructor(){this.value='';this.children=[];this.checked=false;this.listeners={};}
  addEventListener(name,fn){this.listeners[name]=fn;}
  setAttribute(name,value){this[name]=value;}
  removeAttribute(name){delete this[name];}
  append(...children){this.children.push(...children);}
  replaceChildren(...children){this.children=[...children];}
}
const ids=['angle-unit','angle-fill','angle-move','safe-save','safe-reset','angle-rows','angle-capability','angle-speed','angle-acceleration','safe-pose-status','angle-fault','angle-servo-rows'];
const nodes=Object.fromEntries(ids.map(id=>[id,new Element()]));
nodes['angle-speed'].value='40';nodes['angle-acceleration'].value='3';
const root={getElementById:id=>nodes[id],createElement:()=>new Element(),createTextNode:text=>text};
const calls=[];let approved=false;
const panel=new AngleControl({root,command:async(...args)=>calls.push(args),notify(){},changed(){},confirmSave:async()=>approved,confirmReset:async()=>approved?{workspace_clear:true,stop_ready:true}:null});
const axis={key:'base',label:'底座',servo_ids:[11],actual_ticks:2044,actual_deg:0.3515625,target_ticks:2044,target_deg:0.3515625,min_ticks:0,max_ticks:4095};
const state={session_id:'mock-session',angle_control:{supported:true,axes:[axis,{...axis,key:'elbow',label:'肘部',servo_ids:[14],min_ticks:512,max_ticks:3097}],safe_pose:{positions:{11:2044,12:2009,13:2087,14:2080,15:2562,1:2522}}}};
panel.render(state);
assert.equal(nodes['angle-move'].disabled,false);
assert.match(panel.rows.get('base').actual.textContent,/2044 tick/);
assert.equal(panel.rows.get('base').input.value,2044);
assert.throws(()=>numericInput('','target'),/不能为空/);
assert.throws(()=>numericInput('NaN','target'),/有效数值/);
assert.throws(()=>numericInput('1.5','target',true),/整数/);
assert.equal(numericInput('2700','target',true),2700);
await assert.rejects(()=>panel.move(),/至少一个关节/);
panel.rows.get('base').select.checked=true;
panel.rows.get('base').input.value='4096';
await assert.rejects(()=>panel.move(),/软限位/);
assert.equal(calls.length,0);
panel.rows.get('base').input.value='2100';
panel.rows.get('elbow').select.checked=true;
panel.rows.get('elbow').input.value='2080';
await panel.move();
assert.deepEqual(calls.pop(),['angle_move',{session_id:'mock-session',targets:{base:2100,elbow:2080},unit:'ticks',speed_ticks_s:40,acceleration_raw:3}]);
await panel.save();await panel.reset();assert.equal(calls.length,0,'cancelled confirmations send nothing');
approved=true;await panel.save();assert.equal(calls.pop()[0],'safe_pose_save');
await panel.reset();const reset=calls.pop();assert.equal(reset[0],'safe_reset');assert.equal(reset[1].speed_ticks_s,40);assert.equal(reset[1].confirm_reset,true);
nodes['angle-unit'].value='degrees';nodes['angle-unit'].listeners.change();
assert.equal(panel.rows.get('base').input.value,'0.3515625');
panel.rows.get('base').input.value='12';panel.render(state);assert.equal(panel.rows.get('base').input.value,'12','status rendering preserves an edited target');
panel.render({...state,session_id:null});assert.equal(nodes['angle-move'].disabled,true);assert.equal(nodes['safe-reset'].disabled,true);
panel.render({...state,angle_control:{...state.angle_control,supported:false,reason:'Unsupported board'}});assert.equal(nodes['angle-move'].disabled,true);assert.equal(nodes['angle-capability'].textContent,'Unsupported board');
panel.render({...state,angle_control:{...state.angle_control,fault:'feedback timeout'}});assert.equal(nodes['angle-move'].disabled,true);assert.equal(nodes['angle-fault'].hidden,false);
assert.equal(calls.length,0);
const shoulder={...axis,key:'shoulder',label:'肩部',servo_ids:[12,13],actual_ticks:949,actual_deg:-96.591796875,min_ticks:949,max_ticks:3071};
panel.render({...state,angle_control:{...state.angle_control,axes:[shoulder]}});
panel.fillActual();
assert.equal(panel.rows.get('shoulder').input.value,'-96.591796875','degree entry preserves exact boundary');
panel.render({...state,mode:'simulation',session_id:null});
panel.rows.get('base').input.value='2700';panel.rows.get('base').select.checked=true;
panel.render({mode:'hardware',session_id:null,capabilities_known:false,angle_control:{supported:false,axes:[{...axis,actual_ticks:null,actual_deg:null,target_ticks:null,target_deg:null,min_ticks:null,max_ticks:null}]}});
assert.equal(panel.rows.get('base').input.value,'','mode switch clears simulated targets');
assert.equal(panel.rows.get('base').select.checked,false,'mode switch clears selected axes');
assert.equal(panel.rows.get('base').range.textContent,'范围待核验');
assert.equal(panel.rows.get('base').input.min,undefined);
assert.equal(panel.rows.get('base').input.max,undefined);
assert.match(connectionErrorText('Device response timed out; no retry, reset or torque release'),/设备请求超时/);
assert.match(connectionErrorText('Device protocol mismatch: arm-rebuild\/1 received'),/协议不匹配/);
console.log(JSON.stringify({result:'PASS',checks:31,hardware_access:false}));
