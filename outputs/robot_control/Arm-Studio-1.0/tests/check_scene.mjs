import assert from 'node:assert/strict';
import {Scene} from '../static/scene.js';
globalThis.window={devicePixelRatio:1};
globalThis.ResizeObserver=class{observe(){}};
const context=new Proxy({}, {get:()=>()=>{}});
const canvas={parentElement:{},getContext:()=>context,addEventListener(){},getBoundingClientRect:()=>({width:800,height:480})};
const scene=new Scene(canvas,()=>{},()=>{});scene.resize();
let count=0;
for(const plane of ['xy','xz','yz'])for(const yaw of [-1.0,-.6,.5])for(const elevation of [.4,.9]){
 scene.plane=plane;scene.yaw=yaw;scene.elevation=elevation;scene.offset=150;
 const axis={xy:2,xz:1,yz:0}[plane];const point=[120,80,220];point[axis]=150;
 const projected=scene.project(point);const recovered=scene.unproject(projected[0],projected[1]);
 assert.ok(recovered);assert.ok(Math.hypot(...point.map((v,i)=>v-recovered[i]))<.1);count++;
}
console.log(JSON.stringify({projection_round_trips:count,result:'PASS'}));
