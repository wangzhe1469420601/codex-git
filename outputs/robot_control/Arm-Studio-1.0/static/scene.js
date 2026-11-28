const dot=(a,b)=>a.reduce((sum,x,i)=>sum+x*b[i],0);
export class Scene {
  constructor(canvas,onPoint,onSelect){this.canvas=canvas;this.ctx=canvas.getContext('2d');this.onPoint=onPoint;this.onSelect=onSelect;this.points=[];this.arm=[];this.selected=-1;this.tool='orbit';this.plane='xy';this.offset=250;this.reset();this.drag=null;
    new ResizeObserver(()=>this.resize()).observe(canvas.parentElement);
    canvas.addEventListener('contextmenu',e=>e.preventDefault());
    canvas.addEventListener('pointerdown',e=>{if(e.button!==0&&e.button!==2)return;canvas.setPointerCapture(e.pointerId);this.drag={x:e.offsetX,y:e.offsetY,draw:this.tool==='draw'&&e.button===0&&!e.shiftKey,moved:false};if(this.drag.draw)this.add(e);});
    canvas.addEventListener('pointermove',e=>{if(!this.drag)return;const dx=e.offsetX-this.drag.x,dy=e.offsetY-this.drag.y;if(Math.hypot(dx,dy)>2)this.drag.moved=true;if(this.drag.draw){if(Math.hypot(dx,dy)>10){this.add(e);this.drag.x=e.offsetX;this.drag.y=e.offsetY;}}else{this.yaw-=dx*.009;this.elevation=Math.max(.12,Math.min(1.5,this.elevation+dy*.007));this.drag.x=e.offsetX;this.drag.y=e.offsetY;this.render();}});
    canvas.addEventListener('pointerup',e=>{if(this.drag&&!this.drag.draw&&!this.drag.moved){let best=-1,d=14;this.points.forEach((p,i)=>{const q=this.project(p),n=Math.hypot(q[0]-e.offsetX,q[1]-e.offsetY);if(n<d){d=n;best=i;}});if(best>=0)this.onSelect(best);}this.drag=null;});
    canvas.addEventListener('pointercancel',()=>this.drag=null);
    canvas.addEventListener('wheel',e=>{e.preventDefault();this.zoom=Math.max(.45,Math.min(3.5,this.zoom*Math.exp(-e.deltaY*.001)));this.render();},{passive:false});
  }
  reset(){this.yaw=-.85;this.elevation=.62;this.zoom=1;this.target=[90,0,190];this.render();}
  resize(){const r=this.canvas.getBoundingClientRect(),d=window.devicePixelRatio||1;this.width=r.width;this.height=r.height;this.canvas.width=r.width*d;this.canvas.height=r.height*d;this.ctx.setTransform(d,0,0,d,0,0);this.render();}
  basis(){return{right:[-Math.sin(this.yaw),Math.cos(this.yaw),0],up:[-Math.sin(this.elevation)*Math.cos(this.yaw),-Math.sin(this.elevation)*Math.sin(this.yaw),Math.cos(this.elevation)],ray:[Math.cos(this.elevation)*Math.cos(this.yaw),Math.cos(this.elevation)*Math.sin(this.yaw),Math.sin(this.elevation)]};}
  scale(){return Math.min(this.width/850,this.height/620)*this.zoom;}
  project(p){const b=this.basis(),d=p.map((v,i)=>v-this.target[i]),s=this.scale();return[this.width/2+dot(d,b.right)*s,this.height/2-dot(d,b.up)*s,dot(d,b.ray)];}
  unproject(x,y){const b=this.basis(),s=this.scale(),dx=(x-this.width/2)/s,dy=-(y-this.height/2)/s,origin=this.target.map((v,i)=>v+dx*b.right[i]+dy*b.up[i]),axis={xy:2,xz:1,yz:0}[this.plane];if(Math.abs(b.ray[axis])<.04)return null;const t=(this.offset-origin[axis])/b.ray[axis];const p=origin.map((v,i)=>v+t*b.ray[i]);return p.every(v=>Math.abs(v)<=1000)?p.map(v=>Math.round(v*10)/10):null;}
  add(e){const p=this.unproject(e.offsetX,e.offsetY);if(p)this.onPoint(p);}
  line(a,b,color,width=1,dash=[]){const p=this.project(a),q=this.project(b),c=this.ctx;c.beginPath();c.strokeStyle=color;c.lineWidth=width;c.setLineDash(dash);c.moveTo(p[0],p[1]);c.lineTo(q[0],q[1]);c.stroke();c.setLineDash([]);}
  circle(point,r,color,stroke=null){const p=this.project(point),c=this.ctx;c.beginPath();c.arc(p[0],p[1],r,0,Math.PI*2);c.fillStyle=color;c.fill();if(stroke){c.strokeStyle=stroke;c.lineWidth=2;c.stroke();}}
  text(point,text,color='#7890a2',dx=7,dy=-4){const p=this.project(point);this.ctx.fillStyle=color;this.ctx.font='10px "Microsoft YaHei UI",sans-serif';this.ctx.fillText(text,p[0]+dx,p[1]+dy);}
  render(){if(!this.width||!this.ctx)return;const c=this.ctx;c.clearRect(0,0,this.width,this.height);for(let i=-500;i<=500;i+=50){this.line([i,-500,0],[i,500,0],i%100?'#e3ebf1':'#d5e1e9');this.line([-500,i,0],[500,i,0],i%100?'#e3ebf1':'#d5e1e9');}
    if(this.tool==='draw'){const axis={xy:2,xz:1,yz:0}[this.plane],free=[0,1,2].filter(i=>i!==axis),p=(a,b)=>{const v=[0,0,0];v[axis]=this.offset;v[free[0]]=a;v[free[1]]=b;return v;};const corners=[p(-300,-300),p(500,-300),p(500,400),p(-300,400)].map(v=>this.project(v));c.beginPath();corners.forEach((v,i)=>i?c.lineTo(v[0],v[1]):c.moveTo(v[0],v[1]));c.closePath();c.fillStyle='#00a5ad09';c.fill();for(let i=-300;i<=500;i+=100){this.line(p(i,-300),p(i,400),'#46aab835',1,[3,4]);}for(let i=-300;i<=400;i+=100){this.line(p(-300,i),p(500,i),'#46aab835',1,[3,4]);}}
    this.line([0,0,0],[180,0,0],'#cc746b',2);this.line([0,0,0],[0,180,0],'#5b9c84',2);this.line([0,0,0],[0,0,180],'#6b8dc8',2);this.text([180,0,0],'X','#b96d63');this.text([0,180,0],'Y','#4b8b75');this.text([0,0,180],'Z','#5a7cb6');
    if(this.arm.length){for(let i=1;i<this.arm.length;i++){this.line(this.arm[i-1],this.arm[i],'#89a3b7',10);this.line(this.arm[i-1],this.arm[i],'#c9d7e2',5);}this.arm.forEach((v,i)=>this.circle(v,i===0?8:5,'#fff','#698aa5'));this.circle(this.arm.at(-1),5,'#245bd7');this.text(this.arm.at(-1),'末端','#245bd7',8,-7);}
    if(this.points.length){if(this.arm.length)this.line(this.arm.at(-1),this.points[0],'#6eb9bb',1.5,[4,4]);for(let i=1;i<this.points.length;i++)this.line(this.points[i-1],this.points[i],'#008e99',2.3);this.points.forEach((p,i)=>{const selected=i===this.selected;this.circle(p,selected?6:3.5,selected?'#e38d26':'#fff',selected?'#b36b19':'#008e99');if(selected||i===0||i===this.points.length-1)this.text(p,String(i+1),selected?'#ad6a20':'#00838c',8,-7);});if(this.selected>=0){const p=this.points[this.selected];this.line(p,[p[0],p[1],0],'#dc9a58',1,[3,4]);}}
  }
}
