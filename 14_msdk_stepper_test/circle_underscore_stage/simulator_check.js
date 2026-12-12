
(()=>{
const canvas=document.getElementById('view'),ctx=canvas.getContext('2d');
const s1=document.getElementById('theta1'),s2=document.getElementById('theta2');
const L1=228,L2=144;
const SEGMENTS=360;
const colors=['#ffbd6b','#bd9bff','#70d9ed','#ff8dab','#a8dc76'];
let circles=[{id:1,x:240,y:-20,r:65,color:colors[0]}];
let selectedCircleId=1,nextCircleId=2;
const status=document.getElementById('status');
let W=600,H=600,cx=300,cy=300,scale=1,dpr=1,drag=false;
let trail=[],trailColor='#00e879',traces=[],animation=0,activeCircleId=null;
const rad=d=>d*Math.PI/180,deg=r=>r*180/Math.PI;
function resize(){
 const box=canvas.getBoundingClientRect();W=box.width;H=box.height;dpr=Math.min(devicePixelRatio||1,2);
 canvas.width=Math.round(W*dpr);canvas.height=Math.round(H*dpr);ctx.setTransform(dpr,0,0,dpr,0,0);
 cx=W/2;cy=H/2;scale=Math.min(W,H)*.46/(L1+L2);draw();
}
function pose(){
 const a=rad(+s1.value),b=rad(+s1.value + +s2.value);
 return {a,b,p0:{x:0,y:0},p1:{x:L1*Math.cos(a),y:L1*Math.sin(a)},p2:{x:L1*Math.cos(a)+L2*Math.cos(b),y:L1*Math.sin(a)+L2*Math.sin(b)}};
}
function xy(p){return {x:cx+p.x*scale,y:cy-p.y*scale}}
function recordTip(){
 const q=pose().p2,last=trail[trail.length-1];
 if(!last||Math.hypot(q.x-last.x,q.y-last.y)>.15){
  trail.push(q);
  if(trail.length>12000)trail.shift();
 }
}
function stopAnimation(){if(animation){cancelAnimationFrame(animation);animation=0}}
function finishTrail(){
 if(trail.length>1)traces.push({points:trail,color:trailColor,circleId:activeCircleId});
 trail=[];trailColor='#00e879';activeCircleId=null;
}
function resetTrail(){traces=[];trail=[];trailColor='#00e879';activeCircleId=null;recordTip();draw()}
function selectedCircle(){return circles.find(c=>c.id===selectedCircleId)}
function circleFits(x,y,r){
 const d=Math.hypot(x,y),inner=Math.abs(L1-L2)+.1,outer=L1+L2-.1;
 return Number.isFinite(d)&&Number.isFinite(r)&&r>=1&&Math.abs(d-r)>=inner&&d+r<=outer;
}
function renderCircleList(){
 const list=document.getElementById('circle-list');list.replaceChildren();
 for(const circle of circles){
  const row=document.createElement('div');row.className='circle-row'+(circle.id===selectedCircleId?' selected':'');
  const select=document.createElement('button');select.type='button';select.className='choose-circle';
  select.setAttribute('aria-pressed',circle.id===selectedCircleId?'true':'false');
  const dot=document.createElement('i');dot.className='circle-dot';dot.style.background=circle.color;
  const label=document.createElement('span');label.textContent=`C${circle.id} · (${circle.x}, ${circle.y}) · R ${circle.r} mm`;
  select.append(dot,label);
  select.onclick=()=>{stopAnimation();finishTrail();selectedCircleId=circle.id;renderCircleList();draw();status.textContent=`Circle C${circle.id} selected.`};
  const remove=document.createElement('button');remove.type='button';remove.className='remove-circle';
  remove.textContent='×';remove.setAttribute('aria-label',`Remove circle C${circle.id}`);
  remove.onclick=()=>{
   stopAnimation();finishTrail();circles=circles.filter(c=>c.id!==circle.id);
   traces=traces.filter(t=>t.circleId!==circle.id);
   if(selectedCircleId===circle.id)selectedCircleId=circles[0]?.id??null;
   renderCircleList();draw();status.textContent=`Circle C${circle.id} removed.`;
  };
  row.append(select,remove);list.append(row);
 }
 document.getElementById('trace-circle').disabled=circles.length===0;
}
function setAngles(a,b){
 const wrap=v=>((v+180)%360+360)%360-180;
 s1.value=wrap(deg(a)).toFixed(1);
 s2.value=deg(b).toFixed(1);
 recordTip();draw();
}
function circleIK(x,y){
 const c=(x*x+y*y-L1*L1-L2*L2)/(2*L1*L2);
 if(c < -1 || c > 1)return null;
 const elbow=Math.atan2(Math.sqrt(Math.max(0,1-c*c)),c);
 return {shoulder:Math.atan2(y,x)-Math.atan2(L2*Math.sin(elbow),L1+L2*Math.cos(elbow)),elbow};
}
function line(p,q,color,width=7){
 const a=xy(p),b=xy(q);ctx.beginPath();ctx.moveTo(a.x,a.y);ctx.lineTo(b.x,b.y);ctx.lineCap='round';ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke();
}
function joint(p,r){
 const q=xy(p);ctx.beginPath();ctx.arc(q.x,q.y,r,0,Math.PI*2);ctx.fillStyle='#111719';ctx.fill();ctx.lineWidth=2.5;ctx.strokeStyle='#a6c9f7';ctx.stroke();
 ctx.beginPath();ctx.arc(q.x,q.y,3.5,0,Math.PI*2);ctx.fillStyle='#a6c9f7';ctx.fill();
}
function text(t,x,y,color='#91a5b2',size=10){
 ctx.font=`${size}px ui-monospace,Consolas,monospace`;ctx.fillStyle=color;ctx.fillText(t,x,y);
}
function draw(){
 ctx.clearRect(0,0,W,H);
 const maxR=(L1+L2)*scale;
 // concentric workspace rings
 for(let i=1;i<=5;i++){
  ctx.beginPath();ctx.arc(cx,cy,maxR*i/5,0,Math.PI*2);
  ctx.strokeStyle=i===5?'rgba(126,169,196,.27)':'rgba(126,169,196,.13)';ctx.lineWidth=1;ctx.stroke();
 }
 // axes and ticks
 ctx.strokeStyle='rgba(140,165,175,.16)';ctx.lineWidth=1;
 ctx.beginPath();ctx.moveTo(0,cy);ctx.lineTo(W,cy);ctx.moveTo(cx,0);ctx.lineTo(cx,H);ctx.stroke();
 for(let i=0;i<72;i++){let a=i*Math.PI/36,r=maxR+3;ctx.beginPath();ctx.moveTo(cx+Math.cos(a)*r,cy+Math.sin(a)*r);ctx.lineTo(cx+Math.cos(a)*(r+(i%6===0?8:3)),cy+Math.sin(a)*(r+(i%6===0?8:3)));ctx.strokeStyle='rgba(140,165,175,.3)';ctx.stroke()}
 // reachable outer boundary
 ctx.beginPath();ctx.arc(cx,cy,maxR,0,Math.PI*2);ctx.setLineDash([3,6]);ctx.strokeStyle='rgba(104,154,191,.34)';ctx.stroke();ctx.setLineDash([]);
 // Saved circles and their separate traced paths.
 for(const circle of circles){
  const center=xy({x:circle.x,y:circle.y}),chosen=circle.id===selectedCircleId;
  ctx.beginPath();ctx.arc(center.x,center.y,circle.r*scale,0,Math.PI*2);
  ctx.setLineDash(chosen?[8,7]:[4,8]);ctx.strokeStyle=circle.color;
  ctx.globalAlpha=chosen?0.9:0.45;ctx.lineWidth=chosen?2.5:1.5;ctx.stroke();
  ctx.setLineDash([]);ctx.globalAlpha=1;
  text(`C${circle.id}`,center.x+5,center.y-6,circle.color,10);
 }
 for(const path of [...traces,{points:trail,color:trailColor}]){
  if(path.points.length<2)continue;
  ctx.beginPath();const start=xy(path.points[0]);ctx.moveTo(start.x,start.y);
  for(let i=1;i<path.points.length;i++){const q=xy(path.points[i]);ctx.lineTo(q.x,q.y)}
  ctx.strokeStyle=path.color;ctx.lineWidth=3;ctx.lineJoin='round';ctx.lineCap='round';ctx.stroke();
 }
 const p=pose();
 // angle arcs
 const base=xy(p.p0);
 ctx.beginPath();ctx.arc(base.x,base.y,34,-p.a,0);ctx.strokeStyle='rgba(144,190,241,.5)';ctx.lineWidth=1.2;ctx.stroke();
 const elbow=xy(p.p1);
 ctx.beginPath();ctx.arc(elbow.x,elbow.y,23,-p.b,-p.a);ctx.strokeStyle='rgba(144,190,241,.5)';ctx.lineWidth=1.2;ctx.stroke();
 // arm links with subtle underlay
 line(p.p0,p.p1,'rgba(44,76,103,.55)',13);line(p.p1,p.p2,'rgba(44,76,103,.55)',13);
 line(p.p0,p.p1,'#8ebcff',7);line(p.p1,p.p2,'#8ebcff',7);
 // joints and endpoint
 joint(p.p0,12);joint(p.p1,8);
 const end=xy(p.p2);
 ctx.save();ctx.shadowColor='#00e879';ctx.shadowBlur=14;
 ctx.beginPath();ctx.arc(end.x,end.y,7,0,Math.PI*2);ctx.fillStyle='#0e1712';ctx.fill();ctx.lineWidth=2;ctx.strokeStyle='#00e879';ctx.stroke();
 ctx.beginPath();ctx.moveTo(end.x-13,end.y);ctx.lineTo(end.x+13,end.y);ctx.moveTo(end.x,end.y-13);ctx.lineTo(end.x,end.y+13);ctx.strokeStyle='#00e879';ctx.lineWidth=1;ctx.stroke();ctx.restore();
 // labels
 text('BASE',base.x+17,base.y+22,'#a8c8e9',9);
 text('ELBOW',elbow.x+12,elbow.y-12,'#a8c8e9',9);
 text('END NODE',end.x+12,end.y-12,'#00e879',9);
 const mid1=xy({x:p.p1.x*.5,y:p.p1.y*.5});
 const mid2=xy({x:(p.p1.x+p.p2.x)/2,y:(p.p1.y+p.p2.y)/2});
 text('L1',mid1.x+7,mid1.y-8);text('L2',mid2.x+7,mid2.y-8);
 text('θ1',base.x+38,base.y-8,'#a6c9f7');text('θ2',elbow.x+25,elbow.y+18,'#a6c9f7');
 document.getElementById('v1').textContent=s1.value+'°';
 document.getElementById('v2').textContent=s2.value+'°';
 document.getElementById('xpos').textContent=p.p2.x.toFixed(1)+' mm';
 document.getElementById('ypos').textContent=p.p2.y.toFixed(1)+' mm';
}
function update(){
 if(animation){stopAnimation();finishTrail()}
 recordTip();draw();status.textContent='Tip path recorded in green.';
}
s1.addEventListener('input',update);s2.addEventListener('input',update);
document.getElementById('circle-form').addEventListener('submit',e=>{
 e.preventDefault();
 const x=Number(document.getElementById('circle-x').value);
 const y=Number(document.getElementById('circle-y').value);
 const r=Number(document.getElementById('circle-radius').value);
 if(!circleFits(x,y,r)){
  status.textContent='Circle does not fit: every point must stay 84–372 mm from the base pivot.';
  return;
 }
 stopAnimation();finishTrail();
 const id=nextCircleId++;
 circles.push({id,x,y,r,color:colors[(id-1)%colors.length]});
 selectedCircleId=id;renderCircleList();draw();
 status.textContent=`Circle C${id} added and selected. Choose Trace selected circle to draw it.`;
});
document.getElementById('clear-path').onclick=()=>{stopAnimation();resetTrail();status.textContent='Line cleared.'};
document.getElementById('reset').onclick=()=>{stopAnimation();s1.value=-30.3;s2.value=71.6;resetTrail();status.textContent='Returned to the circle start pose.'};
document.getElementById('home').onclick=()=>{stopAnimation();s1.value=0;s2.value=0;resetTrail();status.textContent='Arm straight; line cleared.'};
document.getElementById('trace-circle').onclick=()=>{
 stopAnimation();finishTrail();
 const circle=selectedCircle();
 if(!circle){status.textContent='Add and select a circle first.';return}
 const start=circleIK(circle.x+circle.r,circle.y);
 if(!start){status.textContent='Circle is outside arm reach.';return}
 trailColor=circle.color;activeCircleId=circle.id;setAngles(start.shoulder,start.elbow);
 status.textContent=`Tracing circle C${circle.id} (radius ${circle.r} mm)...`;
 let segment=0;
 const frame=()=>{
  segment++;
  const a=-2*Math.PI*segment/SEGMENTS;
  const joint=circleIK(circle.x+circle.r*Math.cos(a),circle.y+circle.r*Math.sin(a));
  if(!joint){animation=0;finishTrail();status.textContent='Circle stopped: point outside arm reach.';return}
  setAngles(joint.shoulder,joint.elbow);
  if(segment<SEGMENTS)animation=requestAnimationFrame(frame);
  else{animation=0;finishTrail();draw();status.textContent=`Circle C${circle.id} complete.`}
 };
 animation=requestAnimationFrame(frame);
};
function pointer(e){const r=canvas.getBoundingClientRect();return {x:(e.clientX-r.left-cx)/scale,y:(cy-(e.clientY-r.top))/scale}}
canvas.addEventListener('pointerdown',e=>{
 const p=pose(),q=pointer(e);
 if(Math.hypot(q.x-p.p2.x,q.y-p.p2.y)<Math.max(25,20/scale)){
  stopAnimation();finishTrail();recordTip();drag=true;canvas.setPointerCapture(e.pointerId);
 }
});
canvas.addEventListener('pointermove',e=>{
 if(!drag)return;
 const q=pointer(e),d=Math.max(Math.abs(L1-L2)+.01,Math.min(Math.hypot(q.x,q.y),L1+L2-.01));
 const x=q.x*(d/(Math.hypot(q.x,q.y)||1)),y=q.y*(d/(Math.hypot(q.x,q.y)||1));
 let c=(x*x+y*y-L1*L1-L2*L2)/(2*L1*L2);c=Math.max(-1,Math.min(1,c));
 const elbowAngle=Math.acos(c),shoulder=Math.atan2(y,x)-Math.atan2(L2*Math.sin(elbowAngle),L1+L2*Math.cos(elbowAngle));
 setAngles(shoulder,elbowAngle);status.textContent='Dragging target; green line records its path.';
});
canvas.addEventListener('pointerup',()=>drag=false);canvas.addEventListener('pointercancel',()=>drag=false);
window.addEventListener('resize',resize);renderCircleList();recordTip();resize();
})();

