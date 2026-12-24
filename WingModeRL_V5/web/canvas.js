"use strict";
let view=null,drag=null,ray=null,mouseXY=null,chartCache=null;
const project=p=>[view.x+p[0]*view.s,view.y-p[1]*view.s];
function canvasDpi(el){
 const d=Math.min(2,window.devicePixelRatio||1),b=el.getBoundingClientRect(),w=b.width,h=b.height;
 if(el.width!=Math.round(w*d)||el.height!=Math.round(h*d)){el.width=Math.round(w*d);el.height=Math.round(h*d)}
 let c=el.getContext("2d");c.setTransform(d,0,0,d,0,0);c.clearRect(0,0,w,h);return [c,w,h]
}
function resetView(){
 const w=$("surface").clientWidth,h=$("surface").clientHeight,all=raw.map.free_rects;
 const a=Math.min(...all.map(p=>p[0])),b=Math.min(...all.map(p=>p[1])),g=Math.max(...all.map(p=>p[2])),z=Math.max(...all.map(p=>p[3]));
 const s=Math.min((w-60)/(g-a+.14),(h-84)/(z-b+.14));view={x:w/2-s*(g+a)/2,y:h/2+s*(z+b)/2+6,s:Math.max(1,s)}
}
function coords(ev,el=$("map")){
 const r=el.getBoundingClientRect();return [ev.clientX-r.left,ev.clientY-r.top]
}
function world(ev,snap=false){
 const [x,y]=coords(ev);let u=(x-view.x)/view.s,v=(view.y-y)/view.s;
 if(snap&&ev.shiftKey&&points().length){
  const p=P(points().length-1);
  if(Math.abs(p[0]-u)>Math.abs(p[1]-v))v=p[1];else u=p[0]
 }
 return [round(u),round(v)]
}
function nearest(p){
 let found={d:Infinity},t;
 for(let i=0;i<points().length-1;i++){
  const a=P(i),b=P(i+1),l=L(i)||.001;
  const s=clamp(((p[0]-a[0])*(b[0]-a[0])+(p[1]-a[1])*(b[1]-a[1]))/l,0,l);
  const q=at(i,s),d=lengthOf(p,q);
  if(d<found.d-1e-6||(Math.abs(d-found.d)<1e-6&&i==sel))found={j:i,d,q,s}
 }
 return found
}
function at(i,s){const a=P(i),b=P(i+1),r=s/(L(i)||1);return [a[0]+(b[0]-a[0])*r,a[1]+(b[1]-a[1])*r]}
function degreesOf(a){
 const j=a.segment;
 if(!P(j+1))return 0;
 const off=dirty&&$("axis").value==="device"&&$("offset").value.trim()?+$("offset").value:raw.device_yaw_deg;
 return (a.type==="relative_to_path"?base(P(j),P(j+1)):0)+(a.angle_deg-(a.axis==="device"?(off||0):0))*D
}
function text(c,x,y,s,color="#546d7a",size=12,align="center",font="600"){
 c.fillStyle=color;c.font=font+" "+size+"px 'Segoe UI','Microsoft YaHei UI',sans-serif";c.textAlign=align;c.textBaseline="middle";c.fillText(s,x,y)
}
function line(c,a,b,color,width=2,dash=[]){
 c.beginPath();c.moveTo(...a);c.lineTo(...b);c.lineWidth=width;c.strokeStyle=color;c.setLineDash(dash);c.stroke();c.setLineDash([])
}
function arrowLine(c,a,b,color,width=2,size=7){
 const t=base(a,b);line(c,a,b,color,width);
 for(let d of [-.53,.53])line(c,b,[b[0]-size*Math.cos(t+d),b[1]-size*Math.sin(t+d)],color,width)
}
function disc(c,p,r,color,edge="",stroke=1){
 c.fillStyle=color;c.beginPath();c.arc(...p,r,0,2*Math.PI);c.fill();
 if(edge){c.strokeStyle=edge;c.lineWidth=stroke;c.stroke()}
}
function pathLine(c,seq,col,w,dash=[]){
 if(seq.length<2)return;c.strokeStyle=col;c.lineWidth=w;c.setLineDash(dash);c.beginPath();c.moveTo(...project(seq[0]));
 for(let k=1;k<seq.length;k++)c.lineTo(...project(seq[k]));c.stroke();c.setLineDash([])
}
function box(c,r,col,p=0){const a=project(r),b=project(r.slice(2));c.fillStyle=col;c.fillRect(a[0]-p,b[1]-p,b[0]-a[0]+2*p,a[1]-b[1]+2*p)}
function bodyIcon(c,pos,yaw,scale,angles,ghost=false){
 c.save();c.translate(...pos);c.rotate(-yaw);c.scale(scale,scale);
 if(!ghost){c.shadowColor="#12364736";c.shadowBlur=8;c.shadowOffsetY=4}
 c.fillStyle=ghost?"#3073690c":"#11384c";c.strokeStyle=ghost?"#418e8460":"#fff";c.lineWidth=(ghost?1:1.5)/scale;
 c.beginPath();c.roundRect(-.25,-.2,.50,.4,.036);c.fill();c.stroke();c.shadowColor="transparent";
 if(!ghost){
  c.fillStyle="#226379";c.fillRect(-.21,-.12,.39,.24);
  [[.185,-.13],[.185,.13],[-.185,-.13],[-.185,.13]].forEach(([x,y],i)=>{
   c.save();c.translate(x,y);c.rotate(-(angles?.[i]||0));c.fillStyle="#051c29";c.fillRect(-.054,-.024,.108,.048);
   c.strokeStyle="#a5ced6";c.lineWidth=1/scale;c.strokeRect(-.054,-.024,.108,.048);c.restore()
  })
 }
 arrowLine(c,[-.105,0],[.145,0],ghost?"#418e846b":"#facc68",ghost?.016:.029,.071);
 c.restore()
}
function sampleIndex(data,fraction){
 if(!replay)return Math.round(fraction*(data.length-1));
 const at=fraction*sliderTime();let a=0,b=data.length-1;
 while(a<b){const m=(a+b)>>1;if(data[m][0]<at)a=m+1;else b=m}
 return a>0&&at-data[a-1][0]<data[a][0]-at?a-1:a
}
function frame(){
 if(replay){
  const series=replay.series,k=sampleIndex(series,pct),r=series[k];
  return {k,pos:[r[1],r[2]],yaw:r[3],ref:r[4],r,time:r[0],angles:[r[11],r[13],r[15],r[17]]}
 }
 if(!plan)return null;
 const q=plan.poses[Math.round(pct*(plan.poses.length-1))];
 return {pos:q.slice(0,2),yaw:q[2],ref:q[2]}
}
function drawMap(fr){
 const [c,w,h]=canvasDpi($("map"));c.lineCap="round";c.lineJoin="round";
 const s=view.s,rects=raw.map.free_rects,objects=raw.map.objects||[];
 c.fillStyle="#eef3f5";c.fillRect(0,0,w,h);
 const unit=[.01,.025,.05,.1,.2,.25,.5,1,2,5,10,20,50].find(v=>v*s>=40)||100;
 const spacing=unit*s;
 for(let x=view.x%spacing;x<w;x+=spacing)for(let y=view.y%spacing;y<h;y+=spacing)disc(c,[x,y],1,"#cfdbdf");
 for(let r of rects)box(c,r,"#8da4b0",Math.min(11,.08*s+1));
 for(let r of rects)box(c,r,"#fdffff",.18);
 c.save();c.beginPath();
 for(const r of rects){let a=project(r),b=project(r.slice(2));c.rect(a[0],b[1],b[0]-a[0],a[1]-b[1])}
 c.clip();
 for(let x=view.x%spacing;x<w;x+=spacing)line(c,[x,0],[x,h],"#dce9ec",.8);
 for(let y=view.y%spacing;y<h;y+=spacing)line(c,[0,y],[w,y],"#dce9ec",.8);
 c.restore();
 for(const o of objects){
  const r=o.rect;box(c,r,"#b96653");box(c,r,o.kind==="overhang"?"#f1c6ad":"#d89579",-1.4);
  const a=project(r),b=project(r.slice(2));c.save();c.beginPath();c.rect(a[0],b[1],b[0]-a[0],a[1]-b[1]);c.clip();
  for(let x=a[0]-(a[1]-b[1]);x<b[0];x+=7)line(c,[x,a[1]],[x+a[1]-b[1],b[1]],"#7f352641",1);c.restore()
 }
 $("scale").style.width=spacing+"px";txt("scale",unit+" m");
 // Mark axes separately from the direction of travel.
 const ax=[w-45,49];arrowLine(c,ax,[ax[0],21],"#588190",1.6);arrowLine(c,ax,[w-18,49],"#588190",1.6);
 text(c,w-57,24,"Y","#446172",11);text(c,w-19,61,"X","#446172",11);
 if($("envelope").checked&&plan){
  let skip=Math.max(1,Math.ceil(36/(s*.045)));
  for(let i=0;i<plan.poses.length;i+=skip){const p=plan.poses[i];bodyIcon(c,project(p),p[2],s,null,true)}
  for(const p of raw.spins){
   const a=project(P(p.vertex));c.setLineDash([5,5]);disc(c,a,s*.320156,"#ca86321b","#c67a32",1.5);c.setLineDash([])
  }
 }
 if(L())line(c,project(P(sel)),project(P(sel+1)),"#24937e20",Math.max(12,Math.min(28,.23*s)));
 pathLine(c,points(),"#108572",3.5,[9,5]);
 for(let j=0;j<points().length-1;j++){
  let a=project(P(j)),b=project(P(j+1)),d=lengthOf(a,b);
  if(d>65){const t=base(a,b);let r=at(j,L(j)*.28);let mid=project(r);arrowLine(c,[mid[0]-5*Math.cos(t),mid[1]-5*Math.sin(t)],mid,"#008270",2.4)}
 }
 const list=headingList().slice();
 if(dirty&&L()){try{list[arrow<0?list.length:arrow]=inputArrow()}catch{}}
 for(let [i,a] of list.entries()){
  const j=a.segment;if(!P(j+1))continue;
  const A=project(at(j,a.start_m)),B=project(at(j,a.end_m)),color=i===arrow?"#c66e05":"#da8b21";
  line(c,A,B,"#e6a64945",15);line(c,A,B,color,4);
  const dir=degreesOf(a),fn=base(A,B);
  for(let u of [A,B]){const x=-Math.sin(fn)*9,y=Math.cos(fn)*9;line(c,[u[0]-x,u[1]-y],[u[0]+x,u[1]+y],color,2.6)}
  const n=Math.max(1,Math.floor(lengthOf(A,B)/58));
  for(let k=0;k<n;k++){
   const t=(k+.5)/n,u=[A[0]+t*(B[0]-A[0]),A[1]+t*(B[1]-A[1])],v=dir+t*((a.end_angle_deg??a.angle_deg)-a.angle_deg)*D;
   arrowLine(c,u,[u[0]+Math.cos(v)*28,u[1]-Math.sin(v)*28],color,2);
   if(a.axis==="device"){
    const aim=v+(dirty&&$("offset").value.trim()?+$("offset").value:raw.device_yaw_deg)*D;
    arrowLine(c,u,[u[0]+Math.cos(aim)*36,u[1]-Math.sin(aim)*36],"#008d9d",2)
   }
  }
  if(lengthOf(A,B)>104&&i===arrow){
   const mid=[(A[0]+B[0])/2,(A[1]+B[1])/2];
   const tag=(a.axis==="device"?"设备":"")+(a.type==="world"?"地图 ":"相对 ")+dec(a.angle_deg,0)+"°";
   let y=clamp(mid[1]+(Math.sin(dir)>0?1:-1)*Math.max(46,Math.min(95,.35*s+26)),51,h-35);
   c.fillStyle="#fff4da";c.beginPath();c.roundRect(mid[0]-49,y-12,98,24,6);c.fill();text(c,mid[0],y,tag,"#a45609",12)
  }
 }
 if(replay&&fr){
  const samples=replay.series.slice(0,fr.k+1).map(r=>[r[1],r[2]]);
  pathLine(c,samples,"#fff",5);pathLine(c,samples,"#296ad8",2.7);
  if($("estimate").checked&&fr.r.length>=36)pathLine(c,replay.series.slice(0,fr.k+1).map(r=>r.slice(30,32)),"#8d4cc0",2.2,[5,3])
 }
 const visited=new Map();
 points().forEach((p,i)=>{
  let key=p.join(",");if(!visited.has(key))visited.set(key,[]);visited.get(key).push(i)
 });
 for(const ids of visited.values()){
  const i=ids[0],p=project(P(i)),r=ids.length>1?14:10;
  const fill=ids.includes(vertex)?"#d38e27":i==0?"#047a63":i==points().length-1?"#314e67":"#f7fffe";
  disc(c,p,r,fill,"#207766",1.7);text(c,...p,ids.map(i=>i+1).join("/"),fill==="#f7fffe"?"#056454":"white",11);
  const sp=raw.spins.find(a=>ids.includes(a.vertex));
  if(sp)text(c,p[0],p[1]-26,(sp.delta_deg>0?"↶ ":"↷ ")+Math.abs(sp.delta_deg)+"°","#ab5d0b",13)
 }
 if(fr){
  const p=project(fr.pos);bodyIcon(c,p,fr.yaw,s,fr.angles);
  arrowLine(c,p,[p[0]+Math.cos(fr.ref)*(.25*s+16),p[1]-Math.sin(fr.ref)*(.25*s+16)],"#d97d00",2.4);
  if(headingList().some(a=>a.axis==="device")){
   const a=fr.yaw+raw.device_yaw_deg*D,l=.30*s+24;
   arrowLine(c,p,[p[0]+l*Math.cos(a),p[1]-l*Math.sin(a)],"#00b8c5",3.4,9)
  }
  if($("estimate").checked&&fr.r?.length>=36){
   const u=project(fr.r.slice(30,32)),angle=fr.r[23];
   disc(c,u,4,"#8d4cc0","white",1.3);
   arrowLine(c,u,[u[0]+Math.cos(angle)*(.25*s+7),u[1]-Math.sin(angle)*(.25*s+7)],"#a56be2",2.4)
  }
 }
 if(tool==="draw"&&points().length&&mouseXY)line(c,project(points().at(-1)),project(mouseXY),"#597c87",1.5,[4,5]);
 if(ray)arrowLine(c,project(ray.a),project(ray.b),"#d6780d",3.4);
 Reserve.overlay(c);
 if(plan?.warning){
  const seen=new Set();
  for(const p of plan.warning.locations){
   const key=p.xy.join(",");if(seen.has(key))continue;seen.add(key);
   const screen=project(p.xy);disc(c,screen,19,"#e64b2430","#bf3e22",2.4);text(c,...screen,"!","#b4341b",18)
  }
 }
 if(err&&Number.isInteger(err.segment)&&L(err.segment)){
  const p=project(at(err.segment,err.witness_at_m??err.at_m??0));disc(c,p,23,"#e64b2438","#cf4224",2);text(c,...p,"!","#b23424",20)
 }
}
function drawTimeline(){
 const [c,w,h]=canvasDpi($("chart")),data=replay?replay.series:plan?.poses;
 if(!data?.length){text(c,w/2,h/2,"手绘或导入路径后进行包络检查","#78909c",12);return}
 const tmax=sliderTime();
 const toX=(x)=>31+(w-42)*x;
 if(!smooth||smooth.data!==data){
  const actual=[],reference=[];
  for(let i=0;i<data.length;i++){
    let a=data[i][replay?3:2],b=data[i][replay?4:2];
    if(i)a=actual[i-1]+norm(a-actual[i-1]);
    // A target at exactly pi is ambiguous; the signed command belongs to the planned spin.
    let goal=a+norm(b-a);
    if(i&&Math.abs(goal-reference[i-1])>Math.PI+1e-5)goal+=Math.round((reference[i-1]-goal)/(2*Math.PI))*2*Math.PI;
    actual.push(a);reference.push(goal)
  }
  smooth={data,actual,reference}
 }
 const val=(i,ref)=>(ref?smooth.reference:smooth.actual)[i]/D;
 let lo=0,hi=0;
 for(let i=0;i<data.length;i++){const a=val(i,true),b=val(i,false);lo=Math.min(a,b,lo);hi=Math.max(a,b,hi)}
 lo=Math.floor((lo-.01)/30)*30;hi=Math.ceil((hi+.01)/30)*30;
 if(lo==0&&hi==0){lo=-5;hi=5}
 const yy=y=>10+(h-21)*(hi-y)/(hi-lo);
 for(const a of replay?.metrics?.angles||[]){if(a.start_s==null)continue;
  c.fillStyle=a.ok?"#fbf1db":"#ffe4d8";c.fillRect(toX(a.start_s/tmax),4,toX(a.end_s/tmax)-toX(a.start_s/tmax),h-8)}
 for(let y of [lo,(lo+hi)/2,hi]){let row=yy(y);line(c,[31,row],[w-6,row],"#dbe5e9",1,[3,3]);text(c,27,row,dec(y,0)+"°","#718491",10,"right","500")}
 for(let ref of replay?[true,false]:[true]){
  let last=null;c.beginPath();
  for(let i=0;i<data.length;i++){
   let x=toX(replay?data[i][0]/tmax:i/(data.length-1)),y=val(i,ref);if(last==null||Math.abs(last-y)>180)c.moveTo(x,yy(y));else c.lineTo(x,yy(y));last=y
  }
  c.lineWidth=ref?3:1.7;c.strokeStyle=ref?"#e79c32":"#2262bc";c.stroke()
 }
 let k=sampleIndex(data,pct);line(c,[toX(pct),3],[toX(pct),h-3],"#183f54",1.3);disc(c,[toX(pct),yy(val(k,false))],4,"#285fb9","white")
}
function paint(){
 if(!raw||!view)return;
 const fr=frame(),r=fr?.r;
 if(orbit)Orbit.draw(raw,plan,fr,replay);else drawMap(fr);
 drawTimeline();
 $("feedback").hidden=!r;$("previous").disabled=$("following").disabled=!r;
 $("deviceReading").hidden=!fr||!headingList().some(a=>a.axis==="device");
 if(!$("deviceReading").hidden)txt("deviceReading","青色设备轴 "+dec(norm(fr.yaw+raw.device_yaw_deg*D)/D,2)+"°　·　"+(r?"实际":"预览")+"车头 "+dec(norm(fr.yaw)/D,2)+"°　·　金色参考车头 "+dec(norm(fr.ref)/D,2)+"°");
 $("faultBand").hidden=!replay?.fault;
 if(replay?.fault){
  const m=replay.fault,t=r[0],elapsed=t-m.fault_time_s;
  let label=t<m.fault_time_s?"正常运行":t<m.trigger_s?"输入中断":r[34]?"已触发停车":"已释放控制权";
  if(pct>=.999&&m.confirmed_end)label="已确认停稳交权";
  txt("faultBand",label+" · "+(replay.profile==="freeze_pose"?"位姿冻结":"扫描中断")+" "+(elapsed>=0?"+":"")+dec(elapsed)+" s · 最大位移 "+dec(m.drift_mm,1)+" mm")
 }
 if(r&&$("feedback").open){
  $("posePanel").hidden=r.length<36;
  if(r.length>=36){
   txt("poseOffset","位置差 "+dec(1000*lengthOf(fr.pos,r.slice(30,32)),1)+" mm");
   txt("angleOffset","航向差 "+dec(norm(r[23]-fr.yaw)/D,2)+"°");
   txt("authority",r[34]?(r[35]?"退出中 · 仍持权":"自动持权"):"自动未持权");
   txt("publicXY","估计 ("+dec(r[30],3)+", "+dec(r[31],3)+") m");
   txt("truthXY","真值 ("+dec(r[1],3)+", "+dec(r[2],3)+") m");
   txt("cursorDiff","控制器引导段 "+(r[32]+1)+" / 真值引导段 "+(r[33]+1)+" · 分段判据和时钟不同，瞬时差异可能正常");
   $("cursorDiff").classList.toggle("alert",Math.abs(r[32]-r[33])>1)
  }
  txt("intent","请求 "+(M[r[8]]||"—")+" · 记录段 S"+(r[10]+1));
  txt("goalYaw","规划车头 "+dec(norm(r[4])/D,1)+"°");txt("age","位姿年龄 "+dec(r[24],0)+" ms");
  for(let j=0;j<4;j++){txt("d"+j,dec(fr.angles[j]/D,1));txt("w"+j,dec(r[19+j],1))}
 }
 txt("clock",replay?dec(r[0],2)+" / "+dec(replay.metrics.elapsed_s,2)+" s":Math.round(pct*100)+"%");
 txt("velocity",dec(r?.[6],3));txt("yaw",fr?dec(norm(fr.yaw)/D,1):"—");txt("mode",r?M[r[7]]:"—");txt("gap",r?dec(1000*r[9],1):"—");txt("cte",r?dec(1000*r[5],1):"—")
}
function toggle3d(value){
 if(value&&!Orbit.init()){notify("当前浏览器未启用 WebGL 2，可使用平面回放或观看仿真视频。");return}
 orbit=value;
 $("map").hidden=value;$("orbit").hidden=!value;txt("three",value?"2D 编辑":"3D 视图");
 $("scale").hidden=$("xy").hidden=value;
 document.querySelectorAll("[data-tool]").forEach(b=>b.classList.toggle("on",!orbit&&b.dataset.tool==tool));
 if(value){Orbit.reset();txt("tip","拖动旋转视角 · 滚轮缩放 · 实跑时轮组姿态取自 MuJoCo qpos")}
 paint()
}
function bind(){
 const m=$("map");
 m.addEventListener("pointerdown",ev=>{
  stop();m.setPointerCapture(ev.pointerId);
  const p=world(ev,tool==="draw"),j=points().map(a=>lengthOf(a,p)).findIndex(d=>d*view.s<13),f=nearest(p);
  if(tool==="pan"||ev.button==1){drag={pan:true,x:ev.clientX,y:ev.clientY};return}
  if(tool==="draw"){appendPoint(p);return}
  if(tool==="arrow"){
   if(f.d*view.s>24)return notify("请从路径线上按住，再拖出朝向");
   if(f.j!==sel)activateSegment(f.j);ray={a:f.q,b:p};return
  }
  if(j>=0){setVertex(j);drag={j,start:p,orig:clone(points()),snapshot:JSON.stringify(raw)};return}
  if(f.d*view.s<25)activateSegment(f.j);else{vertex=-1;render();paint()}
 });
 m.addEventListener("pointermove",ev=>{
  const p=world(ev,tool==="draw");mouseXY=p;txt("xy","X "+dec(p[0])+"   Y "+dec(p[1])+" m");
  if(ray)ray.b=p;
  if(drag?.pan){view.x+=ev.clientX-drag.x;view.y+=ev.clientY-drag.y;drag.x=ev.clientX;drag.y=ev.clientY}
  if(drag&&drag.j!=null&&lengthOf(drag.start,p)*view.s>3){
   if(!drag.moved){drag.moved=true;remember();invalidate()}
   const old=P(drag.j),before=clone(raw.path);
   raw.path[drag.j]=p;
   for(const a of headingList()){let j=a.segment;
    if((j===drag.j||j+1===drag.j)&&Math.abs(a.end_m-lengthOf(before[j],before[j+1]))<1e-6)a.end_m=L(j)}
  }
  if(ray||drag||tool==="draw")drawMap(frame())
 });
 function end(){
  if(ray){
   if(lengthOf(ray.a,ray.b)*view.s>7){
    const frameAngle=$("basis").value==="world"?0:base(P(sel),P(sel+1));
    $("angle").value=dec(norm(base(ray.a,ray.b)-frameAngle)/D,1);saveArrow()
   }
   ray=null
  }
  if(drag?.moved)update();
  drag=null;paint()
 }
 m.addEventListener("pointerup",end);m.addEventListener("pointercancel",end);
 m.addEventListener("pointerleave",()=>{mouseXY=null;txt("xy","单位  m");if(!orbit)drawMap(frame())});
 m.addEventListener("wheel",ev=>{ev.preventDefault();let [a,b]=world(ev),[x,y]=coords(ev);view.s=clamp(view.s*Math.exp(-ev.deltaY*.0012),5,1400);view.x=x-a*view.s;view.y=y+b*view.s;paint()},{passive:false});
 m.ondblclick=()=>{if(tool==="draw")finishDraw()};
 const chart=$("chart");chart.onpointerdown=ev=>{stop();chart.setPointerCapture(ev.pointerId);seek((coords(ev,chart)[0]-31)/(chart.clientWidth-42))};
 chart.onpointermove=ev=>{if(chart.hasPointerCapture(ev.pointerId))seek((coords(ev,chart)[0]-31)/(chart.clientWidth-42))};
 new ResizeObserver(()=>{if(raw){resetView();paint()}}).observe($("surface"))
}
bind();setup();
