"use strict";
const $=id=>document.getElementById(id),D=window.WALL,LIVE=/^https?:$/.test(location.protocol);
const colors=["#245dc1","#00846c"],PAL=["#245dc1","#00846c","#9663bb"],rad=Math.PI/180;
const title=m=>D.names[m]||m,why=q=>D.reasons[q]||q,fmt=(v,k=2)=>v==null?"—":Number(v).toFixed(k);
const sign=(v,k=2)=>(v>0?"+":"")+fmt(v,k),clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const add=(id,v,name)=>$(id).add(new Option(name,v)),put=(id,value)=>$(id).textContent=value;
const tags=new Map(),memory=new Map(),rows=D.runs.map(x=>Object.fromEntries(D.keys.map((k,i)=>[k,x[i]])));
rows.forEach(r=>tags.set(r.tag,r));window.cacheWall={};
const signals={native:"D3 原始测距",valid:"已知墙面",overlap:"相邻扫描核对",missing:"回波不足",ambiguous:"方向分散",no_wall:"无已知墙面",innovation:"变化过大",
 short:"线段太短",wrong_axis:"方向冲突",timing:"时间异常",invalid:"无效输入",insufficient:"几何不足",waiting:"等待"};
const idx={xy:14,yaw:12,gap:15,speed:16,age:17};
const val=(f,m)=>m==="body"?Math.atan2(Math.sin(f[3]-f[10]),Math.cos(f[3]-f[10]))/rad:f[idx[m]];
let pair=[],current=0,limit=0,selected={},eventTime=0,serial=0,last=0,running=false,page=0,visible=[],axis=[],lastPlot="";
function pause(){running=false;put("play","▶");$("play").setAttribute("aria-label","播放")}
function play(){
 if(!pair.length)return;
 if(running){pause();return}
 if(current>=limit)current=0;
 running=true;put("play","Ⅱ");$("play").setAttribute("aria-label","暂停");last=performance.now();
 requestAnimationFrame(tick)
}
function tick(now){
 if(!running)return;
 current=Math.min(limit,current+Math.min(.15,(now-last)/1000)*+$("pace").value);
 last=now;draw();
 if(current>=limit)pause();else requestAnimationFrame(tick)
}
function indexAt(list,t){
 let l=0,r=list.length;
 while(l<r){const n=(l+r)>>1;if(list[n][0]<=t+1e-6)l=n+1;else r=n}
 return l-1
}
const frame=(q,t=current)=>q.series[Math.max(0,indexAt(q.series,t))];
function seek(t,stop=true){if(!pair.length)return;if(stop)pause();current=clamp(t,0,limit);draw()}
function laneName(q){
 if(q.profile.startsWith("blank_"))return "回波中断";
 if(q.profile==="check_zero"&&pair.some(item=>item.profile.startsWith("blank_")))return "持续接收";
 return title(q.method)
}
function laneCode(q){return pair.length===2&&pair[0].method===pair[1].method?laneName(q):q.method}
function show(id,on){$(id).hidden=!on}
function bytes(v){const bin=atob(v),a=new Uint8Array(bin.length);for(let i=0;i<a.length;i++)a[i]=bin.charCodeAt(i);return a}
async function fetchRun(tag){
 if(memory.has(tag))return memory.get(tag);
 let encoded;
 if(D.offline.includes(tag)){
  encoded=await new Promise((resolve,reject)=>{
   if(cacheWall[tag]){resolve(cacheWall[tag]);return}
   const s=document.createElement("script");s.src="bundle/"+encodeURIComponent(tag)+".js";
   s.onload=()=>{resolve(cacheWall[tag]);s.remove()};s.onerror=()=>reject(Error("离线回放文件无法读取。"));document.head.appendChild(s)
  })
 }else if(LIVE){
  const r=await fetch("/api/scan/"+encodeURIComponent(tag));if(!r.ok)throw Error("未读到本机试次，或原始记录校验未通过。");encoded=await r.text()
 }else throw Error("该试次需启动墙面校正仿真才能查看。");
 if(!window.DecompressionStream)throw Error("当前浏览器缺少解压支持，请使用新版 Edge 或 Chrome。");
 const data=await new Response(new Blob([bytes(encoded)]).stream().pipeThrough(new DecompressionStream("gzip"))).json();
 if(data.tag!==tag)throw Error("试次标识与记录不一致。");
 for(const p of data.scans){p[12]=new Uint16Array(bytes(p[12]).buffer);if(p[15])p[15]=new Uint16Array(bytes(p[15]).buffer)}
 if(memory.size>=8)memory.delete(memory.keys().next().value);
 memory.set(tag,data);return data
}
function loadError(err){put("message",err.message||String(err));console.error(err)}
function badge(q){return '<span class="badge '+(q.ok?"":"bad")+'">'+why(q.failure)+'</span>'}
function trialURL(q,time){return "../?trial="+encodeURIComponent(q.tag)+"&at="+fmt(time)}
async function openCase(item){
 const n=++serial;pause();put("message","正在解包归档试次…");
 try{
  const list=await Promise.all(item.tags.map(fetchRun));
  if(n!==serial)return;
  if(list.length>1&&(list[0].initial!==list[1].initial||JSON.stringify(list[0].path)!==JSON.stringify(list[1].path)))throw Error("配对初态或原线不同，已取消叠加。");
  for(const button of document.querySelectorAll("[data-example]"))button.setAttribute("aria-pressed",String(button.dataset.example===item.id));
  selected=item;pair=list;limit=Math.max(...pair.map(x=>+x.metrics.elapsed_s));$("range").max=limit;
  put("duration",fmt(limit)+" s");put("lead",item.lead);put("title",pair[0].scene+" · 车体实际轨迹");
  show("video",!!item.movie);if(item.movie)$("video").href="movies/"+item.movie+".mp4";
  const deviceOK=pair.some(q=>q.axisTrace?.length);
  $("metric").querySelector('[value="device"]').disabled=!deviceOK;
  if(LIVE){
    const shared=item.id==="shared";
    const target=pair.at(-1),editable=["fresh_service","fresh_common","fresh_phase","fresh_corner","fresh_join","fixed_body","fixed_shared","fresh_entry","fresh_tour"].includes(target.profile);
    $("editor").href=editable?"../?draw="+encodeURIComponent(target.tag):shared?"../?case=DeviceRight&setup=shared":"../?case=P1&studio=1";
    put("editor",editable?"编辑这条折线 ↗":shared?"编辑同机任务 ↗":"绘制新路径 ↗")
  }
  $("metric").value=!deviceOK&&item.metric==="device"?"body":item.metric;eventTime=item.at??Math.min(limit*.88,pair.at(-1).abort??pair.at(-1).events[0]?.peak_s??limit*.36);
  $("scanChoice").replaceChildren();
  pair.forEach((q,i)=>add("scanChoice",i,laneName(q)));
  $("scanChoice").value=String(pair.length-1);
  const retarget=pair.flatMap((q,i)=>q.scans.filter(s=>s[16]).map(s=>[s[0],i])).sort((a,b)=>a[0]-b[0]);
  show("resample",retarget.length>0);
  $("resample").onclick=()=>{
   if(!retarget.length)return;
   const [at,side]=retarget.find(e=>e[0]>current+.001)||retarget[0];
   $("scanChoice").value=String(side);seek(at)
  };
  for(const [i,box] of ["a","b"].entries()){
   const q=pair[i];show(box,!!q);put("map"+box.toUpperCase(),q?laneCode(q):"");
   if(!q)continue;
   $(box).innerHTML='<div class="who"><strong>'+laneName(q)+'</strong><small>'+q.method+'　/　'+q.seed+
    '</small></div><div class="measure"><span>位置误差</span><b id="xy'+i+'"></b></div><div class="measure"><span>航向误差</span><b id="yaw'+i+
    '"></b></div><div class="measure"><span>真实净空</span><b id="gap'+i+'"></b></div><div class="end" title="整次任务的最终验收结果">'+badge(q.metrics)+
    (LIVE?'<a id="detail'+i+'" href="../">三维回放 ↗</a>':'<div class="dim">'+(q.metrics.released?"已交权":"未交权")+'</div>')+'</div>'
  }
  const notes=[...new Set(pair.map(x=>x.placement?.text||x.note).filter(Boolean))];
  put("message",notes.join("　"));$("example").value=item.id||"individual";
  const url=new URL(location.href);url.search="";url.searchParams.set(item.id?"case":"record",item.id||item.tags.at(-1));
  if(LIVE)history.replaceState(null,"",url.pathname+url.search);
  lastPlot="";seek(eventTime)
 }catch(e){if(n===serial)loadError(e)}
}
function context(id){
 const el=$(id),dpr=Math.min(2,window.devicePixelRatio||1),w=el.clientWidth,h=el.clientHeight;
 if(el.width!==Math.round(w*dpr)||el.height!==Math.round(h*dpr)){el.width=Math.round(w*dpr);el.height=Math.round(h*dpr)}
 const c=el.getContext("2d");c.setTransform(dpr,0,0,dpr,0,0);c.clearRect(0,0,w,h);c.lineCap="round";c.lineJoin="round";
 c.font="12px Consolas, monospace";return[c,w,h]
}
function line(c,pts,color,width=1,dash=[]){
 if(pts.length<2)return;c.strokeStyle=color;c.lineWidth=width;c.setLineDash(dash);c.beginPath();
 c.moveTo(...pts[0]);for(let k=1;k<pts.length;k++)c.lineTo(...pts[k]);c.stroke();c.setLineDash([])
}
function dot(c,x,y,r,col){c.fillStyle=col;c.beginPath();c.arc(x,y,r,0,Math.PI*2);c.fill()}
function arrow(c,x,y,angle,len,col,w=2){
 c.save();c.translate(x,y);c.rotate(-angle);line(c,[[0,0],[len,0]],col,w);
 const h=Math.max(4,Math.min(len*.32,8));line(c,[[len-h,h*.68],[len,0],[len-h,-h*.68]],col,w);c.restore()
}
const down=id=>$(id).getAttribute("aria-pressed")==="true";
function map(){
 const [c,w,h]=context("plan"),ref=pair[0],f=frame(pair.at(-1)),local=down("zoom");
 const path=ref.path,x=path.map(q=>q[0]),y=path.map(q=>q[1]);
 const xc=local?f[1]:(Math.max(...x)+Math.min(...x))/2,yc=local?f[2]:(Math.max(...y)+Math.min(...y))/2;
 const k=local?Math.min(w/2.1,h/1.65):Math.min((w-34)/(Math.max(...x)-Math.min(...x)+1.45),(h-22)/(Math.max(...y)-Math.min(...y)+1.55));
 const at=(a,b)=>[w/2+(a-xc)*k,h/2-(b-yc)*k];
 const boxes=(rects,fill)=>{c.fillStyle=fill;for(const [a,b,z,d] of rects)c.fillRect(...at(a,d),(z-a)*k+.4,(d-b)*k+.4)};
 boxes(ref.free,"#ffffff");
 const spacing=k>130?.25:k>46?.5:1;
 for(let i=Math.floor((xc-w/2/k)/spacing)*spacing;i<xc+w/2/k;i+=spacing){
  const [u]=at(i,0);line(c,[[u,0],[u,h]],"#dce7ec88")
 }
 for(let i=Math.floor((yc-h/2/k)/spacing)*spacing;i<yc+h/2/k;i+=spacing){
  const [,v]=at(0,i);line(c,[[0,v],[w,v]],"#dce7ec88")
 }
 boxes(ref.walls,"#b8cbd0");boxes(ref.objects||[],"#bc8465");
 line(c,path.map(p=>at(...p)),"#94aaba",4,[7,5]);
 for(const r of ref.arrows){
  const a=path[r.segment],b=path[r.segment+1],len=Math.hypot(b[0]-a[0],b[1]-a[1]);if(!len)continue;
  const on=t=>at(a[0]+t/len*(b[0]-a[0]),a[1]+t/len*(b[1]-a[1]));
  line(c,[on(r.start),on(r.end)],"#f1b33791",10);
  for(const d of [.16,.50,.84])arrow(c,...on(r.start+(r.end-r.start)*d),r.yaw0+(r.yaw1-r.yaw0)*d+(r.axis==="device"?(ref.plannedDevice??ref.device)*rad:0),clamp(.31*k,13,32),"#c67611",2.3)
 }
 for(const [i,p] of path.entries()){const a=at(...p);dot(c,...a,5,"#fff");dot(c,...a,3.4,"#385767")}
 for(const [i,q] of pair.entries()){
  const last=Math.max(0,indexAt(q.series,current)),g=q.series[last],rows=q.series.slice(0,last+1);
  if(down("raw"))line(c,rows.map(z=>at(z[4],z[5])),"#9251bb",1.8,[4,6]);
  if(down("fit")){line(c,rows.map(z=>at(z[7],z[8])),"#cf554e",1.6,[3,4]);dot(c,...at(g[7],g[8]),4,"#cf554e")}
  line(c,rows.map(z=>at(z[1],z[2])),colors[i],i===0?4.2:2.8,i===0?[7,3]:[]);
  if(down("raw")){dot(c,...at(g[4],g[5]),3.5,"#9251bb");arrow(c,...at(g[4],g[5]),g[6],clamp(.33*k,14,42),"#9251bb",1.5)}
  const a=at(g[1],g[2]);
  c.save();c.translate(...a);c.rotate(-g[3]);c.fillStyle=colors[i]+"42";c.strokeStyle=colors[i];c.lineWidth=2.2;
  c.fillRect(-.25*k,-.20*k,.5*k,.4*k);c.strokeRect(-.25*k,-.20*k,.5*k,.4*k);c.restore();
  arrow(c,...a,g[3],clamp(.40*k,18,58),colors[i],3);dot(c,...a,3.5,colors[i]);
  if(q.device!=null&&q.arrows.some(z=>z.axis==="device")){
   arrow(c,...a,g[3]+q.device*rad,clamp(.51*k,28,70),"#6244bb",3.6);
   if(i===pair.length-1){
    c.fillStyle="#5836a6";c.textAlign="right";c.font="bold 12px sans-serif";
    const degrees=r=>Math.atan2(Math.sin(r),Math.cos(r))/rad;
    c.fillText("车头 "+fmt(degrees(g[3]),1)+"°　设备 "+fmt(degrees(g[3]+q.device*rad),1)+"°",w-12,19);
    c.textAlign="left"
   }
  }
 }
 const scale=k>220?.25:k>100?.5:1;
 c.fillStyle="#ffffffeb";c.fillRect(10,h-31,scale*k+65,23);
 line(c,[[18,h-20],[18+scale*k,h-20]],"#355262",2);c.fillStyle="#355262";c.fillText(scale+" m",25+scale*k,h-16);
 c.fillText("Y ↑",12,18);c.fillText("X →",12,34)
}
function scan(){
 const [c,w,h]=context("scanner"),q=pair[+$("scanChoice").value]||pair.at(-1);
 const t=Math.min(current,q.metrics.elapsed_s),j=indexAt(q.scans,t),r=q.scans[j];
 const range=q.spec?.range_m??1.7,k=Math.min(h,w)/(2*range+.42),x=w/2,y=h/2;
 c.strokeStyle="#375864";c.lineWidth=1;c.fillStyle="#85a9b3";c.font="11px Consolas";
 for(let radius=range>2.1?1:.5;radius<range-.05;radius+=range>2.1?1:.5){c.beginPath();c.arc(x,y,k*radius,0,Math.PI*2);c.stroke();c.fillText(radius+"m",x+radius*k+4,y+12)}
 const half=k*range;
 line(c,[[x,y-half],[x,y+half]],"#355260");line(c,[[x-half,y],[x+half,y]],"#355260");
 c.textAlign="right";c.fillText(range.toFixed(1)+" m",w-13,20);c.textAlign="left";
 arrow(c,x,y,Math.PI/2,21,"#ffcd69",2.6);dot(c,x,y,3.6,"#fbd390");
 if(!r){put("signal","");put("echo",q.scans.length?"等待扫描到达":"此方案未接入附加测距");return}
 const age=Math.max(0,t-r[1]),phase=r[16];
 const status=phase?.[3]?"邻束更新 · "+r[4]+" 区":r[2]==="ambiguous"&&r[4]<3?"扇区不足 · "+r[4]+"/3":signals[r[2]]||r[2];
 put("signal",age>.20001?"超过 200 ms":status);
 $("signal").style.color=(age<=.20001&&["valid","overlap"].includes(r[2]))?"#92efd3":"#ffb59b";
 if(r[15]){
  c.fillStyle="#ed976d";
  for(let i=0;i<r[12].length;i++){
   const d=k*.002*r[12][i];if(!d)continue;
   const a=2*Math.PI*i/r[12].length;
   c.fillRect(x-d*Math.sin(a)-1.25,y-d*Math.cos(a)-1.25,2.5,2.5)
  }
 }
 const values=r[15]||r[12];c.fillStyle=r[2]==="overlap"?"#91bfff":"#64e6cc";
 for(let i=0;i<values.length;i++){
  const d=k*.002*values[i];if(!d)continue;
  const a=2*Math.PI*i/values.length;c.fillRect(x-d*Math.sin(a)-1.15,y-d*Math.cos(a)-1.15,2.3,2.3)
 }
 c.fillStyle="#bdd0d8";c.fillText("0° ↑",13,20);c.fillText(r[15]?"橙 原始   绿 首束时刻":"720 × 0.5°",13,h-13);
 c.textAlign="right";c.fillText("t = "+fmt(r[1])+"s",w-13,h-13);
 const support=phase?(phase[3]?"采用":"待核")+"弦 <b>"+phase[0]+" + "+phase[1]+"</b>":r[2]==="native"?"原始测距":r[2]==="overlap"?"重合 <b>"+r[6]+"</b>":r.length>13?"保留弦 <b>"+r[14]+"/"+r[13]+"</b>":"匹配弦 <b>"+r[5]+"</b>";
 $("echo").innerHTML="<span>回波 <b>"+r[7]+"</b></span><span>"+support+"</span><span>帧龄 <b>"+fmt(age*1000,0)+" ms</b></span>"
}
function chart(){
 const [c,w,h]=context("curve"),m=$("metric").value;
 const key=pair.map(r=>r.tag).join()+"-"+m;
 if(lastPlot!==key){
  const ys=m==="device"?pair.flatMap(q=>(q.axisTrace||[]).flatMap(z=>z.points.map(p=>p[1]))):pair.flatMap(q=>q.series.map(x=>val(x,m)));
  let lo=Math.min(0,...ys),hi=Math.max(.01,...ys);
  if(m==="yaw"||m==="body"||m==="device"){hi=Math.max(3.5,Math.max(Math.abs(lo),hi)*1.1);lo=-hi}
  else hi=Math.max(hi*1.1,m==="age"?220:0,m==="gap"?74:0);
  axis=[lo,hi];lastPlot=key
 }
 const [lo,hi]=axis,left=48,top=10,bottom=h-22;
 const sx=t=>left+(w-left-13)*t/limit,sy=q=>bottom-(bottom-top)*(q-lo)/(hi-lo);
 for(const a of (m==="device"?pair.at(-1).axisTrace.map(a=>({start_s:a.from_s,end_s:a.to_s})):pair.at(-1).events)){c.fillStyle="#f8cf7a38";c.fillRect(sx(a.start_s),top,sx(a.end_s)-sx(a.start_s),bottom-top)}
 c.font="11px Consolas, monospace";
 for(const n of [lo,(lo+hi)/2,hi]){
  line(c,[[left,sy(n)],[w-13,sy(n)]],"#dee7ea");c.textAlign="right";c.fillStyle="#506b78";c.fillText(fmt(n,hi>=10?0:hi<1?2:1),left-7,sy(n)+4)
 }
 for(const q of pair)for(const s of q.scans)if(s[16]){
  const kept=s[16][3];dot(c,sx(s[0]),top+3,3,kept?"#007861":"#b35232")
 }
 const thresholds=m==="age"?[200]:m==="gap"?[53]:m==="body"||m==="device"?[3,-3]:[];
 for(const n of thresholds)line(c,[[left,sy(n)],[w-13,sy(n)]],"#bf6144bd",1.15,[4,5]);
 c.textAlign="center";const num=w>750?10:5;
 for(let i=0;i<=num;i++){const t=i*limit/num;c.fillText(fmt(t,1),sx(t),h-5)}
 if(m==="device"){
  const labels=[];
  for(const [i,q] of pair.entries()){
   let at=null;
   for(const zone of q.axisTrace||[]){
    if(zone.points.length>1)line(c,zone.points.map(pt=>[sx(pt[0]),sy(pt[1])]),colors[i],i?1.9:2.2);
    if(zone.points.length&&current>=zone.from_s&&current<=zone.to_s){
     at=zone.points[Math.max(0,indexAt(zone.points,current))];
     dot(c,sx(at[0]),sy(at[1]),4.2,colors[i])
    }
   }
   const peak=q.axisTrace?.length?fmt(Math.max(...q.axisTrace.map(z=>z.peak_deg)),3)+"°":"—";
   labels.push('<span class="v'+(i?"b":"a")+'">'+laneCode(q)+"　"+(at?fmt(at[1],3)+"°":"区间外")+" · 峰值 "+peak+"</span>")
  }
  line(c,[[sx(current),top],[sx(current),bottom]],"#193644",1.5);
  $("cursor").innerHTML=labels.join("");return
 }
 for(const [i,q] of pair.entries()){
  line(c,q.series.map(row=>[sx(row[0]),sy(val(row,m))]),colors[i],i?1.9:2.2);
  const row=frame(q);dot(c,sx(row[0]),sy(val(row,m)),4.2,colors[i])
 }
 line(c,[[sx(current),top],[sx(current),bottom]],"#193644",1.5);
 $("cursor").innerHTML=pair.map((q,i)=>'<span class="v'+(i?"b":"a")+'">'+laneCode(q)+"　"+fmt(val(frame(q),m),m==="speed"?3:2)+(current>q.metrics.elapsed_s+.001?" 末帧":"")+"</span>").join("")
}
function draw(){
 if(!pair.length)return;
 $("range").value=current;put("clock",fmt(current)+" s");
 const parts=[];
 for(let i=0;i<pair.length;i++){
  const q=pair[i],f=frame(q),z=q.metrics;
  for(const [k,v,u] of [["xy",fmt(f[14],1),"mm"],["yaw",sign(f[12]),"°"],["gap",fmt(f[15],1),"mm"]])$(k+i).innerHTML=v+"<small>"+u+"</small>";
  if(LIVE)$("detail"+i).href=trialURL(q,Math.min(current,z.elapsed_s));
  let sub=(current>=z.elapsed_s-.001?"已结束，"+(z.released?"完成交权":"未确认交权"):f[20]?"停车中":f[19]?"有控制权":"未持有控制权");
  const stamp=f.length>26?(f[26]<0?" · 暂无有效扫描":" · 有效扫描 "+fmt(f[26],0)+" ms"+(f[27]?"":"（未启用）")):"";
  parts.push(laneCode(q)+"　"+sub+" · "+fmt(f[16],3)+" m/s"+stamp)
 }
 const m=$("metric").value;
 put("note",parts.join("　　 /　　 ")+"　　"+(m==="device"?"设备误差只画在强制区内。线条每 20 ms 取样，峰值按 1 ms 真值验收。":m==="body"?"橙带为右侧强制区，红虚线标出 ±3°。":m==="gap"?"红线为 53 mm 真值保护。69 mm 是独立预测值。":m==="age"?"红线为 200 ms 时效要求。":"橙带为右侧强制区。提前结束的一侧保留末帧。"));
 map();scan();chart()
}

function motionRows(id,values,direct=false){
 const units=[
  ["no_motion_s","近停时间 s",1],["dense_rms_m","横向 RMSE mm",1000],
  ["jerk_rms_m_s3","加加速度 RMS m/s³",1],["slip_mean_m_s","轮胎侧滑 mm/s",1000],
  ["steering_total_deg","每轮累计转角 °",1],["elapsed_s","任务时间 s",1],["clearance_mm","最小净空 mm",1],
  ["rotating_s","低平移转动 s",1],["xy_still_s","低平移合计 s",1],["swing_120_n","舵轮大幅回转的近停段数",1]
 ];
 const text=[];
 for(const [key,name,k] of units){
   const v=values.find(t=>t.metric===key);
   if(!v||v.delta==null)continue;
   const [a,b,low,high,n]=direct?[v.mean_b,v.mean_a,v.lower,v.upper,v.finite]:[v.mean_source,v.mean_variant,v.low,v.high,v.n];
   const digit=key==="steering_total_deg"?1:3;
   const ci=low==null||high==null?"—":"["+sign(low*k,digit)+", "+sign(high*k,digit)+"]";
   text.push("<tr><td>"+name+"</td><td>"+fmt(a*k,digit)+"</td><td>"+fmt(b*k,digit)+"</td><td>"+sign(v.delta*k,digit)+"</td><td>"+ci+"</td><td>"+n+"</td></tr>")
 }
 $(id).innerHTML=text.join("");$(id).closest("details").hidden=!text.length
}

function showDirect(){
 const g=D.direct?.[+$("dcase").value];
 if(!g)return;
 const p=g.pair;
 $("direct").hidden=false;
 $("drows").innerHTML=[g.source,g.variant].map(r=>{
  const row=[r.method,r.passed+" / "+r.n+"　"+fmt(r.rate,1)+"%",r.collisions,r.unreleased,fmt(r.worst_passed_angle_deg,3),fmt(r.worst_waypoint_mm),fmt(r.worst_center_drift_mm),fmt(r.passed_rms_mm)];
  return "<tr>"+row.map(v=>"<td>"+v+"</td>").join("")+"</tr>"
 }).join("");
 put("dtext","成功率差 "+sign(p.delta,1)+" 个百分点，95% 配对区间 ["+sign(p.lower,1)+", "+sign(p.upper,1)+"]。新增通过 "+p.a_only+"，新增失败 "+p.b_only+"，共同通过 "+p.both+" / "+p.pairs+"。两侧均为精确位姿。峰值与平均横向误差按各自通过的任务统计，碰撞和交权用全组。对照方案在 "+g.variant.modified+" 次规划中做了调整。");
 motionRows("dquality",g.quality,true);
 if(LIVE&&g.starts){
   $("dlaunch").hidden=false;
   const list=$("droute"),seed=$("dstart");
   const old=list.value;list.replaceChildren();
   for(const key of Object.keys(g.starts).sort((a,b)=>a.localeCompare(b,"en",{numeric:true}))){
     const states=g.starts[key],n=states.filter(v=>v[2]==="success").length;
     add("droute",key,key+" · "+n+"/"+states.length)
   }
   if(Object.hasOwn(g.starts,old))list.value=old;
   function links(){
     for(const [id,s] of [["dold",g.source.method],["dnew",g.variant.method]]){
       $(id).href="../?draw="+encodeURIComponent([list.value,"D2",seed.value,s].join("__"));
       put(id,"编辑 "+s+" ↗")
     }
   }
   function options(){
     seed.replaceChildren();
     for(const [s,a,b] of g.starts[list.value])add("dstart",s,s+" · "+why(a)+" → "+why(b));
     links()
   }
   list.onchange=options;seed.onchange=links;options()
 }
}

function summary(){
 const entry=D.comparisons[+$("compare").value];if(!entry)return;
 const p=entry.pair;
 $("score").innerHTML='<strong class="'+(p.delta<0?"loss":"")+'">'+sign(p.delta,1)+' 个百分点</strong><span>成功率差 · 95% 配对区间 ['+
 sign(p.low,1)+', '+sign(p.high,1)+']</span><span>新增通过 '+p.gained+'　新增失败 '+p.lost+'　共同通过 '+p.paired_pass+'/'+p.matched+"</span>";
 const v=(name,i,scale=1)=>{const z=entry.quality.find(x=>x.metric===name);return z?fmt(z[i===0?"mean_source":"mean_variant"]*scale):"—"};
 $("stats").innerHTML=entry.data.map((r,i)=>"<tr><td>"+r.method+" · "+title(r.method)+"</td><td>"+r.passed+" / "+r.n+"　"+fmt(100*r.passed/r.n,1)+"%</td><td>"+r.collision+"</td><td>"+r.no_handover+"</td><td>"+v("no_motion_s",i)+"</td><td>"+v("dense_rms_m",i,1000)+"</td><td>"+v("elapsed_s",i)+"</td></tr>").join("");
 motionRows("qualityRows",entry.quality);
 const caution=p.variant.endsWith("A")?(p.source==="X17A"?"只改变仿真有效测距 1.7 → 3.4 米。两侧使用完全相同的进点规划。":p.group==="fresh_tour"?"完整巡检组含折返、交叉、多区间各 10 条新路线，每条 5 个初态。两侧共享同一定位配置，右侧还允许安排拐点转向、调整进点前的转动并检查沿线停滞。":p.source==="X17P"?"已见过的短间隔折线。对照包括拐点规划、进点前定向和有序进度检查。":p.group==="fresh_entry"?"按前一版规划在进点时仍有转动的条件选取 30 条新路线，每条 5 个初态。属于专门压力测试，不能当作日常发生率。":"已查看过的折线回归。仅处理进入原有停转点 50 mm 区域时还在转动的问题，相同规划复用同一条仿真记录。"):["X34M","Z34M","X34","Z34"].includes(p.variant)?"保持同一标定、原线和控制器，仅把可用回波上限从 1.7 m 增至 3.4 m。有效测距是仿真假设。":p.variant.endsWith("M")?(p.group==="fresh_join"?"新折线 30 条，每条 10 个初态。两侧均已标定并使用同帧邻束。右侧在自由区选择原拐点转身、合并同向转动，并增加有序进度检查。":"较早的已知任务仅作回归。相同规划且新增保护从未触发时引用同一条实测仿真轨迹。"):p.variant.endsWith("C")?"新增停转只允许发生在原有拐点的自由姿态区。仍检查转向起点、方向、车心和交权。":p.variant.endsWith("P")?"光束数及测距上限保持不变。固定抽样不足时，继续在同一帧核对邻束。":p.group==="fresh_common"||p.group.startsWith("same_")?"同一台雷达承担定位和指定朝向。V17 使用标称角，Z17 只校准定位，X17 还校准车头目标换算。保留原验收，并额外检查真实设备方向。标定耗时另计。":p.variant==="I17"?"I17 在有足够位移时核对方向。观察不到或未触发均不证明安装正确。":p.variant==="D17"?"本组平移请求上限均为 0.10 m/s。D17 按位移积累证据，发现方向不一致后申请停机，仍计失败。":p.variant==="Z17"?"标定与巡检设备分开。每次独立标定约 9.5 秒，未计入任务用时。新手绘组含 ±3° 安装偏差。":p.variant==="V34"?"两侧采用相同规划和停滞保护。有效测距从 1.7 m 增至 3.4 m，额外回波为假设。":p.variant==="L34"?"两侧都按有效测距 3.4 m 仿真。L34 在保护层之前对请求做平滑。":p.variant==="K34"||p.variant==="K17"?"已观察到失败后的交叉对照。K17 与 K34 使用相同提前规划，测距上限分别为 1.7 与 3.4 米。":p.variant==="R34"?"这是改变传感器有效量程的补充试验。1.7 m 下原失败不变。":p.group==="rolling"||p.group.startsWith("sweep_")?"一圈扫描 100 ms。按第一束计龄。仅作时间模型验证。":p.group==="ahead"?"规划完全一致的试次复用同一份轨迹。":p.group==="critical"?"已知短段转向难例。":p.group.startsWith("fresh_")?"初版测试集单独保留。":p.group==="blocked"?"已知窄路用于回归，包含起点保护受阻的记录。":p.group==="unknown_mount"&&p.variant==="JC"?"标定使用独立轨迹，表内耗时不含约 9.5 s 标定。":"";
 put("limits",caution+"成功率、碰撞和交权使用全部配对。运动品质只统计双方都成功的试次。配对区间按 10,000 次重采样计算，固定任务按共同初态分组，随机折线另按路线分组。")
}
function available(t){return D.offline.includes(t)||LIVE}
function single(tag){
 const r=tags.get(tag);if(!r)return;
 const prefix=tag.slice(0,tag.lastIndexOf("__")+2);
 const next={X17A:r.profile==="fresh_tour"?["X17P","X34A"]:["X17M","X34A"],X34A:r.profile==="fresh_tour"?["X17A","X17P"]:["X34M","X17A"],X17M:r.profile==="fresh_entry"?["X17A"]:r.profile==="fresh_corner"?["X17C","X17P"]:["X17P","X17C","X34M"],Z17M:["Z17C","Z34M"],X34M:["X17M"],Z34M:["Z17M"],
   X17C:["X17P","X17M"],Z17C:["Z17P","Z17M"],X17P:r.profile==="fresh_tour"?["X17A","X34A"]:["X17","X17M","X17C"],Z17P:["Z17","Z17M","Z17C"]};
 const choices=next[r.method]|| (r.method==="X34"?["X17"]:r.method==="Z34"?["Z17"]:r.method==="X17"?["Z17","V17"]:["I17","D17"].includes(r.method)?["V17"]:r.method==="Z17"?["V17","X17"]:r.method==="L34"?["V34","V17"]:r.method==="V34"?["V17","L34"]:r.method==="V17"?["V34","Z17","I17","D17","L34"]:r.method==="K34"?["R34","K17","R"]:r.method==="K17"?["R","K34"]:r.method==="R34"||r.method==="R24"?["R","U"]:r.method==="R"?["U","G"]:r.method==="U"?["G","R"]:r.method==="G"?["R","U"]:r.method==="K"?["J","H","S"]:r.method==="JC"?["J","H"]:r.method==="J"?["H","S","N","K"]:r.method==="H"?["S","N","Y","J"]:["J","H","S","F","Y","N"]);
 const reference=r.profile.startsWith("blank_")?r.scene+"__check_zero__"+r.seed+"__V17":null;
 const other=reference&&available(reference)&&tags.has(reference)?reference:choices.map(k=>prefix+k).find(v=>v!==tag&&tags.has(v)&&available(v));
 const t=other?[other,tag]:[tag];
 const found=D.cases.find(c=>c.tags.length===t.length&&c.tags.every((x,i)=>x===t[i]));
 if(found){$("example").value=found.id;return openCase(found)}
 $("example").value="individual";
 return openCase({tags:t,lead:(D.conditions[r.profile]||r.profile)+"　"+r.scene+" · 初态 "+r.seed+(other?" · 同一起点与路径的配对回放":" · 单次回放"),
  metric:/mount|yaw|jump/.test(r.profile)?"yaw":"xy"})
}
function listing(){
 const cap=12;
 const pages=Math.max(1,Math.ceil(visible.length/cap));page=clamp(page,0,pages-1);
 put("count",visible.length.toLocaleString()+" / "+rows.length.toLocaleString()+" 条");
 put("page",(page+1)+" / "+pages);$("prev").disabled=!page;$("next").disabled=page===pages-1;
 $("records").replaceChildren();
 for(const q of visible.slice(page*cap,(page+1)*cap)){
  const tr=document.createElement("tr");
  tr.innerHTML='<td>'+q.scene+' <small class="dim">'+q.seed+'</small></td><td>'+(D.conditions[q.profile]||q.profile)+'</td><td>'+q.method+'</td><td>'+badge(q)+'</td><td>'+fmt(q.observed_max_deg,3)+'</td><td>'+fmt(q.clearance_mm,1)+'</td><td class="'+(q.released?"":"warn")+'">'+(q.released?"已确认":"未确认")+'</td><td></td>';
  const cell=tr.lastElementChild;
  if(available(q.tag)){
    const b=document.createElement("button");b.textContent="查看";b.onclick=()=>{single(q.tag);window.scrollTo({top:0,behavior:"smooth"})};cell.append(b)
  }else cell.textContent="需本机服务";
  if(LIVE){
   const link=document.createElement("a");link.href="../?trial="+encodeURIComponent(q.tag);
   link.target="_blank";link.rel="noopener";link.textContent="三维 ↗";cell.append(link)
  }
  $("records").append(tr)
 }
 if(!visible.length)$("records").innerHTML="<tr><td colspan='8'>没有符合条件的记录。</td></tr>"
}
function filter(){
 const find=$("scene").value.trim().toUpperCase(),m=$("method").value,p=$("condition").value,k=$("outcome").value,seed=$("seed").value.trim();
 visible=rows.filter(q=>(!find||q.scene.includes(find))&&(!m||q.method===m)&&(!p||q.profile===p)&&(!seed||String(q.seed).includes(seed))
 &&(!k||k==="owner"&&!q.released||k==="stop"&&q.abort_reason||k==="fail"&&!q.ok||k==="pass"&&q.ok));page=0;listing()
}
function init(){
 const params=new URLSearchParams(location.search);
 put("host",LIVE?"本机 MuJoCo":"离线回放");
 if(LIVE){$("host").className="online";$("editor").href=$("studio").href="../?case=P1&studio=1"}
 else{$("studio").hidden=true;$("editor").href="#how";put("editor","启动说明 ↓")}
 for(const button of document.querySelectorAll("[data-example]")){
   const found=D.cases.find(c=>c.id===button.dataset.example);
   if(found)button.onclick=()=>openCase(found);else button.hidden=true
 }
 for(const ex of D.cases)add("example",ex.id,ex.title);
 add("example","individual","试次库自选");$("example").lastElementChild.disabled=true;
 const primary=D.cases.find(a=>a.id===params.get("case"))||D.cases.find(a=>a.id==="shared")||D.cases[0],record=params.get("record");
 $("example").onchange=()=>{const item=D.cases.find(x=>x.id===$("example").value);if(item)openCase(item)};
 $("play").onclick=play;
 $("range").oninput=e=>seek(+e.target.value);$("event").onclick=()=>seek(eventTime);
 $("metric").onchange=()=>draw();$("scanChoice").onchange=()=>scan();
 for(const k of ["raw","fit","zoom"])$(k).onclick=()=>{$(k).setAttribute("aria-pressed",String(!down(k)));if(pair.length)map()};
 const interactive=e=>{const rect=$("curve").getBoundingClientRect();seek(limit*(e.clientX-rect.x-48)/(rect.width-61))};
 $("curve").onpointerdown=e=>{$("curve").setPointerCapture(e.pointerId);interactive(e)};
 $("curve").onpointermove=e=>{if($("curve").hasPointerCapture(e.pointerId))interactive(e)};
 document.addEventListener("keydown",e=>{
   if(/BUTTON|INPUT|SELECT|TEXTAREA|SUMMARY/.test(e.target.tagName)||e.ctrlKey||e.metaKey||e.altKey)return;
   if(e.code==="Space"){e.preventDefault();play()}
   if(e.key==="ArrowRight"||e.key==="ArrowLeft"){e.preventDefault();seek(current+(e.shiftKey?1:.02)*(e.key==="ArrowRight"?1:-1))}
 });
 new ResizeObserver(()=>draw()).observe($("plan"));document.addEventListener("visibilitychange",()=>{if(document.hidden)pause()});
 (D.direct||[]).forEach((q,i)=>add("dcase",i,q.label));$("dcase").onchange=showDirect;showDirect();
 D.comparisons.forEach((q,i)=>add("compare",i,q.label));$("compare").onchange=summary;summary();
 for(const [k,v] of Object.entries(D.conditions))if(rows.some(r=>r.profile===k))add("condition",k,v);
 for(const [k,v] of Object.entries(D.names))if(rows.some(r=>r.method===k))add("method",k,k+" · "+v);
 const filters=["scene","method","seed","outcome","condition"];filters.forEach(k=>$(k).addEventListener("input",filter));
 $("reset").onclick=()=>{filters.forEach(k=>$(k).value="");filter()};
 $("prev").onclick=()=>{--page;listing()};$("next").onclick=()=>{++page;listing()};filter();
 if(record&&tags.has(record)&&available(record))single(record);else openCase(primary);
}
init();
