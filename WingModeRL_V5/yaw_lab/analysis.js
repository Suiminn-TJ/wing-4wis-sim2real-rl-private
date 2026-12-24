"use strict";
const $=id=>document.getElementById(id);
const r=window.results, rep=r.rep, base=rep.filter(a=>a.method==="base");
const methods={base:"原版 V5-OMNI",A:"A · 法向积分",B:"B · 速度扰动观测",Cdir:"只修正平移变换",
 Ccmd:"按指令估计偏差",smooth:"只平滑跟踪反馈",C:"C · 轮速航向校正",F:"F · 轮速校正 + 反馈平滑",Fwarm:"F · 独立预标定"};
const descriptions={P1:"直行中途向右",P4:"连续直角",P7:"狭窄入口",P8:"绕柱后原地掉头",P10_881900:"随机折线",T7A:"狭窄直角"};
const reasons={success:"通过",interval_yaw:"区间角度",fixed_yaw:"固定朝向",turn:"转身",sequence:"顺序验证",dock_miss:"停靠",timeout:"超时",early_release:"交权"};
const profiles={D2p:"无额外偏差",yaw_deg_1p5:"恒偏 1.5°",replication:"恒偏 3°",yaw_deg_5:"恒偏 5°",lead:"有提前量 · P2 / P9",start:"起步即约束 · P3 / P5 / P6",unseen:"新手绘 · 30 条 × 5 初态",
    low_mu:"地面摩擦系数 0.30",steer_noise:"转角噪声 2°",steer_lag:"转向延迟 60 ms",asymmetry:"四轮转向不一致",drive_lag:"驱动延迟 120 ms",late_fix:"定位延迟 80 ms",over_age:"定位延迟 140 ms",jump:"第 9 秒偏差变号",decay:"第 6～16 秒逐渐消退",rotated_map:"位置与朝向共同旋转"};
const palettes=["#c26224","#007b73"], ready=location.protocol==="http:"&&location.port==="8766";
const num=(v,n=2)=>v==null||!Number.isFinite(+v)?"—":((Math.abs(+v)<.5*10**-n)?0:+v).toFixed(n);
const label=x=>reasons[x]||x;
const at=(group,method)=>r.summary.find(a=>a.group===group&&a.method===method);
const pct=x=>x?x.passed+" / "+x.n:"—";
const pair=(g,s,v,key="success_pp")=>r.paired.find(x=>x.group===g&&x.source===s&&x.variant===v&&x.metric===key);
const ci=x=>x?"["+num(x.low,1)+", "+num(x.high,1)+"]":"—";
const put=(id,txt)=>$(id).textContent=txt;
function table(id,head,body){
 $(id).innerHTML="<table><thead><tr>"+head.map(v=>"<th>"+v+"</th>").join("")+"</tr></thead><tbody>"+body.map(v=>'<tr'+(v.on?' class="highlight"':'')+'>'+v.cells.map(x=>"<td>"+x+"</td>").join("")+"</tr>").join("")+"</tbody></table>"
}
function fill(id,list){$(id).replaceChildren(...list.map(([v,t])=>new Option(t,v)))}
const percent=(n,d=30)=>n+" <em>/ "+d+"</em>";
function display(){
 const n=at("replication","base"),f=at("replication","F"),b=r.baseline.checks;
 put("stamp","判定 1 ms  ·  展示 20 ms  ·  "+(r.info.complete?"已核验 ":"部分数据 ")+r.info.total.toLocaleString()+" 次仿真记录");
 $("totals").innerHTML=[["原版通过",percent(n.passed),"原始六条路径","origin"],["轮速校正＋平滑通过",percent(f.passed),"同一初态与扰动","control"],
   ["原版保护停车",percent(b.stop),b.timeout+" 次超时，"+b.contact+" 次碰撞",""],["原版强制区越界",percent(b.has_angle_excess,base.filter(x=>x.arrow_count).length),"仅统计有姿态区间的试次",""]].map(([a,b,c,k])=>'<div class="'+k+'"><h3>'+a+'</h3><b>'+b+'</b><small>'+c+'</small></div>').join("");
 put("intro","原版 30 次都按顺序到过几何点并完成停车交权。首次判负包括区间朝向 12 次、停靠航向 10 次、顺序验证 3 次、转身 1 次。");
 table("modes",["方案","通过","较原版变化 / 百分点","配对 95% 区间","横向 RMS / mm","终点航向均误差 / °","超时"],
  r.summary.filter(x=>x.group==="replication").map(x=>{
   const v=pair("replication","base",x.method);
   return {on:x.method==="F",cells:[x.method==="base"?methods.base:'<a href="#top" data-variant="'+x.method+'">'+methods[x.method]+"</a>",pct(x),v?num(v.delta,1):"—",ci(v),num(x.xy_rms_mm),num(x.goal_mean_deg),x.timed_out]}
  }));
 const change=(key,n=2)=>{const p=pair("replication","C","F",key);return num(p.mean_source,n)+" → "+num(p.mean_variant,n)};
 put("quality","C 与 F 共同通过 30 次。加入跟踪反馈平滑后，平均近静止时间 "+change("no_motion_s")+" s，jerk RMS "+change("jerk_rms_m_s3")+" m/s³，平均任务时间 "+change("elapsed_s")+" s。表中横向数据为走完原始折线的诊断值。");
 table("groups",["条件","原版","C","F","F 预标定","F 较原版 / 百分点","配对 95% 区间","F 出现有效校正"],Object.entries(profiles).filter(([k])=>at(k,"F")).map(([k,v])=>{
   const p=pair(k,"base","F"),x=at(k,"F");
   return {on:k==="unseen",cells:[v,...["base","C","F","Fwarm"].map(m=>pct(at(k,m))),num(p?.delta,1),ci(p),x.fit_started+" / "+x.n]}
 }));
 if(r.mechanism){
  const m=r.mechanism;
  put("mechanism","P1 在第 4～6 米的速度为 "+num(m.P1_mid_speed_mps,3)+" m/s。比例增益 3.6 s⁻¹ 对应稳态偏移 "+num(m.P1_simple_model_mm)+" mm，按偏差符号统一方向后测得 "+num(m.P1_signed_against_bias_mm)+" mm。T7A 每次最窄窗口末帧的净空高估至少 "+num(m.T7A_min_overstatement_mm)+" mm。")
 }
 const c=at("calibration","C");
 put("general","前四行使用原六条路径，其余各行在 ±3° 下测试。预标定的独立直线平均耗时 "+num(c?.passed_elapsed_s)+" 秒，另计。有效校正按首次非零拟合目标计数。定位过期时安全停机也按任务失败保留。");
 put("hash","SHA-256  "+r.info.source.slice(0,16)+"…");
 if(!ready){
  $("editor").textContent="启动方法";$("editor").href="#how";
  $("viewA").hidden=true;$("viewB").hidden=true;
  put("how","离线模式可直接拖动图表。要看三维回放或手绘仿真，双击同目录的「启动航向实验.cmd」。")
 }else put("how","打开三维工作台后可从当前时间继续播放，或修改路径另做仿真。");
}
function listing(){
 const m=$("method").value;
 table("list",["任务","初态","原版首判","原版区间峰值","末段 26 拍峰值","停车 / 交权","最低净空","对照首判","对照区间峰值"],base.filter(x=>!$("failed").checked||!x.ok).map(x=>{
  const q=rep.find(a=>a.scene===x.scene&&a.seed===x.seed&&a.method===m);
  const h=v=>v==null?"—":num(v,3)+"°";
  return {on: x.scene===$("route").value && String(x.seed)===$("seed").value,cells:[x.scene,'<a href="#top" data-go="'+x.tag+'">'+x.seed+" ↗</a>",label(x.failure),h(x.observed_max_deg),h(x.last_true_yaw_max_deg),x.final_stopped&&x.released?"完成":"未完成",num(x.clearance_mm,1)+" mm",label(q.failure),h(q.observed_max_deg)]}
 }));
}
let currentKey="",lanes=[],rows=[],xy=[],windowing=[],zoom=1,cursor=0,charts=[],playing=0;
const archive=new Map();
const scales={zone:1000,dist:100,speed:1000,gap:100,est:100,raw:1000,correct:1000,offset:1000,goal:1000,guard:1};
const formatTime=t=>num(t,2)+" s";
function closest(a,t){
 let lo=0,hi=a.length-1;
 while(lo<hi){const i=(lo+hi)>>1;if(a[i]<t)lo=i+1;else hi=i}
 return lo>0&&Math.abs(a[lo-1]-t)<Math.abs(a[lo]-t)?lo-1:lo
}
function value(d,k,i){return d[k][i]==null?null:d[k][i]/scales[k]}
const index=(k,t)=>closest(lanes[k].data.t,1000*t);
function active(k,t){return t>=0&&t<=lanes[k].end+.0001}
function canvas(el){
 const w=el.clientWidth,h=el.clientHeight,s=Math.max(1,Math.min(2,window.devicePixelRatio));
 if(el.width!==Math.round(w*s)||el.height!==Math.round(h*s)){el.width=Math.round(w*s);el.height=Math.round(h*s)}
 const g=el.getContext("2d");
 g.setTransform(s,0,0,s,0,0);g.clearRect(0,0,w,h);g.font='11px "Segoe UI",sans-serif';g.lineJoin="round";
 return {g,w,h}
}
function mapView(times){
 const {g,w,h}=canvas($("map"));
 const xs=xy.map(p=>p[0]),ys=xy.map(p=>p[1]),x0=Math.min(...xs),x1=Math.max(...xs),y0=Math.min(...ys),y1=Math.max(...ys);
 const s=Math.min((w-56)/Math.max(.1,x1-x0),(h-50)/Math.max(.1,y1-y0)),x=a=>w*.5+s*(a-.5*(x0+x1)),y=b=>h*.50-s*(b-.5*(y0+y1));
 g.strokeStyle="#c5d1d7";g.lineWidth=3;g.beginPath();xy.forEach(([a,b])=>g.lineTo(x(a),y(b)));g.stroke();
 for(const [a,b] of xy){g.beginPath();g.arc(x(a),y(b),3,0,7);g.fillStyle="#8ea3a8";g.fill()}
 const leg=[[0,0],[0,0]];
 lanes.forEach(({data:d},k)=>{
  const i=index(k,times[k]);g.strokeStyle=palettes[k];g.lineWidth=1.4;g.setLineDash(k?[]:[3,2]);g.beginPath();
  for(let j=0;j<=i;j++)g.lineTo(x(d.x[j]/1000),y(d.y[j]/1000));
  g.stroke();g.setLineDash([]);leg[k]=[x(d.x[i]/1000),y(d.y[i]/1000),-d.yaw[i]*Math.PI/18000];
 });
 leg.forEach(([a,b,angle],k)=>{
  g.save();g.translate(a,b);g.rotate(angle);g.fillStyle=palettes[k];g.strokeStyle="white";g.lineWidth=1.05;
  const u=k?.7:1;g.scale(u,u);g.beginPath();g.moveTo(14,0);g.lineTo(-8,-7);g.lineTo(-5,0);g.lineTo(-8,7);g.closePath();g.fill();g.stroke();g.restore()
 });
 g.fillStyle="#61727e";g.fillText("车头方向 · 符号放大",8,h-6);
}
function chartSettings(item){
 const key=item.key;let low=Infinity,high=-Infinity;
 const keys=[key];if(key==="gap"&&$("estimated").checked)keys.push("est");
 const tracks=[];
 lanes.forEach(({data:d},k)=>{
  const start=windowing[k],end=start+zoom;
  const i0=Math.max(0,index(k,start)-1),i1=Math.min(d.t.length-1,index(k,end)+1);
  for(const name of keys){
   const points=[];
   for(let i=i0;i<=i1;i++){
    const v=value(d,name,i);
    points.push([(d.t[i]/1000-start)/zoom,v]);
    if(v!=null){low=Math.min(low,v);high=Math.max(high,v)}
   }
   tracks.push({k,points,dash:name==="est"})
  }
 });
 const lim=item.lim;
 if(!Number.isFinite(low)){low=-1;high=1}
 if(lim){low=Math.min(low,-lim);high=Math.max(high,lim)}
 else if(key==="gap"){if(low<105)low=Math.min(47,low)}
 else if(key==="speed"){low=0;high=Math.max(high,.05)}
 else if(key==="guard"){low=0;high=3}
 else{low=Math.min(low,0);high=Math.max(high,0)}
 const margin=Math.max(key==="gap"?1.5:key==="speed"?.008:.12,.09*(high-low));
 item.low=low-(key==="speed"?0:margin);item.high=high+margin;item.tracks=tracks;
}
function renderChart(item,times){
 const {g,w,h}=canvas(item.el);
 const left=43,width=w-left-9,top=7,bottom=h-16,low=item.low,high=item.high,key=item.key;
 const y=v=>bottom-(bottom-top)*(v-low)/(high-low);
 const x=p=>left+width*p;
 g.textAlign="right";
 const horiz=(v,color,txt,dash=false)=>{
  if(v<low||v>high)return;
  g.lineWidth=1;g.strokeStyle=color;g.beginPath();g.setLineDash(dash?[5,4]:[]);g.moveTo(left,y(v));g.lineTo(x(1),y(v));g.stroke();g.setLineDash([]);
  if(txt){g.fillStyle=dash?"#a25825":"#768591";g.fillText(txt,left-6,y(v)+3)}
 };
 if(key==="guard"){
  ["无请求","放行","降速","拦截"].forEach((v,i)=>horiz(i,"#e6ecef",v));
 }else{
  const cuts=key==="gap"?[69,53]:(item.lim?[-item.lim,item.lim]:[]);
  let last=-100;
  for(const v of [high,(low+high)/2,low]){
   if(!cuts.some(q=>q>=low&&q<=high&&Math.abs(y(v)-y(q))<12)&&y(v)-last>12){
    horiz(v,"#e8edf0",num(v,key==="speed"?2:Math.abs(v)>=100?0:1));last=y(v)
   }
  }
  if(low<0&&high>0)horiz(0,"#cedade");
  let prev=-100;
  for(const q of cuts)if(q>=low&&q<=high){horiz(q,"#deaa84",Math.abs(y(q)-prev)>11?String(q):"",true);prev=y(q)}
 }
 const marks=w<430?3:5;
 g.fillStyle="#778994";
 for(let i=0;i<=marks;i++){
   const u=i/marks;g.strokeStyle="#ecf0f2";g.beginPath();g.moveTo(x(u),top);g.lineTo(x(u),bottom);g.stroke();
   g.textAlign=i===marks?"right":i?"center":"left";
   const v=$("win").value==="all"?zoom*u:(windowing[0]-windowing.center[0])+zoom*u;
   g.fillText(num(Math.abs(v)<1e-5?0:v,zoom>10?1:2),x(u),h-2);
 }
 g.save();g.beginPath();g.rect(left,top,width,bottom-top+1);g.clip();
 let has=false;
 for(const {k,points,dash} of item.tracks){
  g.strokeStyle=palettes[k];g.globalAlpha=dash?.7:.93;g.lineWidth=dash?1.15:1.7;g.setLineDash(dash?[3,4]:[]);
  g.beginPath();let first=true;
  for(const [u,v] of points){
   if(v==null){first=true;continue}has=true;
   if(first){g.moveTo(x(u),y(v));first=false}else g.lineTo(x(u),y(v))
  }g.stroke()
 }
 g.restore();
 if(!has){g.fillStyle="#7b8991";g.textAlign="center";g.fillText("此窗口没有该项验收样本",x(.5),h*.5)}
 const px=x(cursor/zoom);
 g.strokeStyle="#42586795";g.beginPath();g.moveTo(px,top);g.lineTo(px,bottom);g.stroke();
 lanes.forEach(({data:d},k)=>{
  const i=index(k,times[k]),v=active(k,times[k])?value(d,key,i):null;
  item.v[k].textContent=v==null?"—":key==="guard"?["无请求","放行","降速","拦截"][v]:num(v,item.dp);
  if(v==null)return;
  g.fillStyle=palettes[k];g.beginPath();g.arc(px,y(v),k?2.7:4,0,7);g.fill();
 })
}
function paint(){
 if(!lanes.length||!windowing.length)return;
 const times=windowing.map(a=>a+cursor);
 $("time").value=cursor;
 put("current",Math.abs(times[0]-times[1])<.0005?formatTime(times[0]):num(times[0],2)+" / "+formatTime(times[1]));
 charts.forEach(c=>renderChart(c,times));mapView(times);
 ["viewA","viewB"].forEach((id,k)=>{if(ready)$(id).href="../index.html?trial="+rows[k].tag+"&at="+num(Math.min(times[k],lanes[k].end),3)})
}
function pause(){
 if(playing)cancelAnimationFrame(playing);playing=0;put("play","▶");$("play").setAttribute("aria-label","播放")
}
function play(){
 if(playing){pause();return}
 if(cursor>=zoom-.002)cursor=0;
 let first=performance.now(),origin=cursor;
 const tick=now=>{
  cursor=Math.min(zoom,origin+Math.max(0,now-first)*.001*(zoom>10?2:.5));paint();
  if(cursor<zoom)playing=requestAnimationFrame(tick);else pause()
 };
 put("play","Ⅱ");$("play").setAttribute("aria-label","暂停");playing=requestAnimationFrame(tick);
}
function configure(){
 if(!lanes.length)return;
 pause();
 const mode=$("win").value;
 let centers=[0,0],before=0,after=0,tip="";
 if(mode==="all"){after=Math.max(...lanes.map(a=>a.end));tip="同一起步时刻 · 秒"}
 if(mode==="limit"){
  centers=lanes.map(()=>lanes[0].bad);before=1;after=.6;tip="按原版首次越界对齐 · 秒"
 }
 if(mode==="entry"||mode==="near"){
  centers=lanes.map(d=>d[mode==="entry"?"entry":"tight"]);before=1;after=1;
  tip=mode==="near"?"各自最小净空为零时刻 · 秒":"各自首次进入约束区为零时刻 · 秒";
 }
 if(["stop","exit","end"].includes(mode)){
  const k={stop:"halt",exit:"exit",end:"end"}[mode];centers=lanes.map(d=>d[k]);before=1;
  tip="各自"+{stop:"最终停稳",exit:"开始交权",end:"终止"}[mode]+"为零时刻 · 秒"
 }
 if(centers.some(x=>x==null)){
  $("win").value=mode==="limit"?"near":"all";return configure()
 }
 windowing=centers.map(t=>t-before);windowing.center=centers;
 zoom=before+after;cursor=mode==="all"?Math.min(lanes[0].bad??lanes[0].tight,zoom):Math.min(before,zoom);
 if(mode==="limit"||mode==="entry")cursor=Math.min(zoom,before+.020);
 $("time").max=zoom;put("align",tip);put("rate",zoom>10?"2×":"0.5×");
 const arrow=!!rows[0].arrow_count;
 put("note",(mode==="limit"?"当前对照曲线使用相同任务时间。两车进度可能不同，可切换到「进入约束区前后」分别对齐。":"双时间读数依次对应原版和对照。")+
  " 颜色与上方图例对应。"+(arrow?"强制区按实际位置计入，图中横向误差只检查几何顺序。":"本任务没有强制区，角度显示整程相对终点航向的偏差，±3° 仅在终点验收。")+
  " 停稳指此后线速度低于 0.018 m/s、偏航角速度绝对值低于 0.035 rad/s。");
 const defs=[[arrow?"zone":"goal",arrow?"强制区真实航向误差":"相对终点真实角差","°",3,3],
 ["correct","定位航向剩余误差","°",3],["offset","在线偏差估计","°",3],
 ["dist","有序横向误差","mm",2],["gap","实际最小净空","mm",2],["speed","车心速度","m/s",3],["guard","保护输出","",0]];
 $("plots").replaceChildren();
 charts=defs.map(([key,title,unit,dp,lim])=>{
  const row=document.createElement("div");if(key==="guard")row.className="thin";
  row.innerHTML='<div class="row"><strong>'+title+' <span>'+unit+'</span></strong><b class="original"></b><b class="alt"></b></div><canvas aria-label="'+title+'"></canvas>';
  $("plots").append(row);
  const c={key,dp,lim,el:row.querySelector("canvas"),v:row.querySelectorAll("b")};chartSettings(c);
  function locate(ev){
   const rect=c.el.getBoundingClientRect();
   cursor=Math.min(1,Math.max(0,(ev.clientX-rect.left-43)/(rect.width-52)))*zoom;paint()
  }
  c.el.onpointermove=e=>{if(!playing&&(e.pointerType==="mouse"||e.buttons))locate(e)};
  c.el.onpointerdown=e=>{pause();locate(e)};
  return c
 });
 paint()
}
function detail(){
 const [a,b]=rows;
 const values=[
  ["首个判定",(v)=>'<span class="'+(v.ok?"good":"bad")+'">'+label(v.failure)+"</span>"],
  ["入区时刻",v=>v.first_arrow_s==null?"—":formatTime(v.first_arrow_s)],
  ["首次校正目标",v=>v.first_fit_s==null?"—":formatTime(v.first_fit_s)],
  ["区间峰值",v=>v.observed_max_deg==null?"—":num(v.observed_max_deg,4)+"°"],
  ["终点角误差",v=>num(v.goal_yaw_deg,3)+"°"],
  ["横向 RMS",v=>v.xy_rms_mm==null?"—":num(v.xy_rms_mm)+" mm"],
  ["最低净空",v=>num(v.clearance_mm)+" mm"],
  ["定位净空最小值",(_,i)=>num(lanes[i].pmin)+" mm"],
  ["近静止时长",v=>formatTime(v.no_motion_s)],
  ["保护拦截时长",v=>formatTime(v.guard_block_s)],
  ["任务时长",v=>formatTime(v.elapsed_s)]
 ];
 table("verdict",["测量项","原版",b.method],values.map(([key,fn])=>({cells:[key,...rows.map(fn)]})));
 let msg="原版"+(a.ok?"验收通过。":"完成停车与交权。");
 if(a.failure==="dock_miss")msg+="末段连续 26 拍的航向误差峰值达 "+num(a.last_true_yaw_max_deg,3)+"°，停车与位置都满足。";
 if(a.failure==="turn"||a.failure==="sequence")msg+="几何点已走到，带航向的转身或顺序验收未通过。";
 if(a.first_excess_sample_s!=null)msg+="强制区首次越界在 "+num(a.first_excess_sample_s,3)+" s。";
 if(a.scene==="T7A")msg+="按定位姿态计算的净空偏大，实际最低净空低于 69 mm。此处没有保护停车。";
 if(a.scene==="P8"&&["C","F"].includes(b.method))msg+="返程区间从原地转身刚达到角度容差时起计，入口峰值可能接近 3°。";
 if(b.timeout)msg+="本次对照在终点附近超时。末 5 秒的连续停稳计数最多 25 拍，要求为 26 拍。";
 put("cause",msg);put("legend",methods[b.method]);put("name",a.scene+" / "+a.seed);
 const options=$("win").options;
 for(const opt of options){
   const key={limit:"bad",entry:"entry",stop:"halt",exit:"exit"}[opt.value];
   opt.disabled=key==="bad"?lanes[0].bad==null:!!key&&lanes.some(x=>x[key]==null)
 }
}
function error(e){
 $("error").hidden=false;put("error","本地回放载入失败。请保留 replay 子目录并用新版 Edge 或 Chrome 打开。"+String(e))
}
window.readYaw=async(key,blob)=>{
 try{
  const bytes=Uint8Array.from(atob(blob),c=>c.charCodeAt(0));
  const raw=await new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream("deflate"))).json();
  if(key!==raw.key)throw new Error("试次标识不一致");
  if(archive.size>=3)archive.delete(archive.keys().next().value);
  archive.set(key,raw);
  if(key===currentKey)show(raw)
 }catch(e){error(e)}
};
function show(raw){
 if(raw.key!==currentKey)return;
 lanes=rows.map(x=>raw.lanes[x.method]);xy=raw.xy;
 detail();configure();listing();$("review").style.opacity=1;$("review").removeAttribute("aria-busy");
}
function load(){
 pause();const scene=$("route").value,seed=+$("seed").value,m=$("method").value;
 rows=["base",m].map(k=>rep.find(x=>x.scene===scene&&x.seed===seed&&x.method===k));
 if(!rows[0]||!rows[1])return;
 const key=scene+"__"+seed;
 currentKey=key;lanes=[];$("error").hidden=true;
 try{history.replaceState({},"","?trial="+rows[1].tag+location.hash)}catch{}
 if(archive.has(key))return show(archive.get(key));
 $("review").style.opacity=.56;$("review").setAttribute("aria-busy","true");
 const s=document.createElement("script");s.src="replay/"+key+".js";s.onload=()=>s.remove();s.onerror=()=>error(key);document.body.append(s)
}
function seeds(v){
 const scene=$("route").value;
 fill("seed",base.filter(a=>a.scene===scene).map(a=>[a.seed,a.seed]));
 if([...$("seed").options].some(o=>o.value===String(v)))$("seed").value=v
}
function select(row,win){
 $("route").value=row.scene;seeds(row.seed);
 if(row.method!=="base")$("method").value=row.method;
 $("win").value=win||(row.scene==="T7A"?"near":"limit");
 load()
}
function start(){
 display();fill("route",Object.entries(descriptions).map(([a,b])=>[a,a+" · "+b]));
 fill("method",["F","C","A","B","Cdir","Ccmd","smooth"].map(k=>[k,methods[k]]));
 $("method").value="F";
 $("play").onclick=play;$("time").oninput=()=>{pause();cursor=+$("time").value;paint()};
 $("route").onchange=()=>{seeds($("seed").value);$("win").value=$("route").value==="T7A"?"near":"limit";load()};
 $("seed").onchange=load;$("method").onchange=load;$("win").onchange=configure;
 $("estimated").onchange=()=>{charts.forEach(chartSettings);paint()};$("failed").onchange=listing;
 $("next").onclick=()=>{
  const i=base.findIndex(a=>a.tag===rows[0].tag);
  const row=base.slice(i+1).concat(base.slice(0,i+1)).find(a=>!a.ok);if(row)select(row)
 };
 document.addEventListener("click",e=>{
  const a=e.target.closest("a");if(!a)return;
  if(a.dataset.go)select(base.find(x=>x.tag===a.dataset.go));
  if(a.dataset.variant){$("method").value=a.dataset.variant;load()}
 });
 window.addEventListener("resize",()=>requestAnimationFrame(paint));
 const tag=new URLSearchParams(location.search).get("trial"),q=rep.find(x=>x.tag===tag);
 select(q||base[0]);
}
try{start()}catch(e){error(e);throw e}
