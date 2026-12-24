"use strict";
const $=id=>document.getElementById(id), D=window.V5_EVIDENCE;
const tx=(id,s)=>$(id).textContent=s, opt=(id,v,s)=>$(id).add(new Option(s,v));
const el=(name,text)=>{const a=document.createElement(name);if(text!=null)a.textContent=text;return a};
const n=(v,d=2)=>v==null||!isFinite(v)?"—":Number(v).toFixed(d);
const mean=values=>values.length?values.reduce((a,b)=>a+b,0)/values.length:null;
const sum=(data,f)=>data.reduce((s,r)=>s+Number(f(r)),0);
const order=["V5-OMNI","V5-OPT","V5-EQUAL","V5-RL-41001","V5-RL-41002","V5-RL-41003","Omni","Expert","P41001","P41002","P41003"];
const stages={nominal:"标称 · P1 至 P10",regression:"回归 · T1 至 T10",stress:"扰动 · 执行与定位",sensing:"扰动 · 局部扫描"};
const why={success:"通过",timeout:"超时",interval_yaw:"区间朝向",fixed_yaw:"固定航向",signed_spin:"有向旋转",sequence:"门点顺序",
   ordered_gates:"门点遗漏",turn:"旋转条件",stale_pose:"定位超龄",scan_unavailable:"连续无有效回波",protection:"保护停止",safety:"安全",collision:"碰撞",dock_miss:"停靠偏差",release:"未交权",early_release:"提前交权",stale_command:"超龄命令"};
const desc={D2:"D2 · 精确状态",D2p:"D2p · 估计状态",D3:"D3 · 局部扫描",scan_absent:"回波全缺失",scan_blind:"110° 遮挡",scan_short:"0.85 m 视距",combo_mild:"组合扰动 1",combo_edge:"组合扰动 2",asym:"四轮转向不一致"};
const stats={ok:"通过率 / %",cap:"失败记 135 s 的平均时间",time:"任务时间 / s",still:"近静止时间 / s",rms:"路径 RMSE / mm",angle:"最大约束角差 / °",switches:"换模 / 次",rapid:"1.8 s 内往返换模 / 次",jerk:"加加速度 RMS / m/s³",slip:"轮胎侧滑 / mm/s",steer:"平均每轮转角总变化 / °",gap:"最小净空 / mm"};
const entries=D.rows.map(a=>{
 const r=Object.fromEntries(D.columns.map((k,i)=>[k,a[i]]));r.tag=[r.scene,r.profile,r.seed,r.method].join("__");return r;
});
const all=new Map(entries.map(r=>[r.tag,r]));
let list=[],page=0,limit=20,sort="",sign=1,active=null,paired=[],available=false;
let clock=0,end=1,running=false,then=0,generation=0,records=null;
const aliases={Omni:"V4 · OMNI",Expert:"V4 · 专家",P41001:"V4 · PPO 41001",P41002:"V4 · PPO 41002",P41003:"V4 · PPO 41003"};
const model=k=>aliases[k]||k;
let token="";
async function localRun(action,id){
 const res=await fetch("/api/"+action,{method:"POST",headers:{"Content-Type":"application/json","X-Wing":token},body:JSON.stringify({id})});
 const data=await res.json();
 if(!res.ok)throw Error(data.error?.message||"本机记录不可用");
 return data
}
function linkRow(r){
 if(r.personal)return "index.html?local="+encodeURIComponent(r.tag);
 const url="index.html?case="+encodeURIComponent(r.scene);
 if(available)return url+"&tag="+encodeURIComponent(r.tag);
 return D.built.includes(r.scene)&&r.profile==="D2"&&r.seed===(r.stage==="regression"?731001:810001)&&r.method==="V5-OMNI"?url:null
}
function choices(){
 const stage=$("stage").value;
 const set=entries.filter(r=>r.stage===stage);
 const titles={scene:"全部路线",profile:"全部条件",method:"全部方案",failure:"全部记录",seed:"全部种子"};
 for(const key of Object.keys(titles)){
  $(key).replaceChildren();opt(key,"",titles[key]);
  if(key==="failure")opt(key,"failed","所有未通过");
  if(key==="scene")for(const prefix of ["P10","T10"]){
   if(set.some(r=>r.scene.startsWith(prefix+"_")))opt(key,prefix+"_*",prefix+" · 随机路线全集")
  }
  const keys=[...new Set(set.map(r=>r[key]))];
  if(key==="scene"||key==="seed")keys.sort((a,b)=>String(a).localeCompare(String(b),"en",{numeric:true}));
  if(key==="method")keys.sort((a,b)=>order.indexOf(a)-order.indexOf(b));
  for(const v of keys)opt(key,v,key==="scene"?v+" · "+D.labels[v]:key==="method"?model(v):key==="failure"?why[v]||v:key==="profile"?desc[v]||v:v)
 }
 update()
}
function update(){
 const match=["stage","scene","profile","method","failure","seed"].map(k=>[k,$(k).value]);
 list=entries.filter(r=>match.every(([k,v])=>!v||(v==="failed"?!r.ok:v.endsWith("*")?String(r[k]).startsWith(v.slice(0,-1)):String(r[k])===v)));
 page=0;summary();drawTable()
}
function summary(){
 const nr=list.length,total=sum(list,r=>r.ok);
 tx("summary",nr+" 次");tx("count",nr+" 条");
 const k=$("metric").value,passed=!["ok","cap"].includes(k);
 const bars=$("bars");bars.replaceChildren();const data=[];
 const causes={};
 for(const r of list)if(!r.ok)causes[r.failure]=(causes[r.failure]||0)+1;
 for(const m of order){
  const group=list.filter(r=>r.method===m);if(!group.length)continue;
  const measured=group.filter(r=>(r.ok||!passed)&&r[k]!=null);
  const val=mean(measured.map(r=>k==="ok"?r.ok*100:r[k]));
  data.push([m,val,measured.length,sum(group,r=>r.ok),group.length]);
 }
 const cap=k==="ok"?100:Math.max(.000001,...data.map(x=>x[1]||0));
 for(const [name,val,count,good,all] of data){
  const row=el("div");row.className="bar";const rail=el("div");const fill=el("i");
  rail.className=name.startsWith("V5-RL")?"rl":name.startsWith("V5")?"v":"";
  fill.style.width=(100*(val||0)/cap)+"%";rail.append(fill);
  row.append(el("label",model(name)),rail,el("span",k==="ok"?good+"/"+all+"   "+n(val,1)+"%":n(val,3)+"  n="+count));bars.append(row)
 }
 tx("taskLabel",stages[$("stage").value]);tx("note",nr?(passed?"各方案仅统计本组通过且该指标可测的试次。组间分母可能不同，严格配对差异见报告。":"包含全部尝试。冻结迁移沿用 V4 权重，接入 V5 跟踪器及候选动作限制。"):"此组合没有记录，请调整筛选范围。");
 const measures=[["独立验收通过",total+" / "+nr],["通过率",nr?n(100*total/nr,1)+"%":"—"],
 ["碰撞 / 净空底线侵犯",sum(list,r=>r.collision)+" / "+sum(list,r=>r.floor_violation)],
 ["未交还控制权",sum(list,r=>!r.released)],["原生成功但未过独立验收",sum(list,r=>r.native_success&&!r.ok)],
 ["最小实测净空",nr?n(Math.min(...list.map(r=>r.gap)),1)+" mm":"—"]];
 $("numbers").replaceChildren(...measures.map(([a,b])=>{const e=el("div");e.append(el("b",a),el("strong",b));return e}));
 tx("failSummary",nr?Object.keys(causes).length?Object.entries(causes).sort((a,b)=>b[1]-a[1]).map(([key,v])=>(why[key]||key)+" "+v).join("　·　"):"当前范围均通过独立验收。":"无符合记录。")
}
const columns=[["scene","路线"],["seed","种子"],["method","方案"],["profile","条件"],["failure","验收"],["time","时间 s"],["rms","RMSE mm"],["angle","角差 °"],["gap","净空 mm"],["still","近静止 s"],["switches","换模"],["jerk","jerk"],["slip","侧滑 mm/s"],["link","查看"]];
function grid(id,data,detail){
 const table=$(id),head=el("tr");
 const keys=columns.filter(c=>!(detail&&["scene","seed","profile"].includes(c[0])));
 for(const [k,v] of keys){
  const th=el("th");
  if(detail||k==="link")th.textContent=v;
  else {const b=el("button",v+(k===sort?(sign>0?" ↑":" ↓"):""));b.onclick=()=>{sign=sort===k?-sign:1;sort=k;page=0;drawTable()};th.append(b)}
  head.append(th)
 }
 table.tHead.replaceChildren(head);const body=table.tBodies[0];body.replaceChildren();
 for(const r of data){
  const tr=el("tr");if(r===active)tr.className="current";
  for(const [k] of keys){
   const td=el("td");
   if(k==="failure"){const e=el("span",why[r.failure]||r.failure);e.className=r.ok?"pass":"no";e.title=r.failure;td.append(e);if(!r.released){const note=el("span","未确认交权");note.className="no";td.append(" ",note)}}
   else if(k==="link"){
    if(!detail){const b=el("button","配对");b.onclick=()=>select(r);td.append(b)}
    else {const link=linkRow(r);const a=el("a",link?"回放 ↗":"查看路线");a.href=link||"index.html?case="+encodeURIComponent(r.scene);td.append(a)}
   }else if(k==="method")td.textContent=model(r.method);
   else if(k==="scene"||k==="profile")td.textContent=r[k];
   else td.textContent=n(r[k],["switches","seed"].includes(k)?0:k==="angle"?3:2);
   tr.append(td);
  }
  body.append(tr)
 }
}
function drawTable(){
 if(sort)list.sort((a,b)=>a[sort]==null?b[sort]==null?0:1:b[sort]==null?-1:sign*(typeof a[sort]==="number"?a[sort]-b[sort]:a[sort].localeCompare(b[sort],"en",{numeric:true})));
 grid("table",list.slice(page*limit,(page+1)*limit),false);
 tx("page",(page+1)+" / "+Math.max(1,Math.ceil(list.length/limit)));
 $("prev").disabled=!page;$("next").disabled=(page+1)*limit>=list.length;
 tx("helpText","角差列为已观测强制区的峰值。未走完整线时不报告全程 RMSE。"+(available?"选择配对可同步检查两条实跑轨迹。":"要查看每次试验的三维记录，请运行“启动仿真.cmd”。"))
}
function select(r,group){
 stop();generation++;records=null;active=r;paired=group||entries.filter(a=>a.scene===r.scene&&a.seed===r.seed&&a.profile===r.profile).sort((a,b)=>order.indexOf(a.method)-order.indexOf(b.method));
 tx("pairName",r.personal?"自绘仿真 · 同一任务的实跑结果":r.scene+" · "+D.labels[r.scene]);
 tx("pairNote",r.profile+"    /    初态 "+r.seed+"    /    "+model(r.method)+"    ·    已通过姿态区 "+r.arrows_passed+"/"+r.arrow_count+"    ·    "+(r.released?"已交权":"未确认交权"));
 grid("matched",paired,true);$("against").replaceChildren();
 for(const other of paired)if(other!==r)opt("against",other.tag,model(other.method));
 if(!$("detail").open)$("detail").showModal();
 $("compare").hidden=!available||paired.length<2;$("movieLink").replaceChildren();
 for(const item of D.videos.filter(v=>v.tags.includes(r.tag))){
  const b=el("button","▶ "+item.title);b.onclick=()=>movie(item);$("movieLink").append(b)
 }
 if(r.personal)$("movieLink").append(el("p",paired.length<2?
  "还没有同条件的其他方案。点击表中回放，在工作台只切换控制方案，重新运行后即可对比。":
  "同一引擎、任务、规划、扰动、种子与初态。每种对照方案取最近 20 条记录中的最新一次，个人记录单独展示。"));
 if(!available)$("movieLink").append(el("p","离线模式可直接观看精选示例。双击启动仿真.cmd，可按任一试次对比曲线。"));
 else if(paired.length>1)loadPair()
}
async function loadPair(){
 stop();const version=++generation;
 const other=paired.find(r=>r.tag===$("against").value);records=null;
 tx("compareText","读取原始轨迹并校验 SHA-256…");
 try{
  const data=await Promise.all([active,other].map(async r=>{
   let a;
   if(r.personal){
    a=await localRun("recall",r.tag);
    if(a.replay.trace_sha!==r.trace_sha)throw Error("记录校验发生变化，请刷新页面")
   }else{
    const res=await fetch("/api/replay/"+encodeURIComponent(r.tag));
    if(!res.ok)throw Error("原始记录未就绪");
    a=await res.json()
   }
   return {r,line:a.replay.series,xy:a.plan.path,angles:a.replay.metrics.angles}
  }));
  if(version!==generation||!$("detail").open)return;
  records=data;end=Math.max(...records.map(a=>a.r.time));
  const peaks=data[0].angles.filter(a=>a.reason==="angle").map(a=>a.peak_s);
  seek(peaks.length?Math.min(...peaks):end*.48)
 }catch(e){tx("compareText",e.message)}
}
const colors=["#167b69","#245ed1"];
function canvas(id){
 const c=$(id),w=c.clientWidth,h=c.clientHeight,r=Math.min(2,devicePixelRatio);
 c.width=Math.round(w*r);c.height=Math.round(h*r);const g=c.getContext("2d");g.scale(r,r);
 g.font='12px "Microsoft YaHei",sans-serif';g.textBaseline="middle";g.fillStyle="#435d6f";g.lineJoin="round";
 const path=(xy,col,width=2)=>{g.lineWidth=width;g.strokeStyle=col;g.beginPath();xy.forEach(([x,y],j)=>j?g.lineTo(x,y):g.moveTo(x,y));g.stroke()};
 return {g,w,h,path}
}
function seek(t){
 if(!records)return;clock=Math.max(0,Math.min(end,t));
 $("scrub").value=Math.round(clock/end*1000);tx("clock",n(clock)+" / "+n(end)+" s");
 const rows=records.map(a=>{
  let lo=0,hi=a.line.length-1;
  while(lo<hi){const mid=Math.ceil((lo+hi)/2);if(a.line[mid][0]>clock)hi=mid-1;else lo=mid}
  return [lo,a.line[lo]]
 });
 {
  const {g,w,h,path}=canvas("track"),xy=records[0].xy;
  const xx=xy.map(p=>p[0]),yy=xy.map(p=>p[1]),minx=Math.min(...xx),miny=Math.min(...yy),maxx=Math.max(...xx),maxy=Math.max(...yy);
  const scale=Math.min((w-68)/Math.max(.25,maxx-minx),(h-78)/Math.max(.25,maxy-miny));
  const pt=([x,y])=>[w/2+scale*(x-(minx+maxx)/2),h/2+10-scale*(y-(miny+maxy)/2)];
  g.fillText("实际轨迹与航向   /   原始线为灰色",14,18);path(xy.map(pt),"#bccbd3",6);
  records.forEach((a,j)=>{const [i,r]=rows[j];const [x,y]=pt([r[1],r[2]]);
   g.globalAlpha=.9;path(a.line.slice(0,i+1).map(b=>pt([b[1],b[2]])),colors[j],j===0?4:2);
   g.save();g.translate(x,y);g.rotate(-r[3]);g.fillStyle=colors[j];g.beginPath();g.moveTo(18,0);g.lineTo(-8,-8);g.lineTo(-4,0);g.lineTo(-8,8);g.closePath();g.fill();g.restore();
  });
 }
 {
  const {g,w,h,path}=canvas("curve");const y=v=>h-24-(h-68)*v/.6,x=v=>39+v*(w-60)/end;
  g.fillText("平移速度 / (m/s)",14,18);
  for(const k of [0,.2,.4,.6]){g.fillText(n(k,1),9,y(k));path([[x(0),y(k)],[x(end),y(k)]],"#cbd9dd",1)}
  records.forEach((a,j)=>{const [i,r]=rows[j];path(a.line.map(v=>[x(v[0]),y(v[6])]),colors[j]);g.fillStyle=colors[j];g.beginPath();g.arc(x(r[0]),y(r[6]),4,0,Math.PI*2);g.fill()});
  path([[x(clock),31],[x(clock),h-21]],"#192d38",1);
  g.fillStyle="#48627d";g.fillText(n(end,1)+" s",w-60,h-10)
 }
 $("compareText").replaceChildren(...rows.map((a,j)=>{const e=el("div"),r=a[1];
  e.style.color=colors[j];e.textContent=model(records[j].r.method)+"    "+(clock>=records[j].r.time?"已结束  ":"")+["","CRUISE","CRAB","SPIN","","OMNI"][r[7]]+"    速度 "+n(r[6],3)+" m/s    横差 "+n(r[5]*1000,1)+" mm    车头 "+n(r[3]*180/Math.PI,1)+"°    净空 "+n(r[9]*1000,1)+" mm";return e
 }))
}
function stop(){running=false;tx("play","播放")}
function draw(t){if(!running)return;seek(clock+Math.min(0.12,(t-then)/1000)*2);then=t;if(clock>=end)stop();else requestAnimationFrame(draw)}
function movie(item){
 tx("movieName",item.title);$("player").src="videos/"+item.name+".mp4";$("theater").showModal();$("player").play().catch(()=>{})
}
function download(){
 if(!list.length)return;
 const csv=[D.columns.join(","),...list.map(r=>D.columns.map(k=>JSON.stringify(r[k]??"")).join(","))].join("\r\n");
 const a=el("a");a.href=URL.createObjectURL(new Blob(["\ufeff",csv],{type:"text/csv;charset=utf-8"}));
 a.download="V5_"+$("stage").value+"_selection.csv";a.click();setTimeout(()=>URL.revokeObjectURL(a.href),2000)
}
function probePanel(){
 $("probe").hidden=false;
 for(const [k,v] of [["P1","P1 中段朝右"],["P4","P4 折线"],["P8","P8 掉头"]])opt("probeCase",k,v);
 opt("probeFault","freeze_pose","冻结位姿");opt("probeFault","blank_scan","扫描中断");
 for(const k of ["V5-OMNI","V5-OPT"])opt("probeMethod",k,k);
 for(let k=810001;k<810006;k++)opt("probeSeed",k,k);
 const ids=["probeCase","probeFault","probeSeed","probeMethod"];
 function target(){$("loadFault").href="index.html?tag="+encodeURIComponent(ids.map(k=>$(k).value).join("__"))}
 for(const k of ids)$(k).onchange=target;
 target()
}
async function init(){
 for(const [key,value] of Object.entries(stages))if(entries.some(e=>e.stage===key))opt("stage",key,value);
 for(const [key,value] of Object.entries(stats))opt("metric",key,value);
 for(const k of ["scene","profile","method","failure","seed"])$(k).onchange=update;
 for(const item of D.videos){const b=el("button"),im=el("img");im.loading="lazy";im.src="web/poster/"+item.name+".webp";im.alt="";b.className="film";b.append(im,el("span","▶  "+item.title));b.onclick=()=>movie(item);$("movies").append(b)}
 $("metric").onchange=summary;$("stage").onchange=choices;$("reset").onclick=()=>{sort="";$("stage").value="nominal";$("metric").value="ok";choices()};
 $("prev").onclick=()=>{page--;drawTable()};$("next").onclick=()=>{page++;drawTable()};
 $("csv").onclick=download;
 $("stop").onclick=()=>$("theater").close();$("theater").onclose=()=>{$("player").pause();$("player").removeAttribute("src")};
 $("close").onclick=()=>$("detail").close();$("detail").onclose=()=>{generation++;stop();records=null};
 $("scrub").oninput=()=>{stop();seek(end*+$("scrub").value/1000)};
 $("against").onchange=loadPair;
 $("play").onclick=()=>{if(running)return stop();if(!records)return;if(clock>=end)seek(0);running=true;then=performance.now();tx("play","暂停");requestAnimationFrame(draw)};
 $("curve").onclick=e=>{stop();seek(end*(e.offsetX-39)/($("curve").clientWidth-60))};
 addEventListener("resize",()=>{if(records)seek(clock)});
 const tag=new URLSearchParams(location.search).get("tag");
 if(all.has(tag))$("stage").value=all.get(tag).stage;
 choices();
 if(/^https?:$/.test(location.protocol))try{
  const r=await fetch("/api/info"),info=r.ok?await r.json():{};if(info.engine==="MuJoCo"){
   token=info.token;
   available=true;probePanel();tx("connection","可加载原始记录");$("connection").classList.add("live");drawTable()
  }
 }catch(e){}
 const id=new URLSearchParams(location.search).get("local");
 if(id)try{
  if(!available)throw Error("请启动本地工作台后再访问个人对比。");
  const a=await localRun("paired",id);
  select(a.rows[0],a.rows)
 }catch(e){tx("helpText",e.message);$("helpText").scrollIntoView({block:"center"})}
 else if(all.has(tag))select(all.get(tag))
}
init();
