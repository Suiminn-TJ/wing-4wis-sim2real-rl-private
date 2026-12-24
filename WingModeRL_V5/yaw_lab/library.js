"use strict";
// Trial keys and labels come only from the two verified catalogs.
(()=>{
 const ids=[...r.records];
 const groups=new Map(), byTag=new Map();
 const names={session3:"姿态任务",new3:"第二批未知折线",...profiles,yaw_deg_3:"恒偏 3°"};
 const labels={...methods,S:"S · 时间对齐 + 平滑"};
 const order=["base","A","B","Cdir","Ccmd","smooth","C","F","Fwarm","S"];
 const fail={...reasons,stale_pose:"定位过期",position:"位置",signed_spin:"转身方向",collision:"碰撞",protect_stop:"保护停止",unsafe:"安全验收",heading:"航向"};
 for(const line of ids){
  const [stage,tag,outcome,elapsed,peak,gap,blocked,start,prior,entry,signed,age,raw,left]=line;
  const [scene,profile,seed,method]=tag.split("__");
  const key=stage==="calibration"?"calibration":profile==="session3"?(scene.startsWith("P10_")?"unseen":"early"):profile;
  const record={tag,scene,profile,seed,method,outcome,elapsed,peak,gap,blocked,start,prior,entry,signed,age,raw,left,stage,key};
  byTag.set(tag,record);
  if(!groups.has(key))groups.set(key,new Map());
  const g=groups.get(key);
  if(!g.has(scene))g.set(scene,new Map());
  const h=g.get(scene);
  if(!h.has(seed))h.set(seed,[]);
  h.get(seed).push(record);
 }
 names.calibration="独立预标定";names.early="局部约束 · P2 / P3 / P5 / P6 / P9";
 names.unseen="第一批未知折线";
 const cohort=$("cohort"), routes=$("chooseScene"), initials=$("chooseSeed"),miss=$("miss");
 const available=list=>!miss.checked||list.some(a=>a.outcome!=="success");
 const seedOK=map=>[...map.values()].some(available);
 const sceneOK=map=>[...map.values()].some(seedOK);
 const list=(elem,vals,now,f)=>{fill(elem.id,vals.map(x=>[x,f(x)]));if(vals.includes(now))elem.value=now};
 const stamp=v=>v==null?"—":num(v,2);
 const brief=(m,s)=>{const x=m.find(x=>x.method===s);return x&&x.outcome!=="success"};
 function displaySet(pin){
  const rs=groups.get(cohort.value).get(routes.value).get(initials.value).sort((a,b)=>order.indexOf(a.method)-order.indexOf(b.method));
  table("catalog",["方法","判定","时间 / s","首次拟合目标 / s","区间峰值 / °","最小净空 / mm","拦截 / s","最大观测年龄 / ms","三维回放"],rs.map(x=>({
    on:pin===x.tag,cells:[labels[x.method],'<span class="'+(x.outcome==="success"?"good":"bad")+'">'+(fail[x.outcome]||x.outcome)+"</span>",
     stamp(x.elapsed),stamp(x.start),num(x.peak,4),stamp(x.gap),stamp(x.blocked),num(x.age,0),ready?'<a href="../index.html?trial='+x.tag+'">打开 ↗</a>':"本机启动后可用"]
  })));
  const a=rs[0],hint=[];
  if(a.signed!=null)hint.push("初始施加偏差 "+(a.signed>0?"+":"")+a.signed+"°。");
  if(a.key==="calibration")hint.push("独立直行 2.4 m。仅在同一恒偏条件下使用所得初值。");
  if(rs.some(a=>a.blocked>.9*a.elapsed))hint.push("有试次超过九成时间受到保护拦截，请检查起点及局部净空。");
  if(a.key==="over_age")hint.push("超过 200 ms 的反馈仍触发原保护，安全交权不计任务成功。");
  if(a.key==="rotated_map")hint.push("位置和航向共用错误坐标系时，轮速方向与地图位移仍可一致。需要独立方向参考。");
  if(rs.some(x=>x.method==="F"&&x.entry!=null&&(x.start==null||x.entry<x.start)))hint.push("在线版进入约束区时还没有产生首个非零校正目标。");
  if(rs.some(x=>x.stage==="revisit"))hint.push("这一组的 S 属于后续回归，未并入第一批统计。");
  if(a.key==="yaw_deg_3")hint.push("首批试次可在页面顶部切换同步时序回放。");
  if(a.key==="new3")hint.push("第二批采用独立编制的 30 条新路线和 5 组新初态。");
  if(!hint.length)hint.push("全部方案共享本组几何、初态、传感条件和验收脚本。");
  put("explain",hint.join(" "));
  if(location.hash==="#library"){
   const x=rs.find(x=>x.tag===pin)||rs[0];
   try{history.replaceState({},"","?record="+x.tag+"#library")}catch{}
  }
 }
 function loadSeeds(v){const map=groups.get(cohort.value).get(routes.value);
   list(initials,[...map.keys()].filter(k=>available(map.get(k))).sort(),v?.seed||initials.value,x=>x);displaySet(v?.tag)}
 function loadRoutes(v){const map=groups.get(cohort.value);
   list(routes,[...map.keys()].filter(k=>seedOK(map.get(k))),v?.scene||routes.value,x=>x);loadSeeds(v)}
 function loadGroups(v){
   list(cohort,["unseen","new3","early","yaw_deg_3","D2p","yaw_deg_1p5","yaw_deg_5","calibration",...Object.keys(profiles)].filter((k,i,a)=>a.indexOf(k)===i&&groups.has(k)&&sceneOK(groups.get(k))),v?.key||cohort.value,x=>names[x]||x);loadRoutes(v)
 }
 put("libTotal",ids.length.toLocaleString()+" 条独立记录");
 put("libHint",ready?"打开任意试次可查看原始轨迹、车身与四轮。封存组合仅供回放，另选条件即可在副本中仿真。":"离线可查所有试次的关键量。双击「启动航向实验.cmd」后可从这里打开三维回放。");
 let chosen=byTag.get(new URLSearchParams(location.search).get("record"));
 if(!chosen)chosen=byTag.get("P10_936503__session3__986102__Fwarm");
 loadGroups(chosen);
 initials.onchange=()=>displaySet();routes.onchange=()=>loadSeeds();cohort.onchange=()=>loadRoutes();miss.onchange=()=>loadGroups();
 if(r.sync){
   $("extra").innerHTML='<div class="heading"><div><div class="eyebrow">补充验证 · S</div><h2>按定位时间戳对齐轮速</h2></div><a href="evidence/sync_paired.csv">独立配对结果 ↓</a></div><div class="scroll" id="extraRows"></div><p id="syncNote"></p>';
   const n={new:"第二批未知折线",retest_replication:"回归 · 原 6 条路线",retest_early:"回归 · 起步约束",retest_unseen:"回归 · 此前 4 条问题路线"};
   const get=(k,m)=>r.sync.groups.find(a=>a.group===k&&a.method===m);
   table("extraRows",["试验组","F","S","S 最小净空 / mm","S 碰撞","S 未交权","S 超时"],r.sync.groups.filter(a=>a.method==="S").map(x=>{
    const f=get(x.group,"F");
    return {on:x.group==="new",cells:[n[x.group]||profiles[x.group]||x.group,pct(f),pct(x),num(x.gap_min_mm),x.collision,x.n-x.released,x.timed_out]}
   }));
   const d=r.sync.comparison;
   put("syncNote","第二批按 30 条新路线与 5 组新初态配对，成功率变化 "+num(d.delta,1)+" 个百分点，配对 95% 区间 "+ci(d)+"。S 用带时间戳的独立位置修正对齐同步轮速，短时降速期间冻结校正并保留位移历史。回归集只供诊断。");
   put("stamp","判定 1 ms  ·  展示 20 ms  ·  主实验 "+r.info.total.toLocaleString()+" 次  ·  补充 "+r.sync.runs+" 次")
 }
 if(location.hash==="#library")requestAnimationFrame(()=>$("library").scrollIntoView({behavior:"instant"}))
})();
