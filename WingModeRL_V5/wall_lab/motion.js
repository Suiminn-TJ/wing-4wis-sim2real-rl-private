"use strict";
(()=>{
 const archive=window.MOTION;
 if(!archive)return;
 const row=(cells,selected=false)=>"<tr"+(selected?' class="active"':"")+">"+cells.map(c=>"<td>"+c+"</td>").join("")+"</tr>";
 const options=(id,values,format=x=>x,selected=$(id).value)=>{
   $(id).replaceChildren();
   values.forEach(v=>add(id,v,format(v)));
   if(values.map(String).includes(selected))$(id).value=selected;
 };
 const ci=(v,n=2)=>v==null||v.delta==null?"—":sign(v.delta,n)+" ["+sign(v.low,n)+", "+sign(v.high,n)+"]";
 const watch=(id,at,label)=>!LIVE||at==null?label:'<a href="../?trial='+encodeURIComponent(id)+'&amp;at='+at+'">'+label+' ▶</a>';
 function steer(data){
   const series=data.rows;
   const changes=series.map((x,i)=>x.changed_rr?i:-1).filter(i=>i>=0);
   const bar=$("servoTime"),paper=$("servoGraph");
   $("servo").hidden=false;
   bar.max=series.length-1;
   bar.value=changes[0];
   const fields=[["computed_rr_deg","#2565c6"],["issued_rr_deg","#b3521d"],["sensed_rr_deg","#03826c"]];
   function show(){
     const i=+bar.value,r=series[i],w=paper.clientWidth,h=paper.clientHeight;
     if(!w||!h)return;
     const ratio=Math.min(3,devicePixelRatio||1);
     paper.width=Math.round(w*ratio);paper.height=Math.round(h*ratio);
     const g=paper.getContext("2d");
     g.scale(ratio,ratio);
     const x=k=>40+(w-62)*k/(series.length-1),y=a=>11+(h-38)*(110-a)/220;
     const line=(x1,y1,x2,y2,c,t=1)=>{
       g.beginPath();g.moveTo(x1,y1);g.lineTo(x2,y2);g.strokeStyle=c;g.lineWidth=t;g.stroke();
     };
     g.font="12px Consolas,monospace";g.fillStyle="#536c78";g.textAlign="right";
     for(const a of [-100,-50,0,50,100]){
       g.fillText(a+"°",35,y(a)+4);line(40,y(a),w-22,y(a),a?"#e6ecee":"#cbd9dd");
     }
     g.textAlign="center";
     const step=w<520?50:25;
     for(let k=0;k<series.length;k+=step){
       g.fillText(series[k].t.toFixed(2)+" s",x(k),h-5);
     }
     for(const [field,color] of fields){
       g.beginPath();g.lineWidth=field==="sensed_rr_deg"?2.8:1.7;g.strokeStyle=color;
       let connected=false;
       series.forEach((v,k)=>{
         const a=v[field];
         if(a==null){connected=false;return}
         if(connected)g.lineTo(x(k),y(a));else g.moveTo(x(k),y(a));
         connected=true;
       });
       g.stroke();
     }
     const dot=(j,a,c,size)=>{g.fillStyle=c;g.beginPath();g.arc(x(j),y(a),size,0,Math.PI*2);g.fill()};
     for(const j of changes)dot(j,series[j].computed_rr_deg,"#b73927",3.2);
     line(x(i),5,x(i),h-22,"#232e45",1.4);
     for(const [key,c] of fields)if(r[key]!=null)dot(i,r[key],c,4);
     const val=x=>x==null?"—":sign(x,2)+"°";
     $("servoStats").innerHTML=[["时刻",fmt(r.t)+" s"],["复算角",val(r.computed_rr_deg)],["下发角",val(r.issued_rr_deg)],["关节反馈",val(r.sensed_rr_deg)],["驱动目标峰值",fmt(r.peak_rpm_target,1)+" rpm"]].map(([k,v])=>"<span>"+k+"<b>"+v+"</b></span>").join("");
     const state=!r.at_rest?"当前帧不满足停稳复算条件。":r.waiting?"正在等待连续停稳。":(r.changed_rr?"右后轮选取的等价方向发生跳变。":"当前处于停稳摆轮。")+(r.margin?"至少一个舵轮触及 0.15 rad 的指令超前限幅。":"");
     put("servoText",state+"共 "+series.length+" 帧，"+series.filter(v=>v.at_rest).length+" 帧通过独立复核。右后轮复算目标有 "+changes.length+" 次跳变。实测角是否跨越相同角度可对照绿色曲线。");
   }
   $("servoNext").onclick=()=>{bar.value=changes.find(i=>i>+bar.value)??changes[0];show()};
   $("servoPrev").onclick=()=>{bar.value=changes.slice().reverse().find(i=>i<+bar.value)??changes.at(-1);show()};
   bar.oninput=show;
   const pick=e=>{
     const rect=paper.getBoundingClientRect();
     bar.value=Math.round(clamp((e.clientX-rect.left-40)/(rect.width-62),0,1)*(series.length-1));
     show();
   };
   paper.onpointerdown=e=>{paper.setPointerCapture(e.pointerId);pick(e)};
   paper.onpointermove=e=>{if(paper.hasPointerCapture(e.pointerId))pick(e)};
   new ResizeObserver(show).observe(paper);show();
 }
 function delay(data){
   const keys=Object.keys(data.starts);
   const name=k=>k.replace("__"," · ");
   options("delayRoute",keys,name,"P10_1213209__X17W");
   const ms=data.groups.slice(0,7).map(x=>x.ms);
   options("delayValue",ms,v=>v+" ms","120");
   $("latency").hidden=false;
   const sum=data.summary;
   put("delayNote",sum.n+" 个条件，含 55 次原记录"+(sum.reproduced?"和 "+sum.reproduced+" 个标称复跑":"")+"。逐拍核验 "+sum.queue_ticks.toLocaleString("zh-CN")+" 次转向队列状态。失败 "+sum.failures+"，碰撞 "+sum.collision+"，安全底线触发 "+sum.unsafe+"，未交权 "+sum.unreleased+"。跳变按相邻可复算帧中相同轮的目标角差超过 120° 统计，四轮相加。七个离散仿真点无法确定实车延迟上限。");
   function detail(){
     const id=$("delayRoute").value,di=+$("delayValue").value,s=$("delaySeed").value;
     const group=d=>d.scene+"__"+d.method===id;
     const g=data.groups.filter(group);
     $("delayRows").innerHTML=g.map(v=>row([v.ms,v.passed+" / "+v.n,v.gained,v.lost,fmt(v.mean_elapsed_s),
       fmt(v.mean_no_motion_s),fmt(v.mean_servo_changes,1),fmt(v.min_clearance_mm,1),v.unreleased],di===v.ms)).join("");
     const pair=data.effects.filter(r=>group(r)&&r.ms===di);
     const p=k=>pair.find(r=>r.metric===k);
     const time=p("elapsed_s");
     const effect=time.included?"共同通过的 "+time.included+" 对平均耗时变化 "+ci(time)+" 秒，近停变化 "+ci(p("no_motion_s"))+" 秒。":"没有共同通过的样本，无法比较完成时间。";
     put("delayDiff",di+" ms 相对标称 60 ms。"+effect+"全部 "+time.pairs+" 对的平均目标跳变次数变化 "+ci(p("servo_changes"))+"。方括号为 10,000 次配对重采样的 95% 区间。");
     const test=data.starts[id][s],v=test[di],base=test[60];
     put("delayCase","初态 "+s+"　·　60 ms 为"+why(base[0])+"，"+fmt(base[1])+" 秒。"+di+" ms 为"+why(v[0])+"，"+fmt(v[1])+" 秒，最小净空 "+fmt(v[4],1)+" mm。失败时长含保护退出。");
     $("delayTrial").innerHTML=ms.map(d=>{const [res,t,idle,j,gap,tag,at]=test[d];return row([d,watch(tag,at,why(res)),fmt(t),fmt(idle),j,fmt(gap,1)],d===di)}).join("");
   }
   function update(){
     options("delaySeed",Object.keys(data.starts[$("delayRoute").value]));
     detail();
   }
   $("delayRoute").onchange=update;
   $("delayValue").onchange=$("delaySeed").onchange=detail;
   update();
 }
 function ride(data){
   const stages={fresh_flow:"联合转身 · 首次评估",fresh_ride:"滤波路线 · "+(data.primary==="fresh_flow"?"回归":"首次评估"),fresh_wheel:"轮组规划 · 回归",fresh_tour:"复合巡检 · 回归",fresh_entry:"进点姿态 · 回归",fresh_join:"连续朝向 · 回归",core:"核心与设备方向 · 回归"};
   const names={A:"A 进点定向",W:"W 转身调度",F:"F 定向与滤波",G:"G 转身与滤波",B:"B 分步转身",L:"L 自由区规划",P:"P 停转控制",J:"J 联合转身"};
   const origins={previous:"上轮原记录",alias:"同条件复用",parent:"原始归档",identical:"同条件复用",stored:"完整轨迹",receipt:"摘要与哈希"};
   const g=()=>$("rideGroup").value;
   options("rideGroup",Object.keys(stages).filter(k=>data.starts[k]),k=>stages[k],data.primary);
   $("ride").hidden=false;
   function compare(){
     const [a,b]=$("rideCompare").value.split("-");
     const v=data.paired.filter(k=>k.scope===g()&&k.a===a&&k.b===b);
     const success=v.find(t=>t.metric==="ok");
     const gate=data.gates.find(k=>k.arm===a);
     const status=!gate?"仅作因素对照。":gate.upgraded?"满足预设升级要求。":!gate.complete_regression?"尚未覆盖全部回归门槛。":"未达到全部升级要求。";
     put("rideSummary",a+" 相对 "+b+" 的通过率变化 "+sign(success.delta,2)+" 个百分点，95% 配对区间 ["+sign(success.lower,2)+", "+sign(success.upper,2)+"]。新增通过 "+success.a_only+"，损失 "+success.b_only+"，共同通过 "+success.both+" / "+success.pairs+"。相对 A 的整体门槛评定中，"+a+" "+status);
     put("rideArm",a);put("rideBase",b);
     const groups=data.groups.filter(x=>x.stage===g());
     $("rideRows").innerHTML=groups.map(r=>row([names[r.method],r.passed+" / "+r.n,r.collisions,r.unreleased,fmt(r.no_motion_s),fmt(r.jerk_rms_m_s3),fmt(r.steering_total_deg,1),fmt(r.passed_s),fmt(r.passed_rms_mm,3)],r.method===a)).join("");
     motionRows("rideQuality",v.filter(q=>q.subset==="both"),true);
     detail();
   }
   function detail(){
     const route=$("rideRoute").value,seed=$("rideSeed").value;
     const trial=data.starts[g()][route][seed];
     $("rideRuns").innerHTML=Object.entries(trial).map(([k,[state,t,idle,jerk,num,mm,deg,origin,at]])=>{
       const url="../?draw="+encodeURIComponent([route,g(),seed,k].join("__"));
       const link=LIVE?'<a href="'+url+'">'+names[k]+" ↗</a>":names[k];
       return row([link,watch([route,g(),seed,k].join("__"),at,why(state)),origins[origin],fmt(t),fmt(idle),fmt(jerk),num,fmt(mm,1),fmt(deg,3)],k===$("rideCompare").value[0]);
     }).join("");
     put("rideHint",(LIVE?"点方案名可复制原画复跑，点 ▶ 打开封存轨迹。失败默认跳到退出触发前一秒。":"从启动脚本打开本页后可复制到编辑器。")+"同条件复用表示相同任务、初态、传感设置、计划及控制代码只执行一次。姿态列仅反映已到达的要求，未完整通过时另看失败原因。");
   }
   function route(){options("rideSeed",Object.keys(data.starts[g()][$("rideRoute").value]));detail()}
   function update(){
     const names=data.paired.filter(x=>x.scope===g()&&x.metric==="ok").map(r=>r.a+"-"+r.b);
     options("rideCompare",names,x=>x.replace("-"," 相对 "));
     options("rideRoute",Object.keys(data.starts[g()]).sort());
     route();compare();
   }
   put("rideEvidence",Object.keys(data.starts).length+" 批任务合计 "+data.n.toLocaleString("zh-CN")+" 条记录。新画线与历史任务分开分析，初态在路线间复用，区间采用路线和初态交叉配对重采样。新执行中按公开输入复算 "+data.checks.toLocaleString("zh-CN")+" 次滤波。");
   $("rideGroup").onchange=update;$("rideRoute").onchange=route;
   $("rideSeed").onchange=detail;$("rideCompare").onchange=compare;
   update();
 }
 function crossed(data){
   $("crossed").hidden=false;
   const label={A:"A 进点定向",W:"W 转身调度",G:"G 转身与滤波",J:"J 联合转身"};
   const keys=Object.keys(data.starts);
   const display=k=>k.split(",").map(v=>sign(+v,0)+"°").join(" / ");
   options("crossPair",keys,display,"3,3");
   options("crossArm",Object.keys(label),m=>label[m],"J");
   function show(){
     const key=$("crossPair").value,m=$("crossArm").value;
     const trials=data.starts[key][$("crossSeed").value];
     const match=v=>[v.pose,v.mount].join(",")===key;
     $("crossRows").innerHTML=data.groups.filter(v=>v.method===m).map(x=>row([
       sign(x.pose,0)+"°",sign(x.mount,0)+"°",x.passed+" / "+x.n,x.gained,x.lost,fmt(x.min_reserve_s),
       fmt(x.mean_no_motion_s),fmt(x.min_clearance_mm,2)],match(x))).join("");
     $("crossTrial").innerHTML=Object.entries(trials).map(([arm,[state,t,end,res,deg,idle,tag,at]])=>
       row([label[arm],watch(tag,at,why(state)),fmt(t),fmt(end),fmt(res),fmt(idle),fmt(deg,3)],arm===m)).join("");
     const shift=data.paired.find(r=>match(r)&&r.a==="J"&&r.b==="A"&&r.metric==="ok");
     put("crossHint","当前偏差组合下，J 相对 A 的通过率变化 "+sign(100*shift.delta,1)+" 个百分点，95% 区间 ["+
       sign(100*shift.low,1)+", "+sign(100*shift.high,1)+"]。重采样时保留共用同一标定记录的成对初态。");
   }
   function update(){options("crossSeed",Object.keys(data.starts[$("crossPair").value]));show()}
   $("crossArm").onchange=$("crossSeed").onchange=show;
   $("crossPair").onchange=update;update();
 }
 function ranges(data){
   $("returnLimit").hidden=false;
   const study=()=>$("scanSet").value,book=()=>data.cases[study()];
   const describe={fresh_flow:"新画线 · 30 条",fresh_wheel:"已知失锁 · 3 条"};
   const names={A:"A 进点定向",W:"W 转身调度",J:"J 联合转身"};
   const name=m=>names[m[0]]+" "+(Number(m.slice(1))/10).toFixed(1)+" m";
   options("scanSet",Object.keys(describe),k=>describe[k],"fresh_wheel");
   const jump=(path,seed,k)=>{
     const distance=(Number(k.substring(1))/10).toFixed(1);
     const tag=[path,study(),seed,k[0],"range"+k.slice(1)].join("__");
     return LIVE?'<a href="../?draw='+encodeURIComponent(tag)+'">'+distance+" ↗</a>":distance;
   };
   function detail(){
     const path=$("scanPath").value,seed=$("scanStart").value,m=$("scanLaw").value;
     const trials=book()[path][seed];
     const base=trials[m+"17"][4];
     $("scanTrial").innerHTML=Object.entries(trials).filter(([k])=>k[0]===m).map(([k,[out,t,idle,gap,r,at]])=>
       row([jump(path,seed,k),watch([path,study(),seed,k[0],"range"+k.slice(1)].join("__"),at,why(out)),fmt(t),fmt(gap,2),...(r?[r[1],r[3],r[4],
          r[7]?"更新成功":({ambiguous:"覆盖不足",missing:"线段不足"}[r[6]]||r[6]),r[5]]:Array(5).fill("—"))],k.endsWith("17"))).join("");
     put("scanCaption",base?"后五列固定 1.7 m 轨迹，保留 "+fmt(base[0])+" 秒以前的全部状态，只替换最后到达的一圈扫描。整程结果另从起点独立运行。":"1.7 m 条件下未因失锁退出，没有需要替换的末帧。整程结果来自配对运行。");
     put("scanLast",(LIVE?"点击距离可载入原始路线复跑，点 ▶ 可读回原始轨迹。":"启动本机服务可载入原始路线复跑。")+"单帧更新通过只说明当时能恢复观测，不保证后续一定通过。已通过任务列出近停均值，航向估计按有效帧逐次算 RMS 再对试次取均值。");
   }
   function diff(){
     const [a,b]=$("scanDiff").value.split("-");
     const pairs=data.paired.filter(t=>t.a===a&&t.b===b),v=pairs.find(t=>t.metric==="ok");
     put("scanGain","通过率变化 "+sign(v.delta,2)+" 个百分点，95% 配对区间 ["+
       sign(v.lower,2)+", "+sign(v.upper,2)+"]。新增通过 "+v.a_only+"，新增失败 "+v.b_only+"，共同通过 "+v.both+" / "+v.pairs+"。");
     motionRows("scanQuality",pairs.filter(t=>t.subset==="both"),true);
   }
   function path(){options("scanStart",Object.keys(book()[$("scanPath").value]));detail()}
   function update(){
     const groups=data.groups.filter(v=>v.stage===study()),fresh=study()==="fresh_flow";
     $("scanRollouts").innerHTML=groups.map(v=>row([names[v.arm],fmt(v.dm/10,1),v.passed+" / "+v.n,v.wall_lost,v.collisions,
       v.unreleased,fmt(v.no_motion_s),fmt(v.mean_yaw_deg,3),fmt(v.passed_rms_mm,3)],v.dm===17)).join("");
     const c=data.last.filter(v=>v.stage===study());
     put("scanSummary",(fresh?"30 条路线与 5 个初态交叉配对，保持两种观测范围的完整分母。":
      "已知失锁的 3 条路线用于排查，不能推算一般走廊的通过率。")+(c.length?"固定原轨迹后，最后一帧能够恢复定位的次数为 "+
        c.map(r=>fmt(r.dm/10,1)+" m 下 "+r.updated+"/"+r.n).join("，")+"。":""));
     $("rangeCI").hidden=!fresh;
     if(fresh){
       const pairs=data.paired.filter(q=>q.metric==="ok").map(v=>v.a+"-"+v.b);
       options("scanDiff",pairs,p=>p.split("-").map(name).join(" 相对 "));diff();
     }
     options("scanPath",Object.keys(book()).sort());
     options("scanLaw",[...new Set(groups.map(x=>x.arm))],k=>names[k]);path();
   }
   $("scanSet").onchange=update;$("scanPath").onchange=path;
   $("scanStart").onchange=$("scanLaw").onchange=detail;$("scanDiff").onchange=diff;update();
 }
 steer(archive.servo);
 delay(archive.delay);
 if(archive.ride||archive.flow){
   const sets={flow:"联合转身 · 规划与控制拆分",ride:"控制滤波 · 平顺性"};
   options("rideStudy",Object.keys(sets).filter(k=>archive[k]),k=>sets[k]);
   $("rideStudy").onchange=()=>ride(archive[$("rideStudy").value]);$("rideStudy").onchange();
 }
 if(archive.cross)crossed(archive.cross);
 if(archive.ranges)ranges(archive.ranges);
})();
