"use strict";
(()=>{
 const data=D.selectors;
 if(!data)return;
 const names={"V5-ENTRY":"全向","ENTRY-OPT":"规则选模","ENTRY-EQUAL":"等速规则选模","ENTRY-RL":"冻结 PPO"};
 for(const x of data.fits)names[x.method]="PPO "+x.method.split("-").at(-1);
 const cases=data.groups.slice(1);
 for(const r of cases)add("mcase",r.method,names[r.method]+" 对比全向");
 $("selectors").hidden=false;
 const tableRow=(cells,selected=false)=>"<tr"+(selected?' class="active"':"")+">"+cells.map(v=>"<td>"+v+"</td>").join("")+"</tr>";
 function group(){
   const k=$("mcase").value;
   $("mrows").innerHTML=data.groups.map(r=>tableRow([names[r.method],r.passed+" / "+r.n,r.menu_multi_pct==null?"—":fmt(r.menu_multi_pct,1)+"%",
        r.voluntary??"—",fmt(r.switches),r.collisions,r.unreleased,fmt(r.no_motion_s)],r.method===k)).join("");
   const metrics=data.paired.filter(p=>p.a===k);
   const p=metrics.find(q=>q.metric==="ok"),g=data.gate.find(q=>q.method===k),f=data.forks.find(q=>q.method===k);
   const fit=k==="ENTRY-RL"?"三个权重通过数依次为 "+data.fits.map(x=>x.passed+"/"+x.n).join("、")+"。":"";
   put("mtext",names[k]+" 相对全向的成功率差为 "+sign(p.delta,1)+" 个百分点，95% 配对区间 ["+sign(p.lower,1)+", "+sign(p.upper,1)+"]。增加通过 "+p.a_only+"，损失 "+p.b_only+"，共同通过 "+p.both+" / "+p.pairs+"。"+fit+
        (g.eligible?"满足本组预设升级门槛。":"本组未达到替换全向方案的门槛。"));
   motionRows("mquality",metrics.filter(q=>q.subset==="both"),true);
   const gain=f.both_pass?"两条分支都成功的 "+f.both_pass+" 次中，主动换模让 "+f.faster+" 次更快、"+f.slower+" 次更慢，平均"+(f.realized_gain_s>=0?"节省 ":"增加 ")+fmt(Math.abs(f.realized_gain_s))+" 秒。":"";
   put("mfork",f.requests?"将 "+f.episodes+" 次执行中的 "+f.requests+" 次主动请求逐个改成保持原模式，直到该段结束或原模式不可行。"+gain+"主动换模使 "+f.gained+" 次由失败变成功，"+f.lost+" 次由成功变失败。多次干预可来自同一次执行，效果不能相加。":"本组没有可单独干预的主动换模请求。")
 }
 function detail(){
    const route=$("mroute").value,seed=$("mstart").value;
    const states=data.starts[route][seed];
    $("mruns").innerHTML=Object.entries(states).map(([method,v])=>{
      const path="../?draw="+encodeURIComponent([route,"D2",seed,method].join("__"));
      const name=LIVE?'<a href="'+path+'">'+names[method]+" ↗</a>":names[method];
      return tableRow([name,why(v[0]),v[1],fmt(v[2]),fmt(v[3]),fmt(v[4]*1000),method==="V5-ENTRY"?"—":v[5]+" / "+v[6]])
    }).join("");
    put("mlink",LIVE?"点方案名即可带着原始路径、初态和所选方案进入编辑器。":"启动手绘仿真后打开本页，即可将所选方案复制到编辑器。")
 }
 function route(){
    const old=$("mstart").value;
    $("mstart").replaceChildren();
    const list=Object.keys(data.starts[$("mroute").value]);
    for(const seed of list)add("mstart",seed,seed);
    if(list.includes(old))$("mstart").value=old;
    detail()
 }
 for(const key of Object.keys(data.starts).sort())add("mroute",key,key);
 $("mcase").onchange=group;$("mroute").onchange=route;$("mstart").onchange=detail;
 group();route()
})();
(()=> {
 const page=D.wheels;
 if(!page)return;
 $("steering").hidden=false;
 const row=cells=>"<tr>"+cells.map(s=>"<td>"+s+"</td>").join("")+"</tr>";
 for(const [i,item] of page.arms.entries())add("scase",i,item.label);
 const current=()=>page.arms[+$("scase").value];
 function detail(){
   const g=current(),v=g.starts[$("sroute").value][$("sstart").value];
   $("sruns").innerHTML=v.slice(1).map((x,k)=>{
     const title=g.groups[k].method;
     const name=LIVE?'<a href="../?draw='+encodeURIComponent(x[0])+'">'+title+' ↗</a>':title;
     return row([name,why(x[1]),x[5]?"是":"否",fmt(x[3]),fmt(x[4]),fmt(x[2])])
   }).join("");
   put("slink",(v[0]?"对照方案在原画上安排了 "+v[0]+" 次额外转身。":"这一对沿用相同计划与物理轨迹。")+
       (LIVE?"点方案名复制同一任务和初态。":"启动手绘仿真服务后可复制到编辑器。"))
 }
 function route(){
   const a=current().starts[$("sroute").value],old=$("sstart").value;
   $("sstart").replaceChildren();
   for(const [key,v] of Object.entries(a))add("sstart",key,key+" · "+why(v[1][1])+" → "+why(v[2][1]));
   if(a[old])$("sstart").value=old;
   detail()
 }
 function choose(){
   const group=current(),d=group.groups,p=group.pair,old=$("sroute").value,primary=group.stage==="fresh_wheel";
   const criteria=page.gate.find(r=>r.profile===group.profile);
   put("sintro",(primary?"本轮新增 30 条未见路线，各 5 组配对初态。":"历史路线回归，单列于新任务之外。")+
      "本组 "+d[1].modified+" 对改变了规划，其余 "+d[1].identical+" 对沿用逐项核验的同一条轨迹。表中转身为新增次数合计，时长为该方案通过任务的均值。");
   $("srows").innerHTML=d.map((r,i)=>row([r.method,r.passed+" / "+r.n,i?r.extra_turns:0,r.collisions,r.unreleased,
         fmt(r.idle_s),fmt(r.xy_still_s-r.idle_s),fmt(r.xy_still_s),fmt(r.passed_s)])).join("");
   const flag=primary?(criteria.eligible?"本工况通过预设升级条件。":"本工况未通过升级条件，仍保留为对照。"):"";
   put("stext","成功率变化 "+sign(p.delta,1)+" 个百分点，95% 配对区间 ["+sign(p.lower,1)+", "+sign(p.upper,1)+"]。新增通过 "+p.a_only+"，损失 "+p.b_only+"，共同通过 "+p.both+" / "+p.pairs+"。"+flag);
   motionRows("squality",group.quality,true);
   $("sroute").replaceChildren();
   for(const label of Object.keys(group.starts).sort())add("sroute",label,label);
   if(group.starts[old])$("sroute").value=old;
   else if(group.starts.P10_1213209)$("sroute").value="P10_1213209";
   route()
 }
 put("sdiag","上一组复合巡检的 150 对基准试次中，"+page.diagnosis.map(x=>x.method+" 平均近停 "+fmt(x.idle_s)+
    " 秒，其中 "+fmt(x.swing_120_s_pct,1)+"% 落在舵轮大幅回转的近停段里").join("。")+"。包括未完成的试次。");
 $("scase").onchange=choose;$("sroute").onchange=route;$("sstart").onchange=detail;choose()
})();
