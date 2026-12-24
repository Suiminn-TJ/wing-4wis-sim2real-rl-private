"use strict";
// The base V5 scripts are served read-only. Add controls only to this loopback instance.
(()=>{
 const names={"V5-OMNI":"原版 · V5 全向","YAW-F":"F · 轮速校正 + 反馈平滑","YAW-C":"C · 轮速航向校正",
   "YAW-Fwarm":"F · 先在独立直道标定","YAW-S":"S · 按定位时间戳对齐轮速","YAW-A":"A · 法向积分","YAW-B":"B · 速度扰动观测",
   "YAW-Cdir":"只校正平移方向","YAW-Ccmd":"用指令估计航向","YAW-smooth":"只平滑跟踪反馈"};
 Object.keys(methods).forEach(k=>delete methods[k]);Object.assign(methods,names);
 const stat=document.createElement("div");
 stat.id="estimator";stat.style.cssText="padding:10px 12px;background:#eef5fb;color:#17466c;font-size:12px;line-height:1.8;margin-top:10px;border-radius:7px;white-space:pre-line";
 $("status").after(stat);
 for(const a of [...$("profile").options])if(["D3","scan_short","scan_absent","scan_blind"].includes(a.value))a.remove();
 const modes={yaw_deg_3:"航向估计偏差 3°",yaw_deg_5:"航向估计偏差 5°",yaw_deg_1p5:"航向估计偏差 1.5°",yaw_deg_0p5:"航向估计偏差 0.5°",yaw3_pose40:"3° + 定位延迟 40 ms",yaw3_pose80:"3° + 定位延迟 80 ms",yaw3_pose140:"3° + 定位延迟 140 ms"};
 for(const [k,val] of Object.entries(modes))if(![...$("profile").options].some(o=>o.value===k))options($("profile"),k,val);
 const reasons={accepted:"有效位移拟合",timing:"时间不同步",baseline:"积累位移",low_translation:"低速冻结",high_rotation:"旋转冻结",direction_change:"方向变化",inconsistent:"残差过大",out_of_range:"超出拟合范围",invalid:"输入无效",waiting:"等待首帧"};
 function settings(){
   const id=$("method").value,profile=$("profile").value;
   if(id==="YAW-Fwarm")return "先独立运行 2.4 m 标定直线，再带着估计值执行。沿用同一仿真种子，任务时间不含标定。只适用于偏差稳定的会话。";
   if(id==="YAW-S"&&/^(link_ms|jitter_ms|combo_)/.test(profile))return "S 需要同步轮速与陀螺仪。请选择有独立时间戳的定位延迟条件。";
   const first=raw?.heading_constraints?.some(a=>a.segment===0&&a.start_m<.45);
   if(first&&["YAW-F","YAW-S","YAW-C"].includes(id))return "起步即有姿态要求。在线估计至少需要 0.45 m 有效位移，入区前可能来不及收敛。可比较独立预标定。";
   if(id==="YAW-S")return "按独立定位时间戳回查轮速。同步采集是前提，观测过期仍触发原保护。";
   return "原有几何与验收条件不变。建议用航向偏差 3° 比较原版、C、F。补偿需要可靠的独立定位位移。";
 }
 const setInfo=()=>{
  const locked=$("profile").value==="sealed";
  if(locked)$("run").disabled=true;
  if(replay?.study){
   $("goReplay").hidden=false;
   const main=replay.sealed?.stage==="replication";
   $("goReplay").href="/yaw_lab/analysis.html?"+(main?"trial=":"record=")+encodeURIComponent(replay.study)+(main?"":"#library")
  }
  if(!replay?.alignment){
   stat.textContent=locked?"正在查看封存工况。请选择可执行的仿真条件再运行。":settings();
   return
  }
  const f=frame(),m=replay.alignment;
  if(!f||!m.values[f.k])return;
  const [raw,est,used,reason,support]=m.values[f.k];
  const obs=m.observer;
  const isEstimate=["C","F","Fwarm","Cdir","Ccmd","S"].includes(obs.variant);
  stat.textContent="定位输入误差（仿真真值对照）  "+dec(raw,2)+"°\n"+
   (isEstimate?"估计偏差  "+dec(est,2)+"°    ·    "+(reasons[obs.status[reason]]||"")+"\n拟合位移  "+dec(support,2)+" m\n":"")+
   "公共航向剩余误差  "+dec(used,2)+"°"+
   (obs.variant==="Cdir"?"\n本组仅修正平移指令":"")+
   (obs.variant==="Fwarm"?"\n独立标定初值  "+dec(obs.prior_deg,2)+"°":"")+
   (isEstimate&&obs.accepted===0?"\n没有时间对齐的合格窗口，未更新偏差。":"");
  if(locked)stat.textContent+="\n封存工况 "+replay.sealed?.profile+"，重新运行请另选仿真条件。";
  if(replay.diagnosis)stat.textContent+="\n"+replay.diagnosis;
  if(replay.calSeconds)stat.textContent+="\n独立标定耗时 "+dec(replay.calSeconds,2)+" s（另计）";
 };
 addEventListener("DOMContentLoaded",async()=>{
  const previousPaint=paint;
  paint=function(){previousPaint();setInfo()};
  const params=new URLSearchParams(location.search);
  const origin=ver;
  $("method").addEventListener("change",setInfo);
  $("profile").addEventListener("change",setInfo);
  const selectLab=()=>{$("method").value="YAW-F";$("profile").value="yaw_deg_3";$("method").onchange()};
  $("scenario").addEventListener("change",selectLab);
  $("reset").addEventListener("click",selectLab);
  const trial=params.get("trial");
  if(trial){
   try{
    const data=await api("trial/"+encodeURIComponent(trial));if(ver!==origin)return;
    const k=data.replay.scene;
    if(!Object.hasOwn(CAT,k)){
     CAT[k]={raw:data.task,plan:data.plan,label:"新测试路线"};options($("scenario"),k,k+" · 新测试路线")
    }
    switchCase(k);plan=data.plan;replay=data.replay;replay.study=trial;
    $("seed").value=replay.seed;
    if(![...$("method").options].some(o=>o.value===replay.method))options($("method"),replay.method,replay.method);
    $("method").value=replay.method;
    if([...$("profile").options].some(o=>o.value===replay.profile))$("profile").value=replay.profile;
    else {
     options($("profile"),"sealed","封存 · "+replay.profile+"（只读）");
     $("profile").value="sealed";
     $("profile").selectedOptions[0].disabled=true;
     notify("这条封存试次含独立扰动，重新运行请另选条件。")
    }
    const s=params.get("at");
    render();seek(s!=null&&isFinite(+s)?+s/replay.metrics.elapsed_s:.44)
   }catch(e){notify(e.message)}
  }else if(!params.has("tag")&&!params.has("local")){
   $("method").value="YAW-F";$("profile").value="yaw_deg_3";$("method").onchange()
  }
  setInfo()
 })
})();
