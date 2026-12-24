/* Independent static sensitivity view. It never edits the input, plan or verdict. */
const Reserve=(()=>{
 const Rmm=1000*Math.hypot(.25,.20),gap=69;
 function limits(p,yaw){
  if(!p||!Number.isFinite(yaw)||yaw<0||yaw>180)return null;
  const i=p.gaps.indexOf(Math.min(...p.gaps)),loss=2*Rmm*Math.sin(yaw*Math.PI/360);
  return {minimum:p.gaps[i]*1000,allow:p.gaps[i]*1000-gap-loss,loss,
          edge:p.segments[i],at:p.worst[i],wallOnly:p.layer==="walls_only"}
 }
 // Extra yaw uncertainty if the projected position lies earlier/later on a graded arrow.
 // This bound is local to the same ordered segment and does not prove interval coverage.
 function taskBudget(p,mm,body,install){
  let least=null;
  for(const a of p.arrows){
   const calibration=a.axis==="device"?install:0;
   const shift=Math.abs(a.yaw1-a.yaw0)*180/Math.PI*Math.min(1,.001*mm/(a.end-a.start));
   const left=a.tol-body-calibration-shift;
   if(!least||left<least.left)least={a,calibration,shift,left}
  }
  return {gate:50-mm,turn:p.lengths.includes(0)?50-2*mm:null,least}
 }
 let markers=[];
 function update(){
  const section=$("sensitivity");section.hidden=!plan;
  markers=[];if(!plan)return;
  const yaw=$("angleBound").valueAsNumber,pos=$("positionBound").valueAsNumber;
  const q=limits(plan,yaw);
  const device=plan.arrows.some(a=>a.axis==="device");
  $("mountRow").hidden=!device;
  const mount=device?$("mountBound").valueAsNumber:0;
  txt("taskBudget","");section.classList.remove("risk");
  if(!q||!Number.isFinite(pos)||pos<0||pos>500||!Number.isFinite(mount)||mount<0||mount>180){
   txt("boundCaption","参考净空与误差余量");
   txt("boundOutput","请输入 0～500 mm、0～180° 范围内的误差上界。");return
  }
  const value=q.allow-pos;
  const sign=v=>(v>0?"+":"")+dec(v,2);
  txt("boundCaption","预测净空余量 "+sign(value)+" mm");
  const b=taskBudget(plan,pos,yaw,mount),z=b.least;
  const over=b.gate<0||b.turn<0||(z&&z.left<0);
  section.classList.toggle("risk",!!(value<0||over));
  if(over)txt("boundCaption",$("boundCaption").textContent+" · 任务余量不足");
  let brief="必经点余量 "+sign(b.gate)+" mm。";
  if(b.turn!=null)brief+="旋转中心相对起始点的漂移余量 "+sign(b.turn)+" mm（两次位置误差相加）。";
  if(z){
   brief+="第 "+(z.a.segment+1)+" 段 "+dec(z.a.start,2)+"～"+dec(z.a.end,2)+" m 的"+(z.a.axis==="device"?"设备":"车头")+"朝向余量最小，为 "+sign(z.left)+"°。";
   if(z.calibration>0)brief+="含安装不确定度 "+dec(z.calibration,2)+"°。";
   if(z.shift>1e-6)brief+="沿段位置误差可额外占用 "+dec(z.shift,2)+"°。";
   if(z.left<0)brief+="请复核朝向误差和安装标定。";
  }
  txt("taskBudget",brief);
  let note="最紧处在第 "+(q.edge+1)+" 段 "+dec(q.at,3)+" m。参考下界 "+dec(q.minimum,2)+" mm，朝向偏差最多占用 "+dec(q.loss,2)+" mm。";
  note+=q.allow>=0?"按 69 mm 预测裕量，几何上可预留 "+dec(q.allow,2)+" mm 的车心误差。":"即使车心准确，也无法证明满足 69 mm 预测裕量。";
  if(value<0)note+="当前假设下余量不足，建议复核标记处。";
  if(q.wallOnly)note+="扫描工况仅含先验墙体。";
  txt("boundOutput",note);
  if(section.open){
   const points=new Set();
   plan.gaps.forEach((v,i)=>{
    if(i!==plan.gaps.indexOf(Math.min(...plan.gaps))&&v*1000>=gap+q.loss+pos)return;
    const xy=at(plan.segments[i],plan.worst[i]);
    const key=xy.map(v=>v.toFixed(3)).join(",");
    if(!points.has(key)){markers.push({xy,pass:1000*v>=gap+q.loss+pos});points.add(key)}
   })
  }
 }
 function overlay(c){
  if(!plan||!$("sensitivity").open)return;
  for(const m of markers){
   const p=project(m.xy),color=m.pass?"#168375":"#bd3b1d";
   disc(c,p,21,m.pass?"#23bd9320":"#e954222f",color,2);
   if(!m.pass)text(c,p[0],p[1]-29,"余量不足",color,12)
  }
 }
 function setup(){
  const refresh=()=>{update();paint()};
  for(let id of ["angleBound","positionBound","mountBound"])$(id).oninput=refresh;
  $("sensitivity").ontoggle=refresh;
 }
 return {limits,taskBudget,update,overlay,setup};
})();
