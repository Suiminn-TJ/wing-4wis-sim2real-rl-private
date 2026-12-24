"use strict";
(()=>{
 const released=document.documentElement.dataset.omni==="1";
 const names={"WALL-X17J":"X17J · 同机雷达 · 联合转身 1.7 m","WALL-Z17J":"Z17J · 独立设备 · 联合转身 1.7 m","WALL-X34J":"X34J · 同机雷达 · 联合转身 3.4 m","WALL-X17L":"X17L · 仅调整自由段规划","WALL-X17H":"X17H · 仅调整停转控制","WALL-X20W":"X20W · 舵轮回转对照 2.0 m","WALL-X24W":"X24W · 舵轮回转对照 2.4 m","WALL-X34W":"X34W · 舵轮回转对照 3.4 m","WALL-X17F":"X17F · 进点定向，平滑定位修正","WALL-X17G":"X17G · 整点转向，平滑定位修正","WALL-X17B":"X17B · 行驶时分担转角，平滑定位修正","WALL-Z17F":"Z17F · 独立设备，平滑定位修正","V5-WHEEL":"全向 · 考虑舵轮大角度回转","WALL-X17W":"X17W · 舵轮回转对照 1.7 m","ENTRY-OPT":"规则选模 · 原速度上限","ENTRY-EQUAL":"规则选模 · 等速","ENTRY-RL-41001":"冻结 PPO 41001","ENTRY-RL-41002":"冻结 PPO 41002","ENTRY-RL-41003":"冻结 PPO 41003","WALL-X20A":"X20A · 进拐点前稳住朝向 2.0 m","WALL-X24A":"X24A · 进拐点前稳住朝向 2.4 m","V5-ENTRY":"全向 · 进拐点前稳住朝向","WALL-X17A":"X17A · 进拐点前稳住朝向 1.7 m","WALL-X34A":"X34A · 进拐点前稳住朝向 3.4 m","V5-OMNI+":"增强全向 · 拐点规划","WALL-X17M":"X17M · 同机 1.7 m 联合转向","WALL-X34M":"X34M · 同机 3.4 m 联合转向","WALL-Z17M":"Z17M · 独立 1.7 m 联合转向","WALL-Z34M":"Z34M · 独立 3.4 m 联合转向","WALL-X17C":"X17C · 同机标定、邻束与拐点转向","WALL-Z17C":"Z17C · 独立标定、邻束与拐点转向","WALL-X17P":"X17P · 同机共用标定与邻束取样","WALL-Z17P":"Z17P · 定位独立标定与邻束取样","WALL-X34":"X34 · 共用标定 3.4 m 假设","WALL-Z34":"Z34 · 独立标定 3.4 m 假设","WALL-X17":"X17 · 同一台雷达 · 共用标定","WALL-V17":"V17 · 提前规划与停滞保护 1.7 m","WALL-V34":"V34 · 量程对照 3.4 m","WALL-L34":"L34 · 平顺性对照 3.4 m","WALL-Z17":"Z17 · 独立标定 1.7 m","WALL-I17":"I17 · 方向核对 4 s","WALL-D17":"D17 · 按位移核对方向","WALL-K17":"K17 · 提前规划与逐束校正 1.7 m","WALL-K34":"K34 · 提前规划与逐束校正 3.4 m 假设","WALL-R":"R · 逐束运动校正 1.7 m","WALL-R24":"R24 · 逐束校正 2.4 m 假设","WALL-R34":"R34 · 逐束校正 3.4 m 假设","WALL-U":"U · 逐束扫描未校正","WALL-G":"G · 同时采集参考","WALL-K":"K · 提前规划自由段朝向","WALL-JC":"JC · 独立安装角标定","WALL-J":"J · 先验证整段回波再融合","WALL-H":"H · 墙面、轮速与局部连续扫描","YAW-S":"S · 轮速与定位时间对齐","V5-OMNI":"原版全向",
              "WALL-W":"W · 仅信任已知墙面","WALL-Y":"Y · 只校正朝向","YAW-F":"F · 初版轮速校正"};
 const sameOffset={same_m3:-3,same_p3:3,same_zero:0};
 const modes={D2:"D2 · 精确位姿",same_p3:"同一台雷达 · 安装偏差 +3°",same_m3:"同一台雷达 · 安装偏差 −3°",same_zero:"同一台雷达 · 标称安装",rolling_mount:"逐束扫描 · 测距安装角漏标 3°",joint_drive:"逐束扫描 · 多因素联合扰动",bearing_3:"航向偏差 ±3°",rotated_map:"位置与航向同转 ±3°",jump:"9 秒时从 ±3° 跳至 ∓3°",nominal:"无额外定位偏差",
  bearing_5:"航向偏差 ±5°",d3:"D3 先验仅含墙面 · ±3°",late_fix:"定位延迟 80 ms",age_220:"定位年龄峰值 220 ms",decay:"偏差逐渐消退",
  rolling:"逐束扫描 · 100 ms",sweep_reverse:"逐束扫描 · 反向扫描",sweep_map:"逐束扫描 · 坐标系同转",sweep_120:"逐束扫描 · 120 ms",sweep_140:"逐束扫描 · 140 ms",
  low_mu:"地面摩擦系数 0.3",perfect_scan:"测距无额外噪声",range_5mm:"测距噪声 5 mm",drop_25:"随机缺测 25%",blind_140:"前部 140° 遮挡",
  scan_80:"扫描延迟 80 ms",blackout:"4 秒后空帧持续到达",no_echo:"从启动起无回波",known_mount:"安装角 25° · 外参已知",unknown_mount:"扫描外参漏标 3°",
  two_lags:"定位 80 ms + 扫描 60 ms",position_30:"位置偏差 30 mm",wheel_2:"轮速噪声 2 rpm",joint:"多因素联合扰动"};
 const stress={};
 for(const [prefix,label] of [["check_","组合扰动"],["crawl_","慢速 0.10 m/s"]]){
  for(const [id,deg] of [["zero",0],["m1",-1],["p1",1],["m3",-3],["p3",3]]){
   stress[prefix+id]=deg;
   modes[prefix+id]=label+" · 安装偏差 "+(deg>0?"+":"")+deg+"°"
  }
 }
 const s={valid:"地图墙面",waiting:"等待",overlap:"相邻帧核对",missing:"回波不足",ambiguous:"方向证据分散",short:"短线段",
  no_wall:"无已知墙面",wrong_axis:"轴向矛盾",timing:"数据时序错误",invalid:"无效数据",innovation:"突变过大",insufficient:"证据不足"};
 if(CAT.P1?.raw&&!CAT.DeviceRight){
  const right=structuredClone(CAT.P1.raw);
  Object.assign(right,{id:"DeviceRight",family:"P1",device_yaw_deg:25,label:"向右看 · 设备轴与车头相差 25°"});
  right.heading_constraints[0].axis="device";
  CAT.DeviceRight={raw:right,label:right.label}
 }
 Object.keys(methods).forEach(k=>delete methods[k]);Object.assign(methods,released?{"WALL-OMNI":"V5-OMNI · 冻结版"}:names);
 Object.assign(reason,{station_stall:"路线进度停滞",device_axis:"真实设备方向超差",direction_conflict:"方向不一致",no_progress:"进展停滞",time_reserve:"时间保护",blocked_start:"起点受保护拦截",wall_lost:"墙面观测失效",pose_conflict:"定位持续冲突",wall_disagree:"地图与墙面不一致",
        invalid_pose:"定位无效",clock_error:"时间错误"});
 const box=document.createElement("div");box.id="wallEstimate";
 box.style.cssText="margin:10px 0;background:#eaf5f2;color:#144a44;line-height:1.72;padding:10px 12px;border-radius:7px;font-size:12px;white-space:pre-line";
 $("status").after(box);
 $("profile").replaceChildren();
 const frozenProfiles=["same_zero","same_m3","same_p3","check_zero","check_m3","check_p3"];
 for(const [k,v] of Object.entries(modes))if(!released||frozenProfiles.includes(k))options($("profile"),k,v);
 const previousPersonal=restorePersonal;
 restorePersonal=function(data){
  previousPersonal(data);
  const rev="personal-"+data.id;
  if(!Object.hasOwn(CAT,rev)){
   CAT[rev]={raw:clone(raw),plan:data.plan,label:"个人回放"};
   options($("scenario"),rev,(String(raw.id||"自绘").slice(0,24))+" · "+data.id.slice(9,15)+" 回放")
  }
  $("scenario").value=rev;
  txt("sceneCode",(String(raw.id||"自绘路径").slice(0,24))+"  /  个人仿真")
 };
 // The base editor starts its connection in setup(), before DOMContentLoaded.
 // Wait for that same request when scheduling the first calibrated preview.
 const connectBase=connect;
 let connected;
 connect=function(){connected=connectBase();return connected};
 const helpBase=showHelp;
 showHelp=function(offline=false){
   helpBase(offline);
   if(released)return;
   for(const line of $("content").querySelectorAll("p")){
    if(line.textContent.includes("启动仿真.cmd"))line.textContent=line.textContent.replace("启动仿真.cmd","启动墙面校正仿真.cmd")
   }
 };
 const stockApi=api;
 api=async function(route,obj){
  if(route==="plan"&&$("profile").value!=="sealed")return stockApi("wall-plan",{...obj,profile:$("profile").value,method:$("method").value,seed:Number($("seed").value)});
  return stockApi(route,obj)
 };
 const shortcuts=released?frozenProfiles.map((x,i)=>["omni"+i,"V5-OMNI · "+(i<3?"同机":"独立设备")+" "+["标称","−3°","+3°"][i%3],"WALL-OMNI",x]):[
  ["arrival","精确定位 · 进点前定向","V5-ENTRY","D2"],
  ["axle","精确定位 · 舵轮回转对照","V5-WHEEL","D2"],
  ["sharedAxle","同机雷达 · 舵轮回转对照","WALL-X17W","same_m3"],
  ["drawing","精确定位 · 联合转向","V5-OMNI+","D2"],
  ["original","精确定位 · 原版全向","V5-OMNI","D2"],
  ["body","组合误差 · 独立设备","WALL-Z17M","check_m3"],
  ["flowBody","组合误差 · 自动转身","WALL-Z17J","check_m3"],
  ["sharedFlow","同机雷达 · 联合转身","WALL-X17J","same_m3"],
  ["sharedFlowWide","同机转身 · 3.4 m 假设","WALL-X34J","same_m3"],
  ["sharedFiltered","同机雷达 · 平滑修正试验","WALL-X17F","same_m3"],
  ["sharedEntry","同机雷达 · 进点前定向","WALL-X17A","same_m3"],
  ["sharedEntryWide","同机进点 · 3.4 m 假设","WALL-X34A","same_m3"],
  ["shared","同机雷达 · 联合转向","WALL-X17M","same_m3"],
  ["bodyWide","3.4 m 假设 · 独立设备","WALL-Z34M","check_m3"],
  ["sharedWide","3.4 m 假设 · 同机雷达","WALL-X34M","same_m3"]
 ];
 function syncQuick(){
  const choose=$("quickMode");if(!choose)return;
  const found=shortcuts.find(x=>x[2]===$("method").value&&x[3]===$("profile").value);
  const id=found?.[0]||"manual";if(choose.value!==id)choose.value=id;
  choose.disabled=!!loading;
  if(!found||$("profile").value==="sealed")$("advancedWall").open=true;
  const hint=released?(found?(found[3].startsWith("same_")?"设备箭头与定位共用雷达标定，请填标称安装角 +25°。只标车头时仅校正定位。":"测距单独标定。设备箭头按你填写的安装角换算。"):"正在查看历史记录。选择工况后用 V5-OMNI 运行。"):!found?"按下方控制方案与工况运行。":id==="arrival"?"画线后按需加朝向。自由段允许提前转向，在可行的原拐点停转前先稳住车头。":
   id==="axle"?"对照方案。保留全部箭头，按预计舵轮回转代价选择边走边转，或在起点和原拐点转身。":
   id==="sharedAxle"?"同机对照。请标注设备和 +25° 安装角。允许在起点和原拐点转身。有效测距 1.7 m，安装偏差 −3°。":
   id==="drawing"?"保留联合转向，对比进拐点前仍在调整车头的情况。":
   id==="original"?"相同原画的 V5-OMNI 基线。":
   (id.startsWith("shared")?"同一台雷达测距并执行箭头。请标注设备，安装角填 +25°。":"车头或单独安装的设备可直接标注。测距雷达独立标定。")+
   (id.endsWith("Wide")?"假定 3.4 m 有效测距，":"假定 1.7 m 有效测距，")+"测距安装偏差 −3°。";
  if($("quickHelp").textContent!==hint)txt("quickHelp",hint)
 }
 function quickSetup(simple){
  const a=$("method").parentElement,b=$("profile").parentElement;
  const label=document.createElement("label"),choose=document.createElement("select");
  choose.id="quickMode";label.textContent=released?"冻结配置 · 仿真安装工况":"试验设置";label.append(choose);
  for(const [key,title] of shortcuts)options(choose,key,title);
  if(!released)options(choose,"manual","自选控制方案与工况");
  const cfg=document.createElement("details"),head=document.createElement("summary"),hint=document.createElement("div");
  hint.id="quickHelp";hint.className="subtle";hint.style.cssText="margin:6px 0 8px;line-height:1.65;color:#436073";
  head.textContent="控制方案与工况";head.style.cssText="cursor:pointer;font-weight:600;font-size:12px;color:#146d62;padding:5px 0";
  cfg.id="advancedWall";cfg.hidden=released;cfg.open=!simple;cfg.append(head);
  a.before(label,hint,cfg);cfg.append(a,b);
  choose.onchange=()=>{
    const x=shortcuts.find(y=>y[0]===choose.value);
    if(!x){cfg.open=true;$("method").focus();return}
    $("method").value=x[2];$("profile").value=x[3];
    $("method").dispatchEvent(new Event("change",{bubbles:true}));
    if(simple)cfg.open=false;
    syncQuick()
  }
 }
 function update(){
  syncQuick();
  let selected=$("method").value,c=$("profile").value;
  if(selected==="WALL-OMNI"){
    if(!raw?.heading_constraints?.some(x=>x?.axis==="device"))c=c.replace("same_","check_");
    selected=Object.hasOwn(sameOffset,c)?"WALL-X17F":"WALL-Z17F";
  }
  const a=selected.replace(/^WALL-([ZX])(?:20[AW]|24[AW]|34[MAWJ]?|17[PCMAWFGBHLJ])$/,(_,method)=>"WALL-"+method+"17");
  const locked=c==="sealed";
  // The drawing retains its submitted mounting value. This line describes the active conversion.
  if(!dirty&&$("axis").value==="device"&&$("angle").value.trim()&&$("offset").value.trim()){
    const calibrated=plan?.plannedDevice,offset=calibrated??Number($("offset").value);
    const world=($("basis").value==="relative_to_path"&&L()?base(P(sel),P(sel+1))/D:0)+Number($("angle").value);
    const label="入口地图角 · 设备 "+dec(norm(world*D)/D,1)+"°，车头 "+dec(norm((world-offset)*D)/D,1)+"°。"+
     (calibrated==null?"安装角对本任务全部设备标注生效。":"原图 "+dec(+$("offset").value,1)+"°，本次换算 "+dec(offset,3)+"°。");
    const caption=a==="WALL-X17"&&calibrated==null&&Object.hasOwn(sameOffset,c)?
      "入口地图角 · 设备 "+dec(norm(world*D)/D,1)+"°。检查包络后按独立标定值显示车头目标。":label;
    if($("angleMap").textContent!==caption)txt("angleMap",caption)
  }
  const direct=a==="V5-OMNI+"||a==="V5-ENTRY"||a==="V5-WHEEL"||a.startsWith("ENTRY-"),badPose=direct&&c!=="D2"||c==="D2"&&a!=="V5-OMNI"&&!direct;
  const mismatch=c==="d3"&&(/^YAW-/.test(a)||a==="WALL-K");
  const veto=a==="WALL-I17"||a==="WALL-D17",combined=Object.hasOwn(stress,c);
  const same=Object.hasOwn(sameOffset,c),isShared=a==="WALL-X17";
  const onlyShared=(same&&!["WALL-V17","WALL-Z17","WALL-X17"].includes(a))||(isShared&&!same);
  const needsDevice=same&&(!raw?.heading_constraints?.some(h=>h.axis==="device")||raw.device_yaw_deg!==25);
  const fitted=a==="WALL-Z17"&&["check_p3","check_m3","check_zero"].includes(c);
  const guardMismatch=(combined&&a!=="WALL-V17"&&!veto&&!fitted)||(veto&&["sweep_120","sweep_140"].includes(c));
  const mountMismatch=(a==="WALL-JC"&&c!=="unknown_mount")||
   (a==="WALL-Z17"&&c!=="rolling_mount"&&!fitted&&!same)||(c==="rolling_mount"&&!veto&&!["WALL-Z17","WALL-V17"].includes(a));
  const sweep=/^WALL-(?:G|U|[ZXID]17|R(?:24|34)?|[KV](?:17|34)|L34)$/.test(a),delivery=same||combined||c==="rolling_mount"||c==="joint_drive"||c==="rolling"||c.startsWith("sweep_");
  const conflict=sweep!==delivery;
  if(locked||badPose||mismatch||mountMismatch||guardMismatch||conflict||onlyShared||needsDevice)$("run").disabled=true;
  if(locked)$("check").disabled=true;
  $("run").title=locked?"选择仿真条件后可运行":badPose?"精确位姿需与增强全向或原版全向搭配":onlyShared?"请配对同机工况和 V17、Z17、X17 或对应的邻束方案":needsDevice?"请设置设备箭头和标称 +25° 安装角":conflict?"请同时指定扫描方法和逐束试验条件":mismatch?"当前方案不支持 D3":guardMismatch?"此组合需要同步的方向检查工况":mountMismatch?"选择逐束安装角漏标，或组合安装误差 0°、±3°":"使用本机 MuJoCo 运行";
  if(!locked&&token&&!loading&&points().length>=2)$("check").disabled=false;
  if(replay?.study){
   const kind=replay.sealed?.motion;
   const dest=kind==="delay"?"/wall_lab/index.html#latency":kind?"/?draw="+encodeURIComponent(replay.study):"/wall_lab/index.html?record="+encodeURIComponent(replay.study);
   $("goReplay").hidden=false;
   if($("goReplay").getAttribute("href")!==dest){
    $("goReplay").href=dest;
    $("goReplay").textContent=kind==="delay"?"查看延迟对照 ↗":kind?"复制原画与工况 ↗":"对比本次记录 ↗";
   }
  }
  const f=frame(),m=replay?.alignment;
  if(f&&m?.values?.[f.k]){
   const [b,e,u,v]=m.values[f.k];
   const msg=["仿真真值对照　输入 → 控制器所用","航向　"+dec(b,2)+"° → "+dec(e,2)+"°","位置　"+dec(u,1)+" → "+dec(v,1)+" mm"];
   if(m.wall){
    const [code,n,q,r,rot,st]=m.wall[f.k];
    const a=m.signals[code];
    msg.push((s[a]||a)+"　"+(a==="overlap"?r+" 束重合":q+" 条匹配弦"));
    if(st>=0)msg.push("最近扫描采集于 "+dec(st,2)+" s　坐标偏差估计 "+dec(rot,2)+"°");
   }
   if(replay.sweep)msg.push(replay.sweep);
   if(replay.phaseTimes?.length)msg.push("首次使用邻束更新　"+dec(replay.phaseTimes[0],2)+" s");
   if(replay.calibration)msg.push("独立标定 "+dec(replay.calibration.angle,3)+"°　额外 "+dec(replay.calibration.time,2)+" s");
   if(replay.anticipation)msg.push(replay.anticipation.length?"调整了 "+replay.anticipation.length+" 个自由区。保留全部原线、强制朝向和过点条件。":"自由区保持原规划。");
   if(replay.diagnosis)msg.push(replay.diagnosis);
   if(plan?.stress)msg.push(plan.stress.message);
   if(plan?.visibility){if(plan.visibility.alerts.length)msg.unshift(plan.visibility.message);else msg.push(plan.visibility.message)}
   if(locked)msg.push("当前为封存回放。选择仿真工况后可另行运行。");
   box.textContent=msg.join("\n");return
  }
  const hd=c==="nominal"||c==="D2p"?"无额外定位偏差":c==="bearing_5"?"±5°":"±3°";
  const helpLines=["本机 MuJoCo　"+hd+"（偏差方向随初态种子固定）"];
  if(locked)helpLines[0]="封存回放。请选择可执行工况。";
  else if(badPose)helpLines[0]="精确位姿请选增强全向或原版全向。用上方试验设置可以一起切换。";
  else if(c==="D2"){
    helpLines[0]="本机 MuJoCo　精确位姿。未注入定位偏差，不使用墙面匹配。";
    if(a.startsWith("ENTRY-"))helpLines.push("使用与全向进点方案相同的航向规划和保护，允许选择其他可执行模态。仅限精确定位。")
    if(direct)helpLines.push("保持原画和强制朝向。检查完整转动包络，允许在原有拐点停转。")
  }
  else if(onlyShared)helpLines.push("X17 仅适用于同一台雷达。请在工况列表顶部选同机试验，再选 V17、Z17 或 X17。");
  else if(needsDevice)helpLines.push("同机试验须设置至少一个设备朝向区间，并使用标称 +25° 安装座。可从“向右看”示例开始。");
  else if(conflict)helpLines.push("请同时选择逐束扫描方法和对应工况。");
  else if(mismatch)helpLines.push("D3 请选原版全向、J、H、W 或 Y。");
  else if(guardMismatch)helpLines.push(combined?"组合工况可选 V17、I17 或 D17。Z17 已有 0°、±3° 的独立直线记录，慢速组未做外参标定。":"方向检查限定每帧 100 ms 的扫描，不用插值刷新观测年龄。");
  else if(mountMismatch)helpLines.push(a==="WALL-JC"?"JC 需要同时采集工况“扫描外参漏标 3°”。":a==="WALL-Z17"?"Z17 需选择逐束安装角漏标或组合安装误差 0°、±3°。":"逐束测距安装角漏标工况请选 V17、Z17、I17 或 D17。");
  else if(a.startsWith("WALL-")){
   helpLines.push("假定先验正交墙面和初始朝向象限可信。"+(same?"同一台雷达承担测距和指定朝向。":"设备任务角与测距仪安装外参分开。"));
   if(sweep){
    helpLines.push("每圈 100 ms。观测年龄从第一束采集开始计算。");
    if(same){
     helpLines.push("标称 +25°，仿真安装 "+(25+sameOffset[c])+"°。"+(isShared?"定位与车头目标换算共用独立标定。":a==="WALL-Z17"?"仅定位使用标定，车头目标仍按标称角换算。":"定位与车头换算均使用标称角。"));
     if(plan?.plannedDevice!=null)helpLines.push("本次设备箭头按 "+dec(plan.plannedDevice,3)+"° 换算为车头目标。")
    }else if(c==="rolling_mount")helpLines.push("测距雷达实际 +28°，先验 +25°。"+(a==="WALL-Z17"?"使用另一条直线记录重新标定，不校准任务设备。":"未校准，可能导致姿态超差。"));
    else if(combined)helpLines.push("先验安装角 +25°，本次实际安装角 "+(25+stress[c])+"°。"+(c.startsWith("crawl_")?"平移请求上限 0.10 m/s，计时与验收不变。":""));
    else helpLines.push("测距雷达安装角为 +25°，外参已知。");
    if(fitted)helpLines.push("使用独立直线仿真记录拟合测距安装角。任务设备的朝向需另行标定。");
    if(veto)helpLines.push((a==="WALL-I17"?"使用连续 4 秒窗口。":"按位移积累，保留最多 15 秒连续记录。")+"方向持续不一致时只请求停机。缺少位移时无法判定。");
    if(/^WALL-[RKVLZXID]/.test(a))helpLines.push("按运动反馈将回波变换至第一束采集时的设备坐标系。");
   }
   if(/^WALL-[VLZXID]/.test(a))helpLines.push("若连续 15 s 无明显进展，申请停稳交权，任务记失败。");
   if(a==="WALL-L34")helpLines.push("仅平滑跟踪请求，急停与保护指令直接生效。");
   if(c==="joint_drive"||combined||same)helpLines.push("定位偏差、转向与驱动延迟、低摩擦、反馈噪声和 20% 缺测同时作用。");
   if(/(?:(?:17|20|24|34)[FGWBHLJ]|[MA])$/.test(selected))helpLines.push("按有序路径单独核对进度，过慢可能提前停稳。");
   if(/(?:17[PC]|(?:17|20|24|34)[MAWFGBHLJ])$/.test(selected))helpLines.push("缺测时，将候选线段整体移一束，仍需直接匹配地图墙面。静态预检沿用原抽样。");
   if(sweep&&/(20|24|34)[MAWJ]?$/.test(selected))helpLines.push("对照中额外接收远处回波，不代表实车一定能获取。");
   if(plan?.visibility){if(plan.visibility.alerts.length)helpLines.unshift("紫色“测”为测距薄弱位置。"+plan.visibility.message);else helpLines.push(plan.visibility.message)}
   if(plan?.stress)helpLines.push(plan.stress.message);
   if(c==="d3")helpLines.push("障碍物由与原版相同的 720 束扫描获取。");
   if(a==="WALL-Y")helpLines.push("只校航向，位置仍可能偏移。仅供对照。");
   if(a==="WALL-JC")helpLines.push("使用独立 2.4 m 直线的标定结果，再执行当前任务。");
   else if(c==="unknown_mount")helpLines.push("故意引入未标定的测距方向偏差，可能使实际姿态超差。");
   if(/^WALL-[KVLZXID]/.test(a))helpLines.push(plan?.advance?.length?"已重新分配 "+plan.advance.length+" 个自由区的车头变化。":"点击检查包络或运行仿真，核查是否需在自由段提前转向。");
  }else helpLines.push("此对照不使用额外墙面观测。扫描故障只影响使用该传感器的方法。");
  if((direct||/(?:17C|(?:17|20|24|34)[MAWFGBHLJ])$/.test(selected))&&!badPose&&!locked){
    if(/(17|34)[FGBHLJ]$/.test(selected))helpLines.push("只在控制指令中平滑定位修正，限幅 6 mm、0.75°。进度与保护仍用原始融合位姿。");
    if(/(17|34)[HJ]$/.test(selected))helpLines.push("仅自动停转采用受限转心修正和提前制动。保留手动旋转、姿态约束及到点检查。");
    if(selected==="V5-WHEEL"||/^WALL-[ZX](17|20|24|34)[WGBHLJ]$/.test(selected)){
     if(plan?.wheelPlan?.length)helpLines.unshift(...plan.wheelPlan.map(p=>
      p.flow?"第 "+(p.first+1)+"～"+(p.last+1)+" 个规划区间重新分配自由朝向。":
      (p.departure?"起点":"第 "+(p.vertex+1)+" 个路径点")+"原地转 "+dec(p.turn_deg,1)+"°。"+(p.original_deg!=null?"行驶中分担 "+dec(Math.abs(p.enter_deg)+Math.abs(p.leave_deg),1)+"°。":"用于减少舵轮大幅回转。")));
     else helpLines.push(plan?.wheelPlan?"未增加转身。沿用进点前定向方案。":"检查包络后显示舵轮回转规划。");
    }
    if(plan?.corners?.length)helpLines.unshift(...plan.corners.map(p=>"第 "+(p.vertex+1)+" 个路径点停转 "+dec(p.turn_deg,1)+"°，"+(p.gate_m?"在距拐点 "+dec(1000*p.gate_m,0)+" mm 以内保持进点朝向，合并同向转动。":p.from_deg?"合并两侧的同向转动。":"保持原标注。")));
    else if(plan&&!plan.wheelPlan?.length)helpLines.push("当前规划没有新增拐点停转。")
  }
  if(plan?.staticConflicts?.length&&!err&&!dirty&&!loading&&!replay){
    verdict("原线与保护净空冲突",plan.warning.worst.message,"bad");
    txt("reserveWarning","红色“限”标记精确过线的冲突处。可继续仿真复核，不会改动路径或放宽保护。");
    $("run").title="按原线运行，仅用于复查失效过程"
  }
  box.textContent=helpLines.join("\n")
 }
 addEventListener("DOMContentLoaded",async()=>{
  const plainMap=drawMap;
  drawMap=function(fr){
   plainMap(fr);
   if(!plan?.visibility&&!plan?.loss&&!plan?.staticConflicts?.length)return;
   const ctx=$("map").getContext("2d");
   ctx.save();
   for(const alert of plan.visibility?.alerts||[]){
    const at=project(alert.weak_xy);
    disc(ctx,at,13,"#ffffffb5","#6847a4",1.8);
    text(ctx,...at,"测","#53288c",12)
   }
   for(const warning of plan.visibility?.thin||[]){
    const at=project(warning.weak_xy);
    disc(ctx,at,11,"#fff4d8","#b06417",1.5);
    text(ctx,...at,"弱","#8c430c",11)
   }
   for(const point of plan.stress?.alerts||[]){
    const at=project(point.weak_xy);
    disc(ctx,at,11,"#fce9f4","#a03c71",1.6);
    text(ctx,...at,"缺","#913064",11)
   }
   for(const witness of plan.staticConflicts||[]){
    const at=project(witness.xy),ob=project(witness.boundary);
    ctx.save();ctx.strokeStyle="#b02c23";ctx.lineWidth=2;ctx.setLineDash([4,3]);
    ctx.beginPath();ctx.moveTo(...at);ctx.lineTo(...ob);ctx.stroke();ctx.restore();
    disc(ctx,ob,4,"#b02c23","#fff",1);
    disc(ctx,at,13,"#fff0ea","#b02c23",2);text(ctx,...at,"限","#ad281e",12)
   }
   if(plan.loss){
    const at=project(plan.loss.xy);
    disc(ctx,at,13,"#fff0e9","#b43a25",2);
    text(ctx,...at,"失","#942d19",12)
   }
   ctx.restore()
  };
  const select=$("method");
  const ordered=[["手绘任务",["V5-ENTRY","V5-WHEEL","V5-OMNI+","WALL-X17A","WALL-X17W","WALL-X20A","WALL-X24A","WALL-X34A","WALL-X17M","WALL-X34M","WALL-Z17M","WALL-Z34M"]],["组合扰动 · 联合转身",["WALL-X17J","WALL-Z17J","WALL-X34J","WALL-X17L","WALL-X17H"]],["舵轮回转 · 测距假设对照",["WALL-X20W","WALL-X24W","WALL-X34W"]],["组合扰动 · 定位修正试验",["WALL-X17F","WALL-X17G","WALL-X17B","WALL-Z17F"]],["精确定位 · 同一规划选模对照",["ENTRY-OPT","ENTRY-EQUAL","ENTRY-RL-41001","ENTRY-RL-41002","ENTRY-RL-41003"]],["执行与对照",["WALL-V17","WALL-V34","WALL-L34","WALL-Z17","WALL-X17","WALL-X17C","WALL-Z17C","WALL-Z17P","WALL-X17P","WALL-Z34","WALL-X34","WALL-I17","WALL-D17"]],["逐束扫描",["WALL-K17","WALL-K34","WALL-R","WALL-R24","WALL-R34","WALL-U","WALL-G"]],["同时扫描与早期方法",["WALL-K","WALL-J","WALL-JC","WALL-H","WALL-Y","WALL-W","YAW-S","YAW-F","V5-OMNI"]]];
  if(!released)for(const [name,values] of ordered){
    const group=document.createElement("optgroup");group.label=name;
    for(const key of values){const option=Array.from(select.options).find(v=>v.value===key);if(option)group.append(option)}
    select.append(group)
  }
  // The active leg already supplies an unwrapped reference. Choosing its closest
  // representative at a directed half turn can invert a 180° or erase a 360° spin.
  const old=paint;
  paint=function(){
    const data=replay?.series;
    if(data?.length&&(!smooth?.directed||smooth.data!==data)){
      const actual=[],reference=[];
      let a=replay.yawOrigin??((raw.start_yaw_deg??0)*D);
      for(const sample of data){
        a+=norm(sample[3]-a);
        actual.push(a);reference.push(sample[4]);
      }
      smooth={data,actual,reference,directed:true};
    }
    old();update();
  };
  const opt=new URLSearchParams(location.search),start=ver;
  const trial=opt.get("trial"),drawing=opt.get("draw");
  let copied;
  const directEntry=released||opt.get("studio")==="1";
  quickSetup(directEntry);
  const sharedExample=opt.get("setup")==="shared"&&opt.get("case")==="DeviceRight";
  let saved=released?["WALL-OMNI",sharedExample?"same_m3":"same_zero"]:directEntry?["V5-ENTRY","D2"]:sharedExample?["WALL-X17","same_m3"]:["WALL-V17","rolling"];
  function invalidatePreview(){
   if(!replay&&!loading&&$("profile").value!=="sealed"){
    plan=null;smooth=null;preview=null;clearTimeout(timer);
    if(points().length>=2&&token)timer=setTimeout(()=>{if(!replay&&!loading&&!dirty)check(true)},330);
   }
  }
  function restore(){
   if(copied&&$("scenario").value===copied.key)$("seed").value=copied.seed;
   [$("method").value,$("profile").value]=saved;
   $("method").onchange();
   if($("method").value.startsWith("WALL-")||$("method").value==="V5-OMNI+"||$("method").value==="V5-ENTRY"||$("method").value==="V5-WHEEL"||$("method").value.startsWith("ENTRY-")||$("profile").value==="d3")invalidatePreview();
  }
  for(const el of [$("method"),$("profile")])el.addEventListener("change",()=>{
   if($("profile").value!=="sealed")saved=[$("method").value,$("profile").value];
   invalidatePreview();updateStatus();update();paint()
  });
  $("seed").addEventListener("change",invalidatePreview);
  $("scenario").addEventListener("change",restore);
  $("reset").addEventListener("click",restore);
  if(trial){
   try{
    const data=await api("trial/"+encodeURIComponent(trial));
    if(ver!==start)return;
    const id=data.replay.scene;
    if(!Object.hasOwn(CAT,id)){CAT[id]={raw:data.task,plan:data.plan,label:"封存路径"};options($("scenario"),id,id+" · 封存路径")}
    switchCase(id);raw=structuredClone(data.task);shapeDefaults();plan=data.plan;replay=data.replay;replay.study=trial;
    $("method").value=replay.method;
    $("seed").value=replay.seed;
    options($("profile"),"sealed","封存 · "+replay.profile);
    $("profile").value="sealed";$("profile").selectedOptions[0].disabled=true;
    const t=opt.get("at");
    render();seek(t!=null&&isFinite(+t)?+t/replay.metrics.elapsed_s:.38)
   }catch(e){notify(e.message)}
  }else if(drawing&&!opt.has("local")&&!opt.has("tag")){
   try{
    const data=await api("drawing/"+encodeURIComponent(drawing));
    await connected;
    if(ver!==start||loading||dirty)return;
    const id="copy-"+data.task.id;
    CAT[id]={raw:data.task,label:data.task.label};
    options($("scenario"),id,data.task.id+" · 可编辑副本");
    copied={key:id,seed:data.seed};
    saved=released?["WALL-OMNI",frozenProfiles.includes(data.profile)?data.profile:"same_zero"]:[data.method,data.profile];
    switchCase(id);restore();
    txt("sceneCode",data.task.id+"  /  可编辑副本");
    notify(released?"已复制原画和初态。运行将使用 V5-OMNI 与当前显示的安装工况。":"已复制原画、初态和工况。新结果单独保存。")
   }catch(e){notify("无法复制这次任务。"+e.message)}
  }else if(!opt.has("local")&&!opt.has("tag")){
   $("seed").value=sharedExample?1105201:directEntry?810001:994101;
   restore();
   if(!token&&connected){
    await connected;
    if(token&&!replay&&!loading&&!dirty&&!plan){
     invalidatePreview();updateStatus();paint()
    }
   }
  }
  update()
 })
})();
