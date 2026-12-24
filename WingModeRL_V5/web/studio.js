"use strict";
const $=id=>document.getElementById(id), clone=x=>JSON.parse(JSON.stringify(x));
const clamp=(x,a,b)=>Math.min(b,Math.max(a,x)), D=Math.PI/180, norm=x=>Math.atan2(Math.sin(x),Math.cos(x));
const lengthOf=(p,q)=>Math.hypot(q[0]-p[0],q[1]-p[1]), base=(p,q)=>Math.atan2(q[1]-p[1],q[0]-p[0]);
const dec=(x,n=2)=>x==null||!isFinite(x)?"—":(+x).toFixed(n), round=x=>Math.round(x*1e6)/1e6;
const txt=(id,s)=>$(id).textContent=s, empty=id=>$(id).replaceChildren();
const options=(ele,v,label)=>ele.add(new Option(label,v));
const methods={"V5-OMNI":"V5 · 全向执行","V5-OPT":"V5 · 预测选模","V5-EQUAL":"V5 · 等限速选模",
  Omni:"V4 · 固定 OMNI", Expert:"V4 · 规则专家"};
for(let s of [41001,41002,41003]){methods["P"+s]="V4 · PPO "+s;methods["V5-RL-"+s]="V5 · 冻结迁移 "+s}
const M={1:"CRUISE",2:"CRAB",3:"SPIN",4:"HOLD",5:"OMNI"};
const reason={success:"通过",timeout:"超时",interval_yaw:"区间朝向越限",fixed_yaw:"固定朝向越限",signed_spin:"转向方向或范围不符",turn:"旋转条件不符",sequence:"门点顺序不符",ordered_gates:"未依次过点",stale_pose:"定位超龄交权",scan_unavailable:"连续无有效回波",protection:"保护预停",collision:"碰撞",dock_miss:"停靠未达标"};
let raw,sel=0,vertex=-1,arrow=-1,plan=null,replay=null,err=null,tool="select",changed=false,loading=false,token="",ver=0;
let playing=false,pct=0,time0=0,hover=null,orbit=false,smooth=null,preview=null,timer=0,toastTimer=0,dirty=false;
const memory=[],future=[];
const headingList=()=>raw.heading_constraints, points=()=>raw.path, P=i=>points()[i];
const L=(i=sel)=>P(i)&&P(i+1)?lengthOf(P(i),P(i+1)):0;
function notify(s){clearTimeout(toastTimer);txt("toast",s);$("toast").hidden=false;toastTimer=setTimeout(()=>$("toast").hidden=true,4300)}
function stop(){playing=false;txt("play","▶")}
function seek(x){pct=clamp(x,0,1);$("slider").value=Math.round(1000*pct);paint()}
function sliderTime(){return replay?replay.metrics.elapsed_s:Math.max(5,plan?.time||10)}
function animate(t){if(!playing)return;const dt=Math.min(.1,Math.max(0,(t-time0)/1000));time0=t;seek(pct+dt*+$("rate").value/sliderTime());if(pct>=1)stop();else requestAnimationFrame(animate)}
function toggle(){if(playing){stop();return}if(pct>=.999)seek(0);playing=true;time0=performance.now();txt("play","Ⅱ");requestAnimationFrame(animate)}
function remember(){future.length=0;memory.push(JSON.stringify(raw));if(memory.length>60)memory.shift()}
function restore(one,other){if(!one.length)return;other.push(JSON.stringify(raw));raw=JSON.parse(one.pop());vertex=-1;sel=clamp(sel,0,Math.max(0,points().length-2));update(true)}
function selectTool(k){if(orbit)toggle3d(false);tool=k;
 document.querySelectorAll("[data-tool]").forEach(b=>b.classList.toggle("on",b.dataset.tool==k));
 $("map").style.cursor=({draw:"crosshair",arrow:"crosshair",pan:"grab",select:"default"})[tool];
 txt("tip",({draw:"点击添加必经点 · Shift 约束横竖 · Esc 结束",select:"选择路段后编辑区间 · 拖动路径点 · 滚轮缩放",pan:"拖动画布平移 · 滚轮缩放 · 适配恢复全景",arrow:"在路段上按住鼠标，拖出车头朝向 · 松开完成标注"})[k]);
}
function switchCase(key){
 if(!Object.hasOwn(CAT,key))return;const a=CAT[key];Orbit.invalidate();clearTimeout(timer);
 memory.length=0;future.length=0;ver++;stop();changed=false;pct=0;raw=clone(a.raw);shapeDefaults();
 plan=a.plan||null;err=a.error||null;replay=EXAMPLES[key]||null;
 sel=raw.heading_constraints[0]?.segment||0;vertex=-1;
 $("scenario").value=key;$("method").value="V5-OMNI";$("profile").value="D2";$("seed").value=replay?.seed??(key[0]=="T"?731001:810001);
 selectTool("select");resetView();render();seek(replay&&key=="P1"?.46:replay&&key=="X1"?.61:0);
}
function shapeDefaults(){
 if(!Array.isArray(raw.path)||!raw.path.every(p=>Array.isArray(p)&&p.length===2&&p.every(Number.isFinite)))throw Error("无效路径点");
 raw.heading_constraints??=[];raw.spins??=[];raw.start_yaw_deg??=0;
 if(typeof raw.map==="string"){
  if(!Object.hasOwn(CAT,raw.map))throw Error("指定地图未收录，请用带 free_rects 的地图");
  raw.map=clone(CAT[raw.map].raw.map)
 }
 if(!raw.map?.free_rects?.length||!Array.isArray(raw.heading_constraints)||!Array.isArray(raw.spins))throw Error("请检查任务的地图和标注格式");
 const rect=q=>Array.isArray(q)&&q.length===4&&q.every(v=>Number.isFinite(v)&&Math.abs(v)<=100)&&q[2]>q[0]&&q[3]>q[1];
 if(raw.path.length<2||raw.path.length>101||raw.path.flat().some(n=>Math.abs(n)>100))throw Error("需要 2～101 个路径点，坐标限定在 ±100 m");
 if(!Array.isArray(raw.map.free_rects)||raw.map.free_rects.length>40||!raw.map.free_rects.every(rect)||
  (raw.map.objects!==undefined&&(!Array.isArray(raw.map.objects)||raw.map.objects.length>50||!raw.map.objects.every(v=>rect(v?.rect)&&(!v.z||(v.z.length===2&&v.z.every(Number.isFinite)))))))throw Error("地图边界格式不正确");
 if(!Number.isFinite(raw.start_yaw_deg)||raw.heading_constraints.length>100||raw.spins.length>100)throw Error("请核对初始方向和标注数");
 if(!raw.spins.every(v=>Number.isInteger(v?.vertex)&&v.vertex>=0&&v.vertex<points().length&&Number.isFinite(v.delta_deg)))throw Error("原地转向缺失有效顶点或角度");
 for(let c of raw.heading_constraints){
  if(!Number.isInteger(c?.segment)||c.segment<0||c.segment>=points().length-1)throw Error("标注路段越界，文件中的路段从零计数");
  c.start_m??=0;c.end_m??=L(c.segment);c.type??="world";c.axis??="body";
  if(![c.start_m,c.end_m,c.angle_deg,c.tolerance_deg??3,c.end_angle_deg??0].every(Number.isFinite)||!["body","device"].includes(c.axis)||!["world","relative_to_path"].includes(c.type))throw Error("姿态标注的单位或格式有误");
  if(c.axis==="device"&&!Number.isFinite(raw.device_yaw_deg))throw Error("设备朝向缺少实测安装偏角");
 }
}
function invalidate(){
 Orbit.invalidate();
 ver++;dirty=true;changed=true;stop();replay=null;plan=null;err=null;preview=null;smooth=null;clearTimeout(timer);
 delete raw.id;delete raw.family;delete raw.origin;delete raw.source;delete raw.draw_seed;
 raw.label="自绘路径";raw.mandatory_vertices=raw.path.map((_,i)=>i)
}
function update(fit=false){invalidate();if(fit)resetView();render();seek(0);
 if(token&&points().length>=2){timer=setTimeout(()=>check(true),360)}}
function setVertex(i){vertex=i;if(i>=0)sel=Math.max(0,Math.min(i,points().length-2));render();paint()}
function activateSegment(j){vertex=-1;sel=j;render();paint()}
function render(){
 txt("count",points().length+" PTS");txt("sceneInfo",dec(raw.path.slice(1).reduce((s,p,i)=>s+lengthOf(P(i),p),0))+" m  ·  "+headingList().length+" 个朝向标注  ·  "+raw.spins.length+" 个停转");
 txt("sceneCode",changed?"自绘路径":($("scenario").value+"  /  "+(CAT[$("scenario").value]?.label||raw.label||"路径")));
 $("start").value=round(raw.start_yaw_deg);$("offset").value=raw.device_yaw_deg??"";
 $("undo").disabled=!memory.length;$("redo").disabled=!future.length;
 empty("points");
 points().forEach((p,i)=>{
  const div=document.createElement("div");div.className="point"+(i==vertex?" chosen":"");
  const b=document.createElement("button");b.textContent=i+1;b.title="选择必经点";b.onclick=()=>setVertex(i);div.append(b);
  p.forEach((x,k)=>{const box=document.createElement("input");box.type="text";box.inputMode="decimal";box.value=round(x);box.title="必经点 "+(i+1)+" · "+(k?"Y":"X");
   box.setAttribute("aria-label",box.title);box.onchange=()=>{if(!box.value.trim()||!Number.isFinite(+box.value)){box.value=x;return}
    remember();raw.path[i][k]=round(+box.value);preserveFull(i,p,k,x);update()};div.append(box)});
  const spin=document.createElement("button");spin.className="turn";spin.title="在此点标记原地旋转";
  const list=raw.spins.filter(s=>s.vertex==i);spin.textContent=list.length?list.map(s=>dec(s.delta_deg,0)+"°").join(" "):"↻";
  spin.onclick=()=>{setVertex(i);$("turnAngle").focus()};div.append(spin);$("points").append(div)
 });
 $("pointOptions").hidden=vertex<0;$("turnAngle").value=raw.spins.find(a=>a.vertex==vertex)?.delta_deg??-180;
 $("removeSpin").disabled=!raw.spins.some(s=>s.vertex==vertex);
 empty("segment");for(let i=0;i<points().length-1;i++)options($("segment"),i,"点 "+(i+1)+" → "+(i+2)+"    ·    "+dec(L(i),3)+" m");
 $("segment").value=sel;$("segment").disabled=points().length<2;
 txt("segNo",L()?"S"+(sel+1):"");$("editArea").hidden=!L();
 displayArrows(headingList().findIndex(a=>a.segment==sel));
 updateStatus()
}
function preserveFull(i,p,k,x){
 const before=p.slice();before[k]=x;
 for(const a of headingList()){
  let j=a.segment;
  if(j===i||j+1===i){
   const old=lengthOf(j===i?before:P(j),j+1===i?before:P(j+1));
   if(Math.abs(a.end_m-old)<1e-6)a.end_m=L(j)
  }
 }
}
function displayArrows(active){
 arrow=active;empty("badges");
 headingList().forEach((a,i)=>{
  if(a.segment!==sel)return;
  let b=document.createElement("button");b.textContent=dec(a.start_m,2)+" – "+dec(a.end_m,2)+" m · "+dec(a.angle_deg,1)+"°";
  if(i===active)b.className="on";
  b.onclick=()=>{displayArrows(i);paint()};$("badges").append(b)
 });
 $("remove").disabled=arrow<0;txt("apply",arrow<0?"添加标注":"更新标注");
 const a=headingList()[arrow]||{};$("basis").value=a.type??"relative_to_path";$("angle").value=round(a.angle_deg??-90);
 $("angleEnd").value=a.end_angle_deg??"";$("tolerance").value=a.tolerance_deg??3;
 $("angleOption").open=a.end_angle_deg!=null||(a.tolerance_deg??3)<3;
 $("lo").value=a.start_m??0;$("hi").value=a.end_m??round(L());$("axis").value=a.axis||"body";
 $("extrinsic").hidden=$("axis").value!=="device";
 dirty=false;syncRange()
}
function syncRange(){
 const len=L()||1;
 if($("axis").value==="device"){
  const install=$("offset").value,angle=+$("angle").value;
  const mapHeading=($("basis").value==="relative_to_path"&&L()?base(P(sel),P(sel+1))/D:0)+angle;
  txt("angleMap",install.trim()&&$("angle").value.trim()?"入口地图角 · 设备 "+dec(norm(mapHeading*D)/D,1)+"°，车头 "+dec(norm((mapHeading-Number(install))*D)/D,1)+"°。安装角对本任务全部设备标注生效。":"安装角以车头为零，逆时针为正，须填实测值。")
 }
 const lo=clamp(+$("lo").value/len,0,1),hi=clamp(+$("hi").value/len,0,1);
 $("a0").value=lo*1000;$("a1").value=hi*1000;$("band").style.left=100*lo+"%";$("band").style.width=100*Math.max(0,hi-lo)+"%";
 document.querySelectorAll("#presets button").forEach(b=>b.classList.toggle("on",+b.dataset.value==+$("angle").value));
}
function inputArrow(){
 const a=+$("lo").value,b=+$("hi").value,val=+$("angle").value;
 if(!$("lo").value.trim()||!L()||!(a>=0&&b-a>=.001&&b<=L()+.000001)||!$("angle").value.length||!isFinite(val))throw Error("请检查标注范围和角度，要求起点小于终点且位于段内");
 const axis=$("axis").value;
 if(axis==="device"&&!$("offset").value.trim())throw Error("请填写设备相对车头的实际安装角度");
 const tol=+$("tolerance").value,last=$("angleEnd").value.trim();
 if(!(tol>0&&tol<=3))throw Error("容许误差请填写大于 0° 且不超过 3° 的数值");
 if(last&&(!Number.isFinite(+last)||Math.abs(+last-val)>180))throw Error("单一标注内的航向变化请控制在 ±180°");
 return {segment:sel,start_m:a,end_m:Math.abs(b-L())<1e-6?L():b,type:$("basis").value,
  angle_deg:val,tolerance_deg:tol,required:true,axis,...(last?{end_angle_deg:+last}:{})}
}
function saveArrow(){
 try{
  let a=inputArrow();remember();
  if(a.axis==="device")raw.device_yaw_deg=+$("offset").value;
  let i=arrow<0?headingList().length:arrow;
  headingList()[i]=a;update();displayArrows(i);paint();return true
 }catch(e){notify(e.message);return false}
}
function applyDirty(){return !dirty||saveArrow()}
function verdict(title,body,state=""){
 let b=document.createElement("b");b.textContent=title;
 $("status").className="verdict "+state;$("status").replaceChildren(b,document.createTextNode(body||""))
}
function row(k,v){
 let line=document.createElement("div"),val=document.createElement("strong");val.textContent=v;
 line.append(document.createTextNode(k),val);$("stats").append(line)
}
function updateStatus(){
 Reserve.update();
 empty("stats");$("recent").disabled=loading;$("check").disabled=loading||points().length<2;$("run").disabled=loading||points().length<2;
 $("goReplay").hidden=true;$("faultRef").hidden=true;
 $("reserveWarning").hidden=!plan?.warning;
 if(plan?.warning)txt("reserveWarning","预测净空预警 · "+plan.warning.worst.message);
 $("acceptSpin").hidden=!err?.spin;
 empty("zoneChecks");$("zoneChecks").hidden=!replay?.metrics?.angles?.length;
 if(err)verdict("没有通过检查",err.message+(err.advice?"　"+err.advice:""),"bad");
 else if(replay){
  const m=replay.metrics;
  verdict(m.ok?"通过独立验收":"未通过 · "+(reason[m.failure]||m.failure),replay.method+" · "+replay.profile+" · 初态 "+replay.seed,m.ok?"ok":"bad");
  row("航向区间",m.arrows_passed+" / "+m.arrow_count);
  row("已观测区最大角差",m.angles.some(a=>a.peak_deg!=null)?dec(m.max_constraint_deg,3)+"°":"—");
  row("终止交权",m.released?"已确认":"未确认");
  for(const a of m.angles){
   const b=document.createElement("button");b.className=a.ok?"pass":"no";b.title="跳至该区间的最大角差时刻";
   b.textContent="S"+(a.segment+1)+" · 标注 "+(a.index+1);const s=document.createElement("span");s.textContent=a.peak_s==null?"未完整到达":(a.reached?"":"未走完 · ")+dec(a.peak_deg,3)+"° ↗";b.append(s);
   b.onclick=()=>{stop();activateSegment(a.segment);displayArrows(a.index);seek(a.peak_s==null?1:a.peak_s/m.elapsed_s)};$("zoneChecks").append(b)
  }
  row(m.dense_rms_m==null?"验收分段横差 RMS":"全程横差 RMS",dec(1000*(m.dense_rms_m??m.order_cte_rms_m),2)+" mm");row("最小净空",dec(1000*m.min_clearance_m,1)+" mm");
  row("停顿时间",dec(m.no_motion_s)+" s");row("确认换模",m.switches+" 次");
  row("加加速度 RMS",dec(m.jerk_rms_m_s3)+" m/s³");
  if(replay.fault){
   const m=replay.fault;
   verdict("中断试验 · "+(m.confirmed_end?"已交权":"未完成交权"),"这是单独的故障回放。运行仿真将使用正常的 "+replay.baseline+" 输入。","bad");
   row("故障时刻",dec(m.fault_time_s)+" s");row("触发用时",dec(m.detection_ms,0)+" ms");row("故障至停稳",dec(m.stable_ms,0)+" ms");row("触发至交权",dec(m.release_s)+" s");
   $("faultRef").hidden=false;$("faultRef").href="index.html?tag="+encodeURIComponent([replay.scene,replay.baseline,replay.seed,replay.method].join("__"))
  }else if(replay.personal){
   $("goReplay").hidden=false;$("goReplay").href="analysis.html?local="+encodeURIComponent(replay.personal)
  }else if(replay.stamp.includes("__")){$("goReplay").hidden=false;$("goReplay").href="analysis.html?tag="+encodeURIComponent(replay.stamp)}
 }else if(plan){
  if(plan.warning)verdict("静态通过，执行有风险","几何底线 50 mm，预测保护 69 mm。保留原线，仅可仿真检查。","bad");
  else verdict("参考包络通过","点击运行仿真，检查实际车轮、车头和停稳交权。","ok");
  row("参考净空下界",dec(plan.min_m*1000,1)+" mm");row("有序引导段",plan.lengths.length);
  row("局部姿态约束",headingList().length);
 }else verdict(points().length<2?"请绘制路径":"尚未做动力学验证",token?"修改后将自动预检。":"离线可编辑、导出和回放。运行新任务请双击“启动仿真.cmd”。");
 if(loading)verdict("MuJoCo 正在运行","可继续编辑。新任务不会覆盖当前试次。");
 txt("source",replay?"实跑记录":(plan?"参考预览":"手绘草图"));$("source").className="chip"+(replay?" live":"");
 txt("titleRun",replay?replay.method+"  ·  "+replay.profile:plan?"参考姿态 · 非实跑":"草图 · 未仿真");
}
async function api(path,obj){
 const res=await fetch("/api/"+path,obj===undefined?{}:{method:"POST",headers:{"Content-Type":"application/json","X-Wing":token},body:JSON.stringify(obj)});
 const j=await res.json();if(!res.ok)throw Error(j.error?.message||"请求失败");return j
}
function showHelp(offline=false){
 txt("dialogTitle",offline?"运行自己的仿真":"操作说明");
 $("content").innerHTML="<h3>1　启动本机仿真</h3><p>双击目录内的“启动仿真.cmd”，等浏览器出现绿色连接标识。当前 HTML 可离线编辑、保存任务与播放内置记录。关闭终端可停止服务。</p><h3>2　画线并标方向</h3><p>选地图后点“在此图重画”。点击逐个加入必经点，按住 Shift 可锁定横竖。用“选择”点击路段或选路段编号。重叠折返时按编号区分去程和回程。</p><p>拖动双滑块定义区间。“画朝向”从路线上向目标方向拖动，也可选方向按钮，再点“更新标注”。向右是行进方向顺时针 90°。设备方向需输入安装偏角。X1 示例使用假设的 +25° 演示换算，青色箭头显示设备轴，金色箭头显示参考车头。每个必经点旁的 ↻ 可另加同位停转。</p><h3>3　检查并回放</h3><p>车体中心按原折线行驶。箭头只约束标注区间。几何检查无权判定跟踪通过。实跑后拖动时间条，3D 视图中拖动可旋转视角。评估页可按试次调阅原始轨迹。</p><p>个人模拟写入 personal 文件夹。展开“四轮反馈、定位与交权”可以叠加控制器的估计轨迹，与仿真真值比较。在“最近仿真”里可直接调回标注、轨迹和控制参数。可从 WSL 命令行复跑导出的 JSON。</p><code>cd /mnt/f/Sim2Real/WingModeRL_V5<br>bash run.sh one /mnt/f/Sim2Real/my.json --movie</code>";
 $("dialog").showModal()
}
async function check(silent=false){
 if(!silent&&!applyDirty())return;
 if(!token){if(!silent){if(plan||err)notify(err?.message||"此示例已有冻结的几何检查结果");else showHelp(true)}return}
 const v=ver;
 try{
  const a=await api("plan",{task:raw});if(v!==ver)return;
  plan=a.plan||null;err=a.error||null;smooth=null;if(!silent)notify(err?.message||(plan?.warning?"参考包络低于制动保护裕量，请查看红色标记。":"参考包络检查通过。要验证执行结果，请运行仿真。"));updateStatus();paint()
 }catch(e){if(v===ver){err={message:e.message};updateStatus();paint()}}
}
async function launch(){
 if(!applyDirty())return;
 if(!token){showHelp(true);return}
 stop();loading=true;updateStatus();const v=ver;
 try{
  if(!$("seed").value.trim()||!Number.isInteger(+$("seed").value)||+$("seed").value<0||+$("seed").value>2147483647)throw Error("请填写 0 至 2147483647 的整数初态种子");
  const a=await api("run",{task:raw,method:$("method").value,seed:+$("seed").value,profile:$("profile").value});
  let r;
  do{await new Promise(done=>setTimeout(done,650));r=await api("status/"+a.ticket)}while(r.running);
  if(v!==ver){notify("此前的仿真已结束，记录保存在 personal 目录");return}
  if(r.error){err=r.error;plan=null;replay=null;return}
  err=null;plan=r.plan;replay=r.replay;replay.personal=a.ticket;smooth=null;notify("结果已保存到 "+r.folder);seek(0);toggle()
 }catch(e){notify(e.message)}
 finally{loading=false;updateStatus();paint()}
}
async function connect(){
 if(!/^https?:$/.test(location.protocol))return;
 try{const a=await api("info");token=a.token;txt("connection","已连接 MuJoCo");$("connection").classList.add("live");$("recent").hidden=false;
 for(const p of a.profiles||[])if(!Array.from($("profile").options).some(o=>o.value===p))options($("profile"),p,p);
 const q=new URLSearchParams(location.search);
 if(q.get("local"))restorePersonal(await api("recall",{id:q.get("local")}));
 else if(q.get("tag"))await loadTag(q.get("tag"))
 }catch(e){notify("本机服务或试次不可用。"+e.message)}
}
async function loadTag(tag){
 const a=await api("replay/"+encodeURIComponent(tag));switchCase(a.replay.scene);
 plan=a.plan;replay=a.replay;$("seed").value=replay.seed;$("method").value=replay.method;
 if(!replay.fault&&!Array.from($("profile").options).some(x=>x.value===replay.profile))options($("profile"),replay.profile,replay.profile);
 $("profile").value=replay.baseline||replay.profile;
 $("feedback").open=!!replay.fault||!replay.metrics.ok;$("estimate").checked=$("feedback").open;
 const jump=new URLSearchParams(location.search).get("at");
 updateStatus();seek(jump!==null&&isFinite(+jump)?+jump/replay.metrics.elapsed_s:replay.fault?Math.max(0,replay.fault.fault_time_s-.3)/replay.metrics.elapsed_s:.4)
}
function restorePersonal(data){
 const prev=raw;raw=data.task;
 try{shapeDefaults()}catch(e){raw=prev;throw e}
 memory.push(JSON.stringify(prev));future.length=0;stop();clearTimeout(timer);ver++;Orbit.invalidate();
 preview=null;smooth=null;plan=data.plan;err=null;replay=data.replay;replay.personal=data.id;
 changed=!Object.hasOwn(CAT,raw.id);if(!changed)$("scenario").value=raw.id;
 vertex=-1;sel=raw.heading_constraints[0]?.segment||0;
 $("method").value=replay.method;$("seed").value=replay.seed;
 if(!Array.from($("profile").options).some(x=>x.value===replay.profile))options($("profile"),replay.profile,replay.profile);
 $("profile").value=replay.profile;selectTool("select");resetView();render();seek(0);notify("已打开 personal/"+data.id)
}
async function openRecent(){
 if(!token||loading)return;
 try{
  const data=await api("history",{});empty("content");txt("dialogTitle","最近仿真");
  const tip=document.createElement("p"),list=document.createElement("div");
  tip.textContent=data.rows.length?"这里显示最近 20 条已完成的本机记录。点击可打开原始标注和实跑轨迹，按撤销可找回当前草图。":"还没有个人记录。运行一次仿真后，就能在这里重新打开原来的标注和回放。";
  list.className="historyList";$("content").append(tip,list);
  for(const a of data.rows){
   const b=document.createElement("button"),name=document.createElement("strong"),meta=document.createElement("small"),flag=document.createElement("span");
   flag.className=a.ok?"":"miss";flag.textContent=a.ok?"通过":"未通过";
   name.textContent=a.label+"  ·  "+a.points+" 个点";
   const t=a.id.slice(0,8)+"  "+a.id.slice(9,11)+":"+a.id.slice(11,13)+":"+a.id.slice(13,15);
   meta.textContent=t+"  /  "+a.method+" · "+a.profile+" · "+dec(a.elapsed)+" s · "+a.seed;
   b.append(flag,name,meta);b.title="personal/"+a.id;
   b.onclick=async()=>{
    b.disabled=true;
    try{
     const data=await api("recall",{id:a.id});
     if(!$("dialog").open||!b.isConnected)return;
     restorePersonal(data);$("dialog").close()
    }catch(e){tip.textContent=e.message}finally{b.disabled=false}
   };
   list.append(b)
  }
  $("dialog").showModal()
 }catch(e){notify(e.message)}
}
function finishDraw(){selectTool("select");if(points().length>=2)activateSegment(points().length-2)}
function appendPoint(p){
 if(points().length>=101){notify("最多 101 个路径点");return}
 if(points().length&&lengthOf(points().at(-1),p)<.001){notify("同位转向请点击点旁的 ↻");return}
 remember();points().push(p);vertex=-1;sel=Math.max(0,points().length-2);update()
}
function deletePoint(){
 if(vertex<0)return;
 const j=vertex;remember();points().splice(j,1);
 raw.spins=raw.spins.filter(a=>a.vertex!==j).map(a=>({...a,vertex:a.vertex-(a.vertex>j?1:0)}));
 raw.heading_constraints=headingList().filter(a=>a.segment!==j&&a.segment+1!==j).map(a=>({...a,segment:a.segment-(a.segment>j?1:0)}));
 sel=clamp(sel,0,Math.max(0,points().length-2));vertex=-1;update();notify("已删除此点和相邻标注，可撤销")
}
function setup(){
 Reserve.setup();
 const keys=Object.keys(CAT).sort((a,b)=>a.localeCompare(b,"en",{numeric:true}));
 for(const k of keys.sort((a,b)=>Number(!a.startsWith("X"))-Number(!b.startsWith("X"))))options($("scenario"),k,k+" · "+(CAT[k].label||CAT[k].raw.label));
 for(const [k,v] of Object.entries(methods))options($("method"),k,v);
 $("scenario").onchange=()=>switchCase($("scenario").value);$("reset").onclick=()=>switchCase($("scenario").value);
 $("recent").onclick=openRecent;$("help").onclick=()=>showHelp();$("close").onclick=()=>$("dialog").close();
 $("fresh").onclick=()=>{remember();raw={map:raw.map,path:[],start_yaw_deg:0,heading_constraints:[],spins:[]};sel=0;vertex=-1;update(true);selectTool("draw")};
 $("segment").onchange=()=>activateSegment(+$("segment").value);
 $("add").onclick=()=>selectTool("draw");
 $("undo").onclick=()=>restore(memory,future);$("redo").onclick=()=>restore(future,memory);
 $("estimate").onchange=paint;$("feedback").ontoggle=paint;$("play").onclick=toggle;$("slider").oninput=()=>{stop();seek(+$("slider").value/1000)};
 $("check").onclick=()=>check();$("run").onclick=launch;
 $("acceptSpin").onclick=()=>{if(!err?.spin||dirty)return notify("请先检查当前标注");remember();raw.spins.push(clone(err.spin));update();notify("已加入停转，可撤销。确认几何结果后请重新仿真")};
 for(const [id,step] of [["previous",-1],["following",1]])$(id).onclick=()=>{
  if(!replay)return;stop();const frames=replay.series;seek(frames[clamp(frame().k+step,0,frames.length-1)][0]/sliderTime())
 };
 for(const id of ["method","seed","profile"]){$(id).onchange=()=>{stop();ver++;replay=null;updateStatus();seek(0)}}
 $("newArrow").onclick=()=>{displayArrows(-1);$("lo").focus()};
 $("apply").onclick=saveArrow;
 $("remove").onclick=()=>{if(arrow>=0){remember();headingList().splice(arrow,1);update()}};
 $("removeVertex").onclick=deletePoint;
 for(const [id,remove] of [["setTurn",false],["removeSpin",true]]){
  $(id).onclick=()=>{if(vertex<0)return;let d=+$("turnAngle").value;if(!remove&&(Math.abs(d)<=3||Math.abs(d)>360)){notify("转角绝对值需要大于 3° 且不超过 360°");return}
   remember();raw.spins=raw.spins.filter(s=>s.vertex!==vertex);if(!remove)raw.spins.push({vertex:vertex,delta_deg:d});update()}
 }
 $("start").onchange=()=>{remember();raw.start_yaw_deg=+$("start").value;update()};
 document.querySelectorAll("[data-tool]").forEach(b=>b.onclick=()=>selectTool(b.dataset.tool));
 function draft(){dirty=true;syncRange();$("extrinsic").hidden=$("axis").value!=="device";paint()}
 for(let id of ["lo","hi","angle","offset","basis","axis","angleEnd","tolerance"])$(id).oninput=draft;
 $("a0").oninput=()=>{$("lo").value=round(L()*Math.min(+$("a0").value,+$("a1").value-1)/1000);draft()};
 $("a1").oninput=()=>{$("hi").value=round(L()*Math.max(+$("a1").value,+$("a0").value+1)/1000);draft()};
 $("whole").onclick=()=>{$("lo").value=0;$("hi").value=L();draft()};
 document.querySelectorAll("[data-value]").forEach(b=>b.onclick=()=>{$("angle").value=b.dataset.value;$("basis").value="relative_to_path";draft()});
 $("envelope").onchange=paint;
 $("fit").onclick=()=>{if(orbit)Orbit.reset();resetView();paint()};
 $("three").onclick=()=>toggle3d(!orbit);
 $("export").onclick=()=>{
  if(!applyDirty())return;
  const link=document.createElement("a");link.href=URL.createObjectURL(new Blob([JSON.stringify(raw,null,2)],{type:"application/json"}));link.download="wing_v5_"+(raw.id||Date.now())+".json";link.click();setTimeout(()=>URL.revokeObjectURL(link.href),2500)
 };
 $("import").onclick=()=>$("file").click();
 $("file").onchange=async()=>{
  const f=$("file").files[0];if(!f)return;
  try{
   if(f.size>524288)throw Error("任务文件过大");
   let content=await f.text(),obj;
   if(/\.csv$/i.test(f.name)){
    if(token)obj=(await api("csv",{task:raw,csv:content})).task;
    else {const lines=content.trim().split(/\r?\n/);if(lines.shift().trim()!=="x_m,y_m")throw Error("显式航向 CSV 请通过本机服务导入");
     if(lines.some(s=>s.split(",").some(v=>!v.trim())))throw Error("CSV 存在空值");
     obj={path:lines.map(s=>s.split(",").map(Number)),start_yaw_deg:raw.start_yaw_deg}}
   }else obj=JSON.parse(content);
   obj.map??=clone(raw.map);
   const prev=raw;raw=obj;try{shapeDefaults()}catch(e){raw=prev;throw e}
   memory.push(JSON.stringify(prev));future.length=0;vertex=-1;sel=0;selectTool("select");update(true);notify("已导入，保留原始点击点")
  }catch(e){notify(e.message)}
  $("file").value=""
 };
 addEventListener("keydown",e=>{
  if(e.target.matches("input,select,textarea")||$("dialog").open)return;
  if(e.key==="Escape")finishDraw();
  if(e.ctrlKey&&e.key.toLowerCase()==="z"){e.preventDefault();$("undo").click()}
  if(e.ctrlKey&&e.key.toLowerCase()==="y"){e.preventDefault();$("redo").click()}
  if(e.code==="Space"){e.preventDefault();toggle()}
 });
 const init=new URLSearchParams(location.search).get("case");
 switchCase(Object.hasOwn(CAT,init)?init:"P1");connect()
}
