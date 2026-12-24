// Same clicks, mounting session and seed. Compare physics, SDK trajectory, masks and timing-free decision log.
const fs=require("fs"),path=require("path");
const read=(...p)=>JSON.parse(fs.readFileSync(path.join(__dirname,...p),"utf8"));
module.exports=async({p,mode,root,txt,shot,assert,visits})=>{
 const probe="P10_1581003__fresh_flow__1589701__";
 const narrow="P10_1341102__fresh_wheel__1349701__";
 const keys=mode==="flow"?[probe+"L",probe+"P",probe+"J"]:
  mode==="flow_hard"?["P1__core__1149801__J","P10_1213209__fresh_tour__1219702__J"]:
  mode==="scan_range"?[narrow+"W__range20",narrow+"W__range34"]:
  mode==="wide"?[probe+"A__range34",probe+"J__range34"]:
  ["P1__core__1149801__F","P10_1461001__fresh_ride__1469701__G",
             "P10_1461001__fresh_ride__1469701__B","P10_1213209__fresh_tour__1219701__F"];
 for(const tag of keys){
   const [name,stage,seed,m,width]=tag.split("__");
   const job=read("flow_check","spec","jobs.json").find(t=>t.scene===name&&t.stage===stage&&t.seed===+seed);
   const setup=read("flow_check","spec","plans.json")[name+"__"+job.job.cal_session].units;
   const a=mode==="ride"?m:setup[m]?.original;
   const key=[name,stage,seed,a].join("__");
   const expected=width?read("scan_range","cases",stage,tag+".json").row:
    read(mode==="ride"||setup[a].origin==="previous"?"ride_check":"flow_check","runs",stage,key+".result.json").row;
   const method="WALL-"+(name==="P1"?"Z":"X")+(width?width.slice(5):"17")+(m==="P"?"H":m);
   await p.goto(root+"?draw="+encodeURIComponent(tag));
   await p.waitForFunction(v=>token&&!loading&&raw?.id===v.name&&plan?.corners&&$("method").value===v.method,{name,method},{timeout:145000});
   assert.equal(await p.inputValue("#seed"),seed);
   const input=await p.evaluate(()=>JSON.stringify(raw));
   assert.equal(await p.isDisabled("#run"),false);
   await p.click("#run");
   await p.waitForFunction(v=>!loading&&(err||replay?.personal&&replay.method===v),method,{timeout:400000});
   const record=await p.evaluate(()=>[replay?.personal,err]);
   assert(record[0],JSON.stringify(record[1]));
   const id=record[0];visits.push(id);
   const stats=read("personal",id,"metrics.json"),meta=read("personal",id,"run.json");
   console.log(id,tag,stats.failure,stats.elapsed_s,meta.actuation_sha===expected.physical_sha);
   assert.equal(stats.elapsed_s,expected.elapsed_s);
   assert.equal(stats.failure,expected.failure);
   assert.equal(stats.ok,expected.ok);assert(stats.released);
   if(m!=="A")assert.equal(meta.actuation_sha,expected.physical_sha);
   // Plan inputs round-trip through JavaScript (e.g. 0.0 -> 0 and omitted axis -> "body").
   // check_editor.py additionally compares every planned leg and the semantically normalized drawing.
   if(m!=="A")assert.match(meta.motion_plan_sha,/^[a-f0-9]{64}$/);
   if(expected.filtered)assert.equal(meta.innovation.replayed,expected.replayed);
   if(expected.servo)assert.equal(meta.pivot_control.altered,expected.pivot_changed);
   assert.deepEqual(read("personal",id,"input.json"),JSON.parse(input));
   assert.equal(await p.evaluate(()=>JSON.stringify(raw)),input);
   await p.evaluate(()=>{stop();seek(.4)});
   await p.click("#three");await p.waitForTimeout(360);await shot(tag);
   await p.goto(root+"?local="+id);
   await p.waitForFunction(v=>replay?.personal===v&&replay?.sweep,id,{timeout:150000});
   assert.equal(await p.inputValue("#method"),method);
 }
 if(!["ride","flow"].includes(mode))return;
 const names=await p.evaluate(async id=>(await api("paired",{id})).rows.map(t=>t.method),visits[1]);
 for(const k of (mode==="ride"?["G","B"]:["L","H","J"]))assert(names.includes("WALL-X17"+k));
};
