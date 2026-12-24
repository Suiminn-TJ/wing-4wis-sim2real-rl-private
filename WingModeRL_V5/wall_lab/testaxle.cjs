// Validate the planner and real personal runner against registered trajectories.
const fs=require("fs"),path=require("path");
const read=(...p)=>JSON.parse(fs.readFileSync(path.join(__dirname,...p),"utf8"));
module.exports=async({p,root,shot,assert,visits})=>{
 const pairs=read("wheel_check/spec/jobs.json");
 const variants=read("wheel_check/spec/plans.json");
 const rows=fs.readFileSync(path.join(__dirname,"wheel_check/evidence/trials.csv"),"utf8").replace(/^\uFEFF/,"").trim().split(/\r?\n/);
 const titles=rows.shift().split(",");
 const result=new Map(rows.map(line=>{
   const r=line.split(",");assert.equal(r.length,titles.length);
   const row=Object.fromEntries(titles.map((s,i)=>[s,r[i]]));return [row.tag,row]
 }));
 assert.equal(result.size,4060);
 const preview=async(q,changed)=>{
   const tag=changed?q.tag:q.prior_tag,id=q.scene;
   const method=(q.profile==="D2"?"":"WALL-")+tag.split("__")[3];
   await p.goto(root+"?draw="+encodeURIComponent(tag));
   await p.waitForFunction(v=>token&&!loading&&raw?.id===v.id&&plan?.corners&&$("method").value===v.method,{id,method},{timeout:125000});
   const baseline=await p.evaluate(()=>JSON.stringify(raw));
   assert.equal(await p.isDisabled("#run"),false);
   if(changed){
     const key=id+"__"+(q.profile==="D2"?"D2":q.job.cal_session);
     const actual=await p.evaluate(()=>plan.wheelPlan);
     assert.deepEqual(actual,variants[key].edits);
   }
   return {baseline,method,tag};
 };
 const drive=async(q,flag)=>{
   const {baseline,method,tag}=await preview(q,flag);
   await p.click("#run");
   await p.waitForFunction(s=>!loading&&(err||replay?.personal&&replay.method===s),method,{timeout:350000});
   const id=await p.evaluate(()=>replay?.personal);
   assert(id,JSON.stringify(await p.evaluate(()=>err)));visits.push(id);
   const a=read("personal",id,"metrics.json"),b=result.get(tag);
   console.log(id,tag,a.ok,a.failure,a.elapsed_s,a.no_motion_s);
   assert.equal(a.elapsed_s,+b.elapsed_s);
   assert.equal(a.ok,+b.ok);assert.equal(a.failure,b.failure);assert(a.released);
   assert.equal(await p.evaluate(()=>JSON.stringify(raw)),baseline);
   assert.deepEqual(read("personal",id,"input.json"),JSON.parse(baseline));
   if(flag){
     const notes=await p.evaluate(()=>replay.wheelPlan);
     assert.equal(notes.length,+b.extra_turns);
     const why=await p.evaluate(()=>replay.diagnosis);
     assert.match(why,/舵轮回转对照/);
   }
   await p.evaluate(()=>{stop();seek(.33)});
   await p.click("#three");await p.waitForTimeout(420);await shot(tag);
   return id;
 };
 const q=pairs.find(v=>v.scene==="P10_1213209"&&v.profile==="scan");
 const id=await drive(q,false);
 const cmp=await drive(q,true);
 const list=await p.evaluate(async id=>(await api("paired",{id})).rows.map(t=>t.method),id);
 assert(list.includes("WALL-X17A")&&list.includes("WALL-X17W"));
 await p.goto(root+"?local="+cmp);
 await p.waitForFunction(()=>replay?.personal&&replay.wheelPlan?.length>0,null,{timeout:120000});
 for(const profile of ["D2","scan"]){
   const job=pairs.find(v=>v.stage==="fresh_wheel"&&v.profile===profile&&Number(result.get(v.tag).extra_turns)>0);
   await preview(job,false);
   await drive(job,true);
 }
 const noop=pairs.find(v=>v.stage==="nominal"&&v.scene==="P1");
 await preview(noop,true);
 assert.deepEqual(await p.evaluate(()=>plan.wheelPlan),[]);
 await p.selectOption("#quickMode","arrival");
 await p.waitForFunction(()=>!loading&&plan?.corners&&$("method").value==="V5-ENTRY"&&!plan?.wheelPlan,null,{timeout:40000});
 await p.selectOption("#quickMode","axle");
 await p.waitForFunction(()=>!loading&&plan?.wheelPlan&&$("method").value==="V5-WHEEL",null,{timeout:40000});
 const status=await p.evaluate(async tag=>(await fetch("/api/drawing/"+tag+"x")).status,noop.tag);
 assert.equal(status,404);
};
