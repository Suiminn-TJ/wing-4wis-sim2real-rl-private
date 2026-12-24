// Verify a frozen public route against its registered A/F study. No new study rows.
const fs=require("fs"),path=require("path");
module.exports=async({p,root,shot,assert,visits})=>{
 const wait={timeout:180000};
 await p.goto(root+"?case=P1&studio=1");
 await p.waitForFunction(()=>token&&plan?.corners&&!loading&&!replay,null,wait);
 const info=await p.evaluate(async()=>{
   const q=await api("info");
   const refused=[];
   for(const entry of ["run","wall-plan"]){
     const fail=await fetch("/api/"+entry,{method:"POST",headers:{"Content-Type":"application/json","X-Wing":token},
       body:JSON.stringify({task:raw,method:"ENTRY-RL-41001",seed:810001,profile:"D2"})});
     refused.push(fail.status)
   }
   return [q.methods,q.profiles.length,$("method").value,$("profile").value,$("advancedWall").hidden,
     $("method").options.length,$("quickMode").options.length,!!plan.stress,!$("run").disabled,refused]
 });
 console.log("frozen",info);
 assert.deepEqual(info,[["WALL-OMNI"],6,"WALL-OMNI","same_zero",true,1,6,true,true,[400,400]]);
 await shot("default");
 await p.goto(root+"?case=DeviceRight&setup=shared");
 await p.waitForFunction(()=>!loading&&Math.abs(plan?.plannedDevice-22)<.15&&raw.device_yaw_deg===25,null,wait);
 assert.equal(await p.inputValue("#profile"),"same_m3");
 await p.selectOption("#quickMode","omni4");
 await p.waitForFunction(()=>plan?.corners&&plan.plannedDevice==null&&!loading&&!$("run").disabled,null,wait);
 assert.equal(await p.inputValue("#profile"),"check_m3");
 const tag="P10_1461001__fresh_ride__1469701__F";
 const row=JSON.parse(fs.readFileSync(path.join(__dirname,"ride_check/runs/fresh_ride",tag+".result.json"),"utf8")).row;
 await p.goto(root+"?draw="+tag);
 await p.waitForFunction(()=>plan?.corners&&plan.plannedDevice!=null&&!loading&&!$("run").disabled,null,wait);
 assert.equal(await p.inputValue("#method"),"WALL-OMNI");
 assert.equal(await p.inputValue("#seed"),String(row.seed));
 const reuse=process.env.WING_FROZEN_PERSONAL;
 if(reuse){
   assert(/^\d{8}-\d{6}-[a-f0-9]{8}$/.test(reuse));
   await p.goto(root+"?local="+reuse);
 }else await p.click("#run");
 await p.waitForFunction(()=>!loading&&(err||replay?.personal),null,wait);
 const result=await p.evaluate(()=>[replay?.personal,replay?.method,replay?.frozen,replay?.metrics.failure,replay?.metrics.released,err]);
 console.log("registered",result);assert(result[0]);
 visits.push(result[0]);
 assert(result[1]==="WALL-OMNI"&&result[2]?.shared&&result[2]?.calibration===row.session);
 assert(result[3]===row.failure&&result[4]);
 const actual=JSON.parse(fs.readFileSync(path.join(__dirname,"personal",result[0],"run.json"),"utf8"));
 assert.equal(actual.actuation_sha,row.physical_sha);
 // Browser JSON writes 0.0 as 0. Compare the complete typed task by value,
 // and the execution tape by exact digest. Do not replace the scientific raw digest.
 const original=JSON.parse(fs.readFileSync(path.join(__dirname,"ride_check/spec/tasks",row.scene+".json"),"utf8"));
 const submitted=JSON.parse(fs.readFileSync(path.join(__dirname,"personal",result[0],"input.json"),"utf8"));
 assert.deepEqual(submitted,original);
 console.log("matched",tag,row.physical_sha);
 await p.goto(root+"?local="+result[0]);
 await p.waitForFunction(()=>replay?.personal&&replay.frozen?.shared,null,wait);
 assert.equal(await p.inputValue("#method"),"WALL-OMNI");
 assert.equal(await p.inputValue("#profile"),result[2].profile);
 await shot("verified");
};
