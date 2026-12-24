/* Test the hand-drawn route path through the local compiler, including separate session keys. */
module.exports=async ({p,root,txt,shot,assert,visits})=>{
 const open=async tag=>{
  await p.goto(root+"?trial="+tag);
  await p.waitForFunction(t=>replay?.study===t&&token,tag,{timeout:42000});
  assert(await p.isDisabled("#run"))
 };
 const personal=async method=>{
  await p.selectOption("#method",method);
  assert(await p.isEnabled("#run"),method+" disabled");
  await p.click("#run");
  await p.waitForFunction(x=>!loading&&replay?.personal&&replay.method===x&&replay.personal!==window.lastVisit,method,{timeout:160000});
  const a=await p.evaluate(()=>[window.lastVisit=replay.personal,replay.metrics.ok,replay.method,replay.alignment.values.length,replay.metrics.failure,replay.metrics.elapsed_s]);
  visits.push(a[0]);console.log(a);
  return a;
 };
 await open("P10_978119__critical__994101__K");
 await p.selectOption("#profile","bearing_3");
 await p.fill("#seed","994101");await p.dispatchEvent("#seed","change");
 await p.click("#check");await p.waitForFunction(()=>plan?.advance?.length>0,null,{timeout:28000});
 const a=await personal("WALL-K");assert(a[1]);
 await shot("early");
 const b=await personal("WALL-J");assert.equal(b[4],"timeout");
 for(const id of visits){
  const controls=await p.evaluate(async id=>(await api("paired",{id})).rows.map(t=>t.method),id);
  assert(controls.includes("WALL-J")&&controls.includes("WALL-K"),JSON.stringify(controls));
 }
 await p.goto(root);await p.waitForFunction(()=>token);
 await p.selectOption("#scenario","P3");await p.selectOption("#method","WALL-JC");
 assert(await p.isDisabled("#run"));await p.selectOption("#profile","unknown_mount");
 await p.fill("#seed","994101");await p.dispatchEvent("#seed","change");
 const c=await personal("WALL-JC");assert(c[1]);
 assert.match(await txt("wallEstimate"),/独立标定/);
 await p.selectOption("#profile","d3");assert(await p.isDisabled("#run"));
 await p.selectOption("#method","WALL-K");assert(await p.isDisabled("#run"));
 const d=await personal("WALL-J");assert(d[1]);
 await p.goto(root+"?local="+visits[0]);
 await p.waitForFunction(()=>replay?.anticipation?.length&&replay.method==="WALL-K",null,{timeout:26000});
 await p.click("#three");await p.waitForTimeout(480);await shot("k3d")
}
