/* Verify the submitted yaw path on screen, including the sign at a half turn. */
module.exports=async({p,root,shot,assert,visits})=>{
 const metrics=async()=>p.evaluate(()=>{
   stop();seek(.87);
   return {rollup:[replay.method,replay.metrics.failure,replay.metrics.released],mode:replay.sealed?.motion,
     actual:smooth.actual.at(-1)/D,ref:smooth.reference.at(-1)/D,
     min:Math.min(...smooth.reference)/D,max:Math.max(...smooth.reference)/D,
     unsigned:smooth.reference.reduce((z,a,k)=>Math.max(z,Math.abs(a-replay.series[k][4])),0),
     jump:smooth.actual.slice(1).reduce((z,a,k)=>Math.max(z,Math.abs(a-smooth.actual[k])),0),
     id:replay.personal,ok:replay.metrics.ok,hand:replay.metrics.turns.map(t=>t.actual_deg),
     reason:replay.diagnosis};
 });
 for(const [key,state,law] of [["P10_1581003__fresh_flow__1589701__J","success","WALL-X17J"],
        ["P10_1461001__fresh_ride__1469701__B","success","WALL-X17B"],
        ["P10_1341102__fresh_wheel__1349701__A__range17","wall_lost","WALL-X17A"],
        ["P10_1341102__fresh_wheel__1349701__W__range20","success","WALL-X20W"],
        ["P10_1213209__fresh_tour__1219701__F","time_reserve","WALL-X17F"]]){
   await p.goto(root+"?trial="+key+"&at=24.0");
   await p.waitForFunction(k=>replay?.study===k&&smooth?.directed,key,{timeout:180000});
   assert(await p.evaluate(()=>Math.abs(frame().time-24)<.021));
   const z=await metrics();
   console.log(key,z.rollup,z.ref.toFixed(3),z.actual.toFixed(3));
   assert.deepEqual(z.rollup,[law,state,true]);
   assert(z.unsigned<1.e-10&&z.jump<.02);
   assert(await p.isDisabled("#run"));
   assert.equal(await p.getAttribute("#goReplay","href"),"/?draw="+key);
   if(state==="success")assert(Math.abs(z.ref-z.actual)<3.1);
   if(key.startsWith("P10_1581003")){
     assert(z.max>190&&z.max<200&&z.ref>64&&z.ref<72);
     await p.click("#three");await p.waitForTimeout(300);await shot("cw");
     await p.goto(new URL(await p.getAttribute("#goReplay","href"),root).href);
     await p.waitForFunction(()=>plan?.wheelPlan&&!replay&&$("method").value==="WALL-X17J",null,{timeout:140000});
     assert.equal(await p.inputValue("#seed"),"1589701")
   }
 }
 for(const degrees of [360,-360]){
    await p.goto(root+"?case=P1&studio=1");
    await p.waitForFunction(()=>token&&raw?.id==="P1"&&plan?.corners&&!replay,null,{timeout:95000});
    await p.locator("#points .turn").first().click();
    await p.fill("#turnAngle",String(degrees));await p.click("#setTurn");
    await p.waitForFunction(d=>raw.spins[0]?.delta_deg===d&&!dirty&&!loading&&(err||plan?.corners),degrees,{timeout:105000});
    const error=await p.evaluate(()=>err);
    assert(!error,JSON.stringify(error));
    await p.click("#run");
    await p.waitForFunction(()=>!loading&&(err||replay?.personal&&smooth?.directed),null,{timeout:220000});
    assert(await p.evaluate(()=>!err),JSON.stringify(await p.evaluate(()=>err)));
    const z=await metrics();visits.push(z.id);
    console.log(z.id,degrees,z.rollup,z.hand,z.ref,z.actual);
    assert(z.ok&&z.rollup[2]&&z.unsigned<1.e-10&&z.jump<.02);
    assert(Math.abs(z.ref-z.actual)<3.1);
    assert(degrees>0?z.max>359:z.min< -359);
    assert(Math.abs(z.hand.reduce((u,v)=>u+v,0)-degrees)<6.1);
    await shot("full"+degrees);
 }
 for(const suffix of ["fake","..%2F..%2Ffoo"]){
   const code=await p.evaluate(async t=>(await fetch("/api/trial/P10_1581003__fresh_flow__1589701__"+t)).status,suffix);
   assert.equal(code,404);
 }
};
