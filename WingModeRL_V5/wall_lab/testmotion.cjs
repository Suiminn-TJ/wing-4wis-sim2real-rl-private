/* Protocol independent. Check each displayed row against the bundled records on file: and http:. */
module.exports=async({p,file,txt,shot,assert})=>{
 const rows=async id=>p.locator("#"+id+" tr").count();
 const change=async(id,val)=>p.selectOption("#"+id,String(val));
 const visible=async id=>p.isVisible("#"+id);
 const names=await p.evaluate(()=>Object.keys(MOTION).filter(k=>MOTION[k]));
 assert(await visible("servo")&&await visible("latency"));
 assert.match(await txt("servoText"),/224 帧，219 帧/);
 const t0=await p.inputValue("#servoTime");
 await p.click("#servoNext");
 assert.notEqual(await p.inputValue("#servoTime"),t0);
 await p.click("#servoPrev");
 assert.equal(await p.inputValue("#servoTime"),t0);
 await p.locator("#servoGraph").click({position:{x:120,y:90}});
 assert.notEqual(await p.inputValue("#servoTime"),t0);
 await p.locator("#servoTime").press("Home");
 assert.equal(await p.inputValue("#servoTime"),"0");
 assert((await txt("servoStats")).includes(await p.evaluate(()=>MOTION.servo.rows[0].t.toFixed(2)+" s")));
 await p.click("#servoNext");
 await p.locator("#servo").evaluate(x=>x.scrollIntoView({block:"start"}));await shot("wheels");
 await change("delayRoute","P10_1213209__X17W");await change("delayValue",60);
 assert.equal(await rows("delayRows"),7);
 assert.match(await txt("delayRows"),/3 \/ 5/);
 assert.match(await txt("delayDiff"),/相对标称/);
 await change("delayRoute","P10_1213209__X17A");
 assert.match(await txt("delayDiff"),/没有共同通过/);
 const match=await p.evaluate(()=>{
   const bind=(i,v)=>{const e=document.getElementById(i);e.value=v;e.dispatchEvent(new Event("change"))};
   const result=[];
   for(const id of Object.keys(MOTION.delay.starts)){
     bind("delayRoute",id);
     for(const s of Object.keys(MOTION.delay.starts[id])){
       bind("delaySeed",s);
       if(document.querySelectorAll("#delayTrial tr").length!==7)throw Error(s);
     }
     for(const d of MOTION.delay.groups.filter(x=>x.scene+"__"+x.method===id)){
       bind("delayValue",d.ms);
       const cells=document.querySelectorAll("#delayRows .active td");
       if(+cells[0].textContent!==d.ms||cells[1].textContent!==d.passed+" / "+d.n)throw Error(id);
       result.push(id);
     }
   }
   return result.length;
 });
 assert.equal(match,names.includes("cross")?70:49);
 if(names.includes("ride")||names.includes("flow")){
    for(const kind of ["ride","flow"].filter(k=>names.includes(k))){
      await change("rideStudy",kind);
      const checks=await p.evaluate(k=>{
        const src=MOTION[k],el=id=>document.getElementById(id);
        const set=(id,v)=>{el(id).value=v;el(id).dispatchEvent(new Event("change"))};
        let count=0;
        for(const stage of Object.keys(src.starts)){
          set("rideGroup",stage);
          for(const v of src.paired.filter(x=>x.scope===stage&&x.metric==="ok")){
            set("rideCompare",v.a+"-"+v.b);
            const txt=el("rideSummary").textContent;
            if(!txt.includes("新增通过 "+v.a_only+"，损失 "+v.b_only+"，共同通过 "+v.both+" / "+v.pairs))throw Error(txt);
            if(el("rideQuality").children.length<4)throw Error(stage);
            count++;
          }
          for(const r of Object.keys(src.starts[stage])){
            set("rideRoute",r);
            const seed=Object.keys(src.starts[stage][r]).at(-1);
            set("rideSeed",seed);
            if(el("rideRuns").children.length!==Object.keys(src.starts[stage][r][seed]).length)throw Error(r);
          }
        }
        return count;
      },kind);
      assert(checks>15);
    }
    await change("rideGroup","fresh_tour");await change("rideRoute","P10_1213209");
    await change("rideSeed","1219702");
    assert.equal(await p.locator("#rideRuns a[href*='draw=']").count(),file?0:await rows("rideRuns"));
    if(!file)assert(await p.locator("#rideRuns a[href*='trial=']").count()>0);
    await p.locator("#ride").evaluate(x=>x.scrollIntoView({block:"start"}));await shot("ride");
 }
 if(names.includes("cross")){
   await change("delayRoute","P10_1213209__X17J");
   await change("delayValue","80");assert.match(await txt("delayRows"),/3 \/ 5/);
   assert.equal(await rows("crossRows"),4);
   for(const pair of ["3,3","-3,3","3,-3","-3,-3"]){
     await change("crossPair",pair);await change("crossArm","A");
     await change("crossSeed",1649710);await change("crossArm","J");
     assert.equal(await rows("crossTrial"),4);
     assert.match(await txt("crossHint"),/95%/);
   }
   await p.locator("#crossed").evaluate(x=>x.scrollIntoView({block:"start"}));await shot("cross");
 }
 if(names.includes("ranges")){
    await change("scanSet","fresh_wheel");await change("scanPath","P10_1341102");
    await change("scanStart",1349701);await change("scanLaw","A");
    assert.equal(await rows("scanTrial"),4);
    assert.match(await txt("scanTrial"),/更新成功/);assert.match(await txt("scanCaption"),/一圈扫描/);
    await p.locator("#returnLimit").evaluate(x=>x.scrollIntoView({block:"start"}));await shot("range");
    await change("scanSet","fresh_flow");await change("scanLaw","J");
    assert.equal(await rows("scanTrial"),2);assert(await visible("rangeCI"));
    for(const value of await p.locator("#scanDiff option").evaluateAll(a=>a.map(x=>x.value)))await change("scanDiff",value);
 }
 for(const id of ["servo","latency","ride","crossed","returnLimit"]){
   if(await visible(id))assert.doesNotMatch(await txt(id),/undefined|NaN|Infinity/);
 }
 console.log("motion",names,match);
};
