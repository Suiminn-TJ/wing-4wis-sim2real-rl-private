/* Desktop smoke for the opt-in loopback lab. Run with 'file' for local-only replay. */
const {chromium}=require("playwright"),fs=require("fs"),path=require("path"),assert=require("assert").strict;
const {pathToFileURL}=require("url");
const file=process.argv.includes("file"),run=process.argv.includes("run"),extra=process.argv.includes("extra");
const prefix="http://127.0.0.1:8766/";
const url=file?pathToFileURL(path.join(__dirname,"analysis.html")).href:prefix+"yaw_lab/analysis.html";
const tmp=path.join(__dirname,"scratch");fs.mkdirSync(tmp,{recursive:true});
(async()=>{
 const b=await chromium.launch({channel:"msedge",headless:true,args:["--enable-unsafe-swiftshader","--disable-background-timer-throttling"]});
 const errors=[],visits=[];
 try{
  const p=await b.newPage({viewport:{width:1440,height:1010}});
  const txt=id=>p.locator("#"+id).innerText({timeout:1800});
  const shot=async(name,fullPage=false)=>p.screenshot({path:path.join(tmp,(file?"file_":"live_")+name+".png"),fullPage});
  p.on("pageerror",e=>{console.log("pageError",String(e).slice(0,260),e.stack.slice(0,390));errors.push(e.message)});
  p.on("console",m=>{if(m.type()==="error")console.log("console",m.text().slice(0,130))});
  p.on("response",r=>{if(r.status()>=400)console.log("http",r.status(),r.url().slice(0,140))});
  try{
   await p.goto(url,{waitUntil:"load"});await p.waitForTimeout(350);
   assert.equal(await p.locator("#error").isVisible(),false,await txt("error"));
   assert.equal(await p.locator("#plots canvas").count(),7);
   assert.equal(await p.locator("#list tbody tr").count(),26);
   assert.equal(await p.locator("#groups tbody tr").count()>=6,true);
   console.log(await txt("stamp"),await txt("name"),await txt("cause"));
   await shot("first");await shot("long",true);
   await p.locator("#plots canvas").first().hover({position:{x:130,y:25}});
   const t=await txt("current");await p.click("#play");await p.waitForTimeout(230);await p.click("#play");
   assert.notEqual(t,await txt("current"));
   for(const win of ["stop","exit","end","entry","near","all","limit"]){
    await p.selectOption("#win",win);assert.equal(await p.locator("#win").inputValue(),win);
   }
   for(const method of ["A","B","C","Cdir","smooth","Ccmd","F"])await p.selectOption("#method",method);
   await p.selectOption("#route","T7A");await p.waitForFunction(()=>document.querySelector("#name").textContent.includes("T7A"));
   await p.selectOption("#seed","731002");await p.waitForFunction(()=>document.querySelector("#name").textContent.includes("731002"));
   await p.selectOption("#method","Ccmd");assert.match(await txt("cause"),/25 拍/);await shot("tight");
   await p.uncheck("#failed");assert.equal(await p.locator("#list tbody tr").count(),30);
   assert.match(await txt("libTotal"),/条独立记录/);
   await p.check("#miss");await p.uncheck("#miss");
   await p.selectOption("#cohort","unseen");await p.selectOption("#chooseScene","P10_936503");await p.selectOption("#chooseSeed","986102");
   assert.match(await txt("explain"),/拦截/);
   await p.evaluate(()=>window.scrollTo({top:0,behavior:"instant"}));
   if(file){
    const checked=await p.evaluate(async()=>{
     let tested=0;
     for(const x of base){
      select(x);
      for(let k=0;k<100&&!lanes.length;k++)await new Promise(res=>setTimeout(res,40));
      if(lanes.length!==2)throw Error("cannot open "+x.tag);
      for(const method of Object.keys(archive.get(currentKey).lanes)){
       const item=archive.get(currentKey).lanes[method];
       if(!item.end||!item.data.t.length||Math.abs(item.end-item.data.t.at(-1)/1000)>.001)throw Error(x.tag);
       tested++
      }
     }
     return tested
    });
    assert.equal(checked,240);console.log("trace packages",checked)
   }
   await p.selectOption("#route","P1");await p.selectOption("#seed","810001");await p.selectOption("#method","F");
   await p.waitForFunction(()=>document.querySelector("#name").textContent.includes("810001"));
   for(const width of [390,768,1280]){
    await p.setViewportSize({width,height:880});await p.waitForTimeout(140);
    const ext=await p.evaluate(()=>[innerWidth,document.documentElement.scrollWidth]);
    assert.equal(ext[0],ext[1]);if(width===390)await shot("phone");
   }
   if(!file){
    await p.goto(await p.locator("#viewB").evaluate(e=>e.href));
    await p.waitForTimeout(1600);console.log("desk",await txt("connection"),await txt("status"),await txt("estimator"));
    await p.waitForFunction(()=>typeof replay!=="undefined"&&replay?.alignment?.observer?.variant==="F",{},{timeout:18000});
    await p.click("#three");await p.waitForTimeout(450);await shot("replay");await p.click("#three");
    await p.locator("#slider").fill("720");assert.match(await txt("estimator"),/估计偏差/);
    assert.match(await p.locator("#goReplay").getAttribute("href"),/yaw_lab\/analysis/);
    await p.goto(prefix+"?trial=P10_936503__session3__986102__Fwarm");
    await p.waitForFunction(()=>replay?.alignment?.observer?.variant==="Fwarm",null,{timeout:20000});
    assert.match(await txt("estimator"),/拦截/);
    assert.equal(await p.locator("#run").isDisabled(),true);
    await p.selectOption("#profile","yaw_deg_3");
    await p.waitForFunction(()=>!document.querySelector("#run").disabled);
    if(extra){
     const endpoints=["P1__late_fix__986101__S","P1__over_age__986101__F","P1__D2p__810001__base","P10_957400__new3__991401__S","P10_957400__new3__991401__F","P1__rotated_map__986101__F"];
     for(const key of endpoints){
       const result=await p.evaluate(async k=>{const u=await api("trial/"+k);return [u.replay.scene,u.replay.series.length,u.replay.metrics.failure]},key);
       console.log("replay",key,result);assert(result[1]>0)
     }
    }
    if(run){
     for(const [route,method] of [["P3","YAW-Fwarm"],["P3","V5-OMNI"],["P3","YAW-F"],["P1","YAW-S"]]){
      await p.selectOption("#scenario",route);await p.selectOption("#profile",method==="YAW-S"?"yaw3_pose80":"yaw_deg_3");await p.selectOption("#method",method);
      await p.fill("#seed","810001");await p.locator("#seed").blur();
      await p.click("#run");await p.waitForFunction(()=>replay?.personal||(!loading&&!!document.querySelector("#status").innerText.match(/失败|错误/)),null,{timeout:110000});
      console.log("run",method,(await txt("status")).slice(0,95),await txt("estimator"));
      const info=await p.evaluate(()=>[replay?.personal,replay?.alignment?.observer?.variant,replay?.metrics?.ok,replay?.method]);
      console.log(info);assert(info[0]);visits.push(info[0]);assert.equal(info[3],method);
      if(method==="YAW-Fwarm"||method==="YAW-S")assert(info[2]);
     }
     await shot("localrun");
     const past=await p.evaluate(async()=>[await api("history",{}),await api("paired",{id:replay.personal})]);
     console.log("history",JSON.stringify(past).slice(0,180));
     const controls=await p.evaluate(async id=>(await api("paired",{id})).rows.map(t=>t.method),visits[0]);
     assert.deepEqual(controls.sort(),["V5-OMNI","YAW-F","YAW-Fwarm"]);
     await p.goto(prefix+"?local="+visits[0]);
     await p.waitForFunction(()=>replay?.alignment?.observer?.variant==="Fwarm",null,{timeout:22000});
     console.log("recalled",await txt("estimator"))
    }
   }
  }catch(e){console.log("error",e.message.slice(0,320));await shot("err");throw e}
  assert.deepEqual(errors,[]);console.log("PASS",file?"offline":"loopback",visits)
 }finally{await b.close()}
})().catch(e=>{console.error(String(e.stack).slice(0,500));process.exitCode=1})
