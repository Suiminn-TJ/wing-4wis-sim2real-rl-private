/* Local UI smoke, no external services. NODE_PATH must contain playwright. */
const {chromium}=require("playwright"),fs=require("fs"),path=require("path"),{pathToFileURL}=require("url"),assert=require("assert").strict;
const base=path.resolve(__dirname,".."), testdir=path.join(base,"work","ui");fs.mkdirSync(testdir,{recursive:true});
const flags=new Set(process.argv.slice(2)),off=flags.has("file");
const url=off?pathToFileURL(path.join(base,"index.html")).href:"http://127.0.0.1:8765/";
(async()=>{
 const b=await chromium.launch({channel:"msedge",headless:true,args:["--enable-unsafe-swiftshader","--disable-background-timer-throttling"]});
 try{
 const page=await b.newPage({viewport:{width:1500,height:940},acceptDownloads:true});
 const notes=[],errors=[];page.on("pageerror",e=>{console.log("pageError",String(e).slice(0,250));errors.push(e.message)});
 page.on("console",m=>{if(m.type()==="error")console.log("console",m.text().slice(0,160))});
 const shot=async s=>page.screenshot({path:path.join(testdir,(off?"offline_":"")+s+".png"),fullPage:true,timeout:20000});
 const get=async s=>page.locator("#"+s).innerText();
 const dims=async()=>page.evaluate(()=>[innerWidth,document.documentElement.scrollWidth,document.documentElement.scrollHeight]);
 const click=async id=>page.locator("#"+id).click({timeout:6000});
 await page.goto(url,{waitUntil:"load",timeout:22000});
 await page.waitForTimeout(450);
 console.log("start",await get("sceneCode"),await get("status"),await get("connection"),await dims());
 await shot("studio");
 if(!off)await page.waitForFunction(()=>document.querySelector("#connection").classList.contains("live"),null,{timeout:8000});
 assert((await get("sceneCode")).includes("P1"));
 assert((await get("status")).includes("通过"));
 await click("three");await page.waitForTimeout(400);await shot("orbit");
 console.log("3D",await page.locator("#orbit").isVisible(),await page.evaluate(()=>{let g=document.getElementById("orbit").getContext("webgl2");if(!g)return "n/a";
 let p=new Uint8Array(g.drawingBufferWidth*g.drawingBufferHeight*4);g.readPixels(0,0,g.drawingBufferWidth,g.drawingBufferHeight,g.RGBA,g.UNSIGNED_BYTE,p);return new Set(p).size}));
 assert(await page.locator("#orbit").isVisible());
 await click("play");await page.waitForTimeout(600);await click("play");await click("three");
 await page.selectOption("#scenario","X1");
 assert((await get("angleMap")).includes("-115.0°"));assert.equal(await page.inputValue("#seed"),"902101");
 await page.evaluate(()=>seek(.62));console.log("device",await get("deviceReading"));
 assert(Math.abs(await page.evaluate(()=>norm(frame().yaw+raw.device_yaw_deg*D)/D+90))<.01);
 await shot("device");await click("three");await page.waitForTimeout(200);await shot("device3d");await click("three");notes.push("device-replay");
 await click("boundCaption");await page.fill("#angleBound","1.5");await page.fill("#mountBound","2");
 assert.match(await get("taskBudget"),/设备朝向.*-0.50°/);assert.match(await get("boundCaption"),/任务余量不足/);
 await shot("uncertainty");await page.fill("#angleBound","0");await click("boundCaption");
 await page.selectOption("#scenario","T7A");
 assert.equal(await page.locator("#mountRow").isVisible(),false);
 assert.equal(await page.evaluate(()=>Reserve.taskBudget({arrows:[{axis:"body",yaw0:0,yaw1:Math.PI/2,start:0,end:1,tol:3}],lengths:[0]},50,1,25).least.left),-2.5);
 notes.push("angle-budget");
 const saved=await page.evaluate(()=>JSON.stringify([raw,replay.trace_sha]));
 await click("boundCaption");assert.match(await get("boundCaption"),/14.75/);
 await page.fill("#positionBound","30");assert.match(await get("boundCaption"),/-15.25/);
 assert.match(await get("boundOutput"),/余量不足/);await shot("bounds");
 await page.fill("#angleBound","3");assert.match(await get("boundOutput"),/16.76/);
 await page.fill("#positionBound","0");await page.fill("#angleBound","0");await click("boundCaption");
 assert.equal(await page.evaluate(()=>JSON.stringify([raw,replay.trace_sha])),saved);notes.push("reserve");
 await page.selectOption("#scenario","P11_spin");assert((await get("status")).includes("没有通过"));await shot("reject");
 await page.selectOption("#scenario","P8");
 await shot("pivot");
 for(const w of [1280,1024,768,390]){
  await page.setViewportSize({width:w,height:w===390?844:850});await page.waitForTimeout(240);let z=await dims();console.log("screen",z);assert(z[1]<=z[0]+1);if(w===390)await shot("mobile")
 }
 await page.setViewportSize({width:1500,height:940});
 await page.selectOption("#scenario","P1");
 await click("fresh");
 const map=page.locator("#map");
 const mp=async (x,y)=>{const a=await map.boundingBox(),p=await page.evaluate(p=>project(p),[x,y]);return [a.x+p[0],a.y+p[1]]};
 let u=await mp(0,0),v=await mp(5.2,0);
 await page.mouse.click(...u);await page.keyboard.down("Shift");await page.mouse.click(...v);await page.keyboard.up("Shift");await page.keyboard.press("Escape");
 await page.fill("#lo","2.3");await page.fill("#hi","4.2");await page.locator('[data-tool="arrow"]').click();
 let m=await mp(3.2,0);await page.mouse.move(...m);await page.mouse.down();await page.mouse.move(m[0],m[1]+70,{steps:8});await page.mouse.up();
 let task=await page.evaluate(()=>JSON.parse(JSON.stringify(raw)));
 console.log("draw",task.path,task.heading_constraints);
 assert.equal(task.path.length,2);assert.equal(task.heading_constraints.length,1);assert(Math.abs(task.heading_constraints[0].angle_deg+90)<2);
 await click("undo");assert.equal(await page.evaluate(()=>raw.heading_constraints.length),0);
 await click("redo");
 const dl=page.waitForEvent("download");await click("export");let file=await dl;await file.saveAs(path.join(testdir,"own.json"));
 await page.locator("#file").setInputFiles(path.join(testdir,"own.json"));await page.waitForTimeout(500);await shot("drawing");
 if(!off){
  await click("check");await page.waitForFunction(()=>document.querySelector("#status").innerText.includes("包络通过"),null,{timeout:8000});
  if(flags.has("run")){
   await click("run");await page.waitForFunction(()=>!document.querySelector("#run").disabled,null,{timeout:140000});
   console.log("custom",await get("status"));assert((await get("status")).includes("通过独立验收"));await shot("custom");
   console.log("measured",await page.evaluate(()=>[replay.stamp,replay.metrics.max_constraint_deg,replay.metrics.elapsed_s]));
   const key=await page.evaluate(()=>replay.trace_sha);
   await page.reload();await page.waitForSelector("#recent:visible");await click("recent");
   await page.locator(".historyList button").first().click();
   await page.waitForFunction(v=>replay?.trace_sha===v,key,{timeout:12000});
   assert.equal(await page.evaluate(()=>raw.heading_constraints.length),1);
   assert.equal(await page.evaluate(()=>replay.profile),"D2");
   if(flags.has("pair")){
    const first=await page.evaluate(()=>replay.personal);
    await page.selectOption("#method","V5-OPT");await click("run");
    await page.waitForFunction(k=>replay?.personal&&replay.personal!==k&&!document.querySelector("#run").disabled,first,{timeout:90000});
    const second=await page.evaluate(()=>replay.personal);
    console.log("paired personal",first,second);
    const url=await page.locator("#goReplay").getAttribute("href");
    const pair=await b.newPage({viewport:{width:1430,height:890}});
    pair.on("pageerror",e=>errors.push(e.message));
    await pair.goto(new URL(url,page.url()).href);
    await pair.waitForFunction(()=>document.querySelector("#compareText").textContent.includes("速度"),null,{timeout:12000});
    const paired=await pair.evaluate(()=>records.map(r=>[r.r.method,r.r.tag]));
    assert.deepEqual(paired,[["V5-OPT",second],["V5-OMNI",first]]);
    assert.equal(await pair.locator("#count").innerText(),"2640 条");
    await pair.screenshot({path:path.join(testdir,"own_pair.png")});
    await pair.locator("#matched a").last().click();
    await pair.waitForURL("**/index.html?local="+first,{waitUntil:"load",timeout:12000});
    await pair.waitForFunction(k=>typeof replay!=="undefined"&&replay?.personal===k,first,{timeout:12000});
    assert.equal(await pair.evaluate(()=>replay.trace_sha),key);await pair.close();
    notes.push("personal-pair","personal-direct-link")
   }
   await click("undo");
   assert.equal(await page.evaluate(()=>raw.path[1][0]),10);notes.push("recent-reopen")
  }
 }
 await page.selectOption("#scenario","P5");await page.selectOption("#segment","1");await page.selectOption("#axis","device");await page.fill("#offset","20");await click("apply");
 assert.equal(await page.evaluate(()=>raw.device_yaw_deg),20);
 await page.locator(".turn").nth(1).click();await page.fill("#turnAngle","-180");await click("setTurn");
 assert.equal(await page.evaluate(()=>raw.spins[0].delta_deg),-180);
 await page.selectOption("#scenario","P1");await page.selectOption("#axis","device");await click("apply");assert((await get("toast")).includes("安装角度"));
 await page.selectOption("#scenario","P8");await page.locator("#zoneChecks button").last().click();
 assert.equal(await page.locator("#segment").inputValue(),"3");
 await page.locator("#feedback summary").click();await click("following");await page.waitForTimeout(200);
 const t1=await get("clock");await click("previous");assert.notEqual(await get("clock"),t1);
 assert((await get("intent")).includes("请求"));assert((await get("d0")).length>0);await shot("telemetry");
 const bad={name:"input.json",mimeType:"application/json",buffer:Buffer.from('{"path":[[0,0],[1,2]],"map":{"free_rects":[[0,1]]}}')};
 await page.locator("#file").setInputFiles(bad);await page.waitForTimeout(150);assert.equal(await page.evaluate(()=>raw.id),"P8");
 if(!off){
  await page.locator("#file").setInputFiles(path.join(base,"examples","needs_turn.json"));
  await page.waitForSelector("#acceptSpin:visible",{timeout:12000});
  const before=await page.evaluate(()=>JSON.stringify([raw.path,raw.heading_constraints]));
  await click("acceptSpin");await page.waitForFunction(()=>document.querySelector("#status").innerText.includes("包络通过"),null,{timeout:12000});
  assert.equal(await page.evaluate(()=>raw.spins[0].delta_deg),-90);
  assert.equal(before,await page.evaluate(()=>JSON.stringify([raw.path,raw.heading_constraints])));
  await page.selectOption("#scenario","P1");await page.locator("#file").setInputFiles(path.join(base,"examples","SE2.csv"));
  await page.waitForFunction(()=>raw.path.length===3&&raw.spins.length===1,null,{timeout:10000});
  assert.equal(await page.evaluate(()=>raw.spins[0].delta_deg),-180);
  await page.selectOption("#scenario","T10_681039");
  await click("check");await page.waitForSelector("#reserveWarning:visible",{timeout:12000});
  assert((await get("reserveWarning")).includes("269 mm"));
  notes.push("safe-spin","SE2","guard-warning")
 }
 notes.push("telemetry","import-validation","steps");
 notes.push("editor","yaw","range","undo","export","import","spin","device","3d","mobile");
 assert.deepEqual(errors,[]);
 fs.writeFileSync(path.join(testdir,(off?"offline":"live")+".json"),JSON.stringify({url,notes,errors},null,2));
 console.log("OK",notes.join(","))
 }finally{await b.close()}
})().catch(e=>{console.error(e.stack);process.exitCode=1});
