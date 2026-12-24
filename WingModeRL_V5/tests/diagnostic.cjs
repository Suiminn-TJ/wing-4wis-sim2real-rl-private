const {chromium}=require("playwright"),fs=require("fs"),path=require("path"),assert=require("assert").strict;
const dir=path.resolve(__dirname,"../work/ui");fs.mkdirSync(dir,{recursive:true});
(async()=>{
 const browser=await chromium.launch({channel:"msedge",headless:true});
 try{
  const p=await browser.newPage({viewport:{width:1450,height:968}}),errors=[];
  p.on("pageerror",e=>errors.push(e.message));
  const report="http://127.0.0.1:8765/analysis.html";
  await p.goto(report);await p.waitForSelector("#probe:visible");
  await p.selectOption("#probeCase","P8");await p.selectOption("#probeFault","blank_scan");await p.selectOption("#probeMethod","V5-OPT");
  await p.selectOption("#probeSeed","810005");await p.click("#loadFault");
  await p.waitForSelector("#faultBand:visible");
  assert.equal(await p.evaluate(()=>replay.profile),"blank_scan");assert.equal(await p.inputValue("#profile"),"D3");
  assert.equal(await p.evaluate(()=>replay.scene),"P8");
  assert.equal(await p.evaluate(()=>$("feedback").open),true);
  await p.evaluate(()=>seek(1));assert.match(await p.innerText("#faultBand"),/已确认停稳交权/);
  assert.match(await p.innerText("#authority"),/自动未持权/);
  await p.evaluate(()=>seek(21.22/replay.metrics.elapsed_s));
  await p.locator("#posePanel").scrollIntoViewIfNeeded();await p.screenshot({path:path.join(dir,"fault.png")});
  console.log(await p.innerText("#faultBand"),await p.innerText("#cursorDiff"));
  await p.goto(report);await p.waitForSelector("#probe:visible");await p.click("#offsetCase");
  await p.waitForSelector("#posePanel:visible");await p.waitForFunction(()=>typeof replay!=="undefined"&&replay?.profile==="position_mm_50");
  assert.equal(await p.evaluate(()=>replay.seed),810003);
  assert.equal(await p.evaluate(()=>$("estimate").checked),true);
  await p.evaluate(()=>seek(1));
  assert.match(await p.innerText("#authority"),/自动持权/);
  assert.match(await p.innerText("#cursorDiff"),/引导段 8 .*真值引导段 1/);
  await p.locator("#posePanel").scrollIntoViewIfNeeded();await p.screenshot({path:path.join(dir,"position.png")});
  console.log(await p.innerText("#poseOffset"),await p.innerText("#cursorDiff"));
  await p.click("#three");await p.waitForTimeout(400);await p.click("#three");
  const denies=await p.evaluate(async()=>[
    (await fetch("/api/history",{method:"POST",body:"{}"})).status,
    (await fetch("/personal")).status,(await fetch("/api/replay/unlisted")).status,
    (await fetch("/api/recall",{method:"POST",headers:{"X-Wing":token},body:JSON.stringify({id:"../results"})})).status
  ]);
  assert.deepEqual(denies,[403,404,404,400]);assert.deepEqual(errors,[]);
  fs.writeFileSync(path.join(dir,"diagnostic.json"),JSON.stringify({errors,denies,checked:["blank_scan","release","P4_position","measured_xy","double_view"]},null,2))
 }finally{await browser.close()}
})().catch(e=>{console.error(e.stack);process.exitCode=1});
