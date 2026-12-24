const {chromium}=require("playwright"),fs=require("fs"),path=require("path"),{pathToFileURL}=require("url"),assert=require("assert").strict;
const root=path.resolve(__dirname,".."), dir=path.join(root,"work","ui");fs.mkdirSync(dir,{recursive:true});
const offline=process.argv.includes("file");
(async()=>{
 const b=await chromium.launch({channel:"msedge",headless:true});
 try{
 const page=await b.newPage({viewport:{width:1450,height:940},acceptDownloads:true});
 const errors=[],warnings=[];
 page.on("pageerror",e=>errors.push(e.message));
 page.on("console",a=>{if(a.type()==="error")warnings.push(a.text().slice(0,130))});
 const snap=async label=>page.screenshot({path:path.join(dir,label+".png"),timeout:10000});
 const url=offline?pathToFileURL(path.join(root,"analysis.html")).href:"http://127.0.0.1:8765/analysis.html";
 await page.goto(url,{waitUntil:"load"});
 const loc=id=>page.locator("#"+id);
 if(!offline)await page.waitForSelector("#connection.live",{timeout:6000});
 console.log("dashboard",await loc("count").innerText(),await page.locator(".bar").count());
 assert.equal(await page.locator(".bar").count(),11);await snap("dashboard");
 await loc("scene").selectOption("P4");await loc("method").selectOption("P41003");
 await loc("failure").selectOption("failed");assert.equal(await loc("count").innerText(),"10 条");
 await loc("metric").selectOption("time");
 await page.locator("#table tbody button").first().click();await page.waitForSelector("dialog#detail[open]");
 assert.equal(await page.locator("#matched tbody tr").count(),11);
 if(!offline){
 await page.waitForFunction(()=>document.querySelector("#compareText").textContent.includes("速度"),null,{timeout:15000});
 await loc("play").click();await page.waitForTimeout(600);await loc("play").click();
 console.log((await loc("compareText").innerText()).substring(0,180));await snap("pair")
 }
 await loc("close").click();const get=page.waitForEvent("download",{timeout:8000});await loc("csv").click();
 const csv=await get;assert.equal(fs.readFileSync(await csv.path(),"utf8").split("\r\n").length,11);
 await loc("reset").click();await page.locator(".film").first().click();
 await page.waitForFunction(()=>document.getElementById("player").currentTime>0.2,null,{timeout:8000});await loc("stop").click();
 for(const width of [1280,960,768,390]){
  await page.setViewportSize({width,height:820});await page.waitForTimeout(100);
  const sw=await page.evaluate(()=>document.documentElement.scrollWidth);console.log(width,sw);assert.ok(sw<=width+1)
 }
 await snap("dashboard_mobile");
 if(process.argv.includes("full")){
  for(const [stage,count] of Object.entries({regression:870,sensing:160,stress:2040,nominal:2640})){
   await loc("stage").selectOption(stage);assert.equal(await loc("count").innerText(),count+" 条")
  }
  assert.equal(await page.locator(".film").count(),10)
 }
 console.log("done",errors,warnings);
 assert.ok(!errors.length&&!warnings.length);
 fs.writeFileSync(path.join(dir,offline?"analysis_file.json":"analysis_live.json"),JSON.stringify({url,errors,warnings,passed:true}))
 }finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
