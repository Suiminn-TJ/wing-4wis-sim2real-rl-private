/* Offline and live links, figures and mobile width. No external URLs. */
const {chromium}=require("playwright"),fs=require("fs"),path=require("path"),{pathToFileURL}=require("url"),assert=require("assert").strict;
const root=path.resolve(__dirname,".."),dir=path.join(root,"work","ui"),offline=process.argv.includes("file");
fs.mkdirSync(dir,{recursive:true});
(async()=>{
 const b=await chromium.launch({channel:"msedge",headless:true});
 try{
  const p=await b.newPage({viewport:{width:1420,height:940}});
  const errors=[];
  p.on("pageerror",e=>errors.push(e.message));p.on("response",r=>{if(r.status()>=400)errors.push(r.url())});
  await p.goto(offline?pathToFileURL(path.join(root,"report.html")).href:"http://127.0.0.1:8765/report.html");
  const tables=await p.locator("article table").count(),images=await p.locator("article img").count();
  assert.equal(tables,4);assert.equal(images,11);
  const article=await p.innerText("article");assert.match(article,/5,710/);assert.match(article,/240\/240/);
  assert(!/\{(?:\w+)\}|[Nn]a[Nn]\b|inf\b/.test(article));
  await p.evaluate(()=>document.querySelectorAll("article img").forEach(e=>e.loading="eager"));
  await p.waitForFunction(()=>Array.from(document.querySelectorAll("article img")).every(e=>e.naturalWidth>=1600));
  const hrefs=await p.locator("article a").evaluateAll(es=>es.map(e=>e.getAttribute("href")));
  for(const url of hrefs){
   const local=decodeURIComponent(url.split("?")[0]);assert(fs.existsSync(path.join(root,local)),url);
   if(!offline){
    const res=await p.request.get("http://127.0.0.1:8765/"+url,{headers:{Range:"bytes=0-24"}});
    assert(res.ok(),url+" "+res.status());await res.dispose()
   }
  }
  if(!offline)await p.screenshot({path:path.join(dir,"report.png")});
  for(const width of [1240,920,768,390]){
   await p.setViewportSize({width,height:850});const sw=await p.evaluate(()=>document.documentElement.scrollWidth);
   assert(sw<=width+1,"overflow "+width+"/"+sw)
  }
  assert.deepEqual(errors,[]);
  const res={tables,images,links:hrefs.length,errors};console.log(res);
  fs.writeFileSync(path.join(dir,offline?"report_file.json":"report_live.json"),JSON.stringify(res))
 }finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
