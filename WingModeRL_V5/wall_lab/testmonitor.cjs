module.exports=async function({p,mode,url,txt,shot,file,assert}){
 const ready=async id=>p.waitForFunction(item=>pair.length===2&&selected.id===item&&Math.abs(current-eventTime)<1.e-5,id,{timeout:38000});
 await ready("shared");
 if(!file)assert.equal(await p.getAttribute("#studio","href"),"../?case=P1&studio=1");
 await shot("start");
 await require("./testmotion.cjs")({p,file,txt,shot,assert});
 await p.selectOption("#example","map");await ready("map");
 console.log(await txt("a"),await txt("b"),await txt("echo"));
 const n=await p.evaluate(()=>rows.length);assert(n>500);
 await shot("archive");
 await p.click("#play");await p.waitForTimeout(450);await p.click("#play");
 assert(await p.evaluate(()=>current>eventTime));
 await p.click("#event");
 await p.selectOption("#metric","body");await p.selectOption("#scanChoice","0");
 await p.click("#zoom");await p.click("#fit");
 await p.click("#curve",{position:{x:145,y:40}});
 assert(await p.evaluate(()=>current<eventTime));
 await p.click("#zoom");await p.click("#fit");
 const quick=await p.locator("button[data-example]").evaluateAll(bs=>bs.map(b=>b.dataset.example));
 assert(quick.length>=6);
 for(const tab of quick){await p.click('[data-example="'+tab+'"]');await ready(tab)}
 const pics=await p.locator(".gallery img").evaluateAll(async xs=>{const sizes=[];for(const x of xs){
     x.loading="eager";
     if(!x.complete)await new Promise((done,bad)=>{x.addEventListener("load",done,{once:true});x.addEventListener("error",()=>bad(Error(x.src)),{once:true})});
     sizes.push(x.naturalWidth)
 }return sizes});
 console.log("gallery",pics);assert(pics.length>=6&&pics.every(w=>w>1000));
 // Open each full-resolution figure in its own page, like the gallery links.
 // Holding 19 decoded 3k surfaces plus the viewer in a single renderer can exhaust its cache.
 for(const [i,url] of (await p.locator(".gallery img").evaluateAll(xs=>xs.map(x=>x.src))).entries()){
   const figure=await p.context().browser().newPage();
   try{
     await figure.goto(url);
     const width=await figure.locator("img").evaluate(async x=>{await x.decode();return x.naturalWidth});
     assert.equal(width,pics[i]);
   }finally{await figure.close()}
 }
 const demos=await p.evaluate(()=>D.cases.map(x=>x.id));
 for(const name of demos){
  await p.selectOption("#example",name);await ready(name);
  assert(await p.evaluate(()=>pair[0].initial===pair[1].initial&&pair.every(q=>q.series.length>1)));
  if(name==="neighbor"){
    assert.equal(await p.isVisible("#resample"),true);
    assert.match(await txt("echo"),/15 \+ 28/);
    assert.match(await txt("signal"),/邻束更新/);
    const next=await p.evaluate(()=>pair[1].scans.find(s=>s[16]&&s[0]>current+.001)?.[0]);
    assert(next>6.9);
    await p.click("#resample");
    assert(Math.abs(await p.evaluate(()=>current)-next)<1.e-5);
    assert.equal(await p.inputValue("#scanChoice"),"1");
    await p.click("#event");await shot("neighbor")
  }
  if(name==="entry"||name==="coverage"){
    const right=await p.evaluate(()=>pair[1].tag);
    assert.equal(right,name==="entry"?"P10_1148306__fresh_join__1149701__X17A":"P10_1148304__fresh_join__1149701__X34A");
    if(!file)assert.equal(await p.getAttribute("#editor","href"),"../?draw="+right);
    assert.equal(await p.getAttribute("#video","href"),"movies/"+name+".mp4");
    await shot(name)
  }
  if(name==="joined"){
    const right=await p.evaluate(()=>pair[1].tag);
    assert.equal(right,"P10_1129319__fresh_corner__1129701__X17M");
    if(!file)assert.equal(await p.getAttribute("#editor","href"),"../?draw="+right);
    assert.equal(await p.getAttribute("#video","href"),"movies/joined.mp4");
    await shot("joined")
  }
  if(name==="bend"){
    const right=await p.evaluate(()=>pair[1].tag);
    assert.equal(right,"P10_1114229__fresh_phase__1116104__X17C");
    if(!file)assert.equal(await p.getAttribute("#editor","href"),"../?draw="+right);
    await shot("bend")
  }
  if(name==="shared"){
    assert.equal(await p.inputValue("#metric"),"device");
    assert.match(await txt("cursor"),/3\.157°/);
    assert.match(await txt("cursor"),/0\.150°/);
    assert.equal(await p.evaluate(()=>pair[0].device===22&&Math.abs(pair[1].plannedDevice-21.969)<.01),true);
    if(!file)assert.match(await p.getAttribute("#editor","href"),/setup=shared/);
    await shot("shared");
  }
  if(name==="midscan")assert.notEqual(await txt("mapA"),await txt("mapB"));
  if(name==="rotary"||name==="device"||name==="service")await shot(name);
  if(name==="bridge"||name==="blocked"||name==="surface")await shot(name)
 }
 await p.selectOption("#example","map");await ready("map");
 assert.equal(await p.evaluate(()=>D.comparisons[0].pair.matched),300);
 assert.equal(await p.evaluate(()=>D.direct.length),8);
 await p.locator("#quality summary").click();
 await p.locator("#direct summary").click();
 for(const i of [0,1,2,3,4,5,6,7]){
   await p.selectOption("#dcase",String(i));
   const str=await txt("drows");
   assert(str.includes(i===7?"V5-OMNI":"V5-OMNI+")&&!str.includes("undefined")&&!str.includes("NaN"));
   assert((await p.locator("#dquality tr").count())>=5)
   if(!file&&i===1){
     await p.selectOption("#droute","T10_681039");
     await p.selectOption("#dstart","731001");
     assert.equal(await p.getAttribute("#dnew","href"),"../?draw=T10_681039__D2__731001__V5-OMNI%2B")
   }
   if(!file&&i===5){
     await p.selectOption("#droute","P10_1148306");
     await p.selectOption("#dstart","1149701");
     assert.equal(await p.getAttribute("#dnew","href"),"../?draw=P10_1148306__D2__1149701__V5-ENTRY")
   }
   if(i>=3)assert(str.includes("V5-ENTRY"));
 }
 assert((await p.locator("#qualityRows tr").count())>=6);
 assert.equal(await p.locator("#mrows tr").count(),4);
 for(const choice of ["ENTRY-OPT","ENTRY-EQUAL","ENTRY-RL"]){
   await p.selectOption("#mcase",choice);
   assert.equal(await p.locator("#mquality tr").count(),6);
   assert(!/undefined|NaN/.test(await txt("mtext")+await txt("mfork")+await txt("mrows")));
 }
 await p.locator("#mexplore summary").click();
 assert.equal(await p.locator("#mroute option").count(),30);
 for(const route of ["P10_1213001","P10_1213101","P10_1213205"]){
   await p.selectOption("#mroute",route);await p.selectOption("#mstart","1219705");
   assert.equal(await p.locator("#mruns tr").count(),6);
   assert.equal(await p.locator("#mruns a").count(),file?0:6);
   if(!file)assert.equal(await p.locator("#mruns a").last().getAttribute("href"),"../?draw="+route+"__D2__1219705__ENTRY-RL-41003");
   assert(!/undefined|NaN/.test(await txt("mruns")))
 }
 assert.equal(await p.locator("#scase option").count(),10);
 await p.locator("#sdemo summary").click();
 for(let k=0;k<10;k++){
   await p.selectOption("#scase",String(k));
   assert.equal(await p.locator("#srows tr").count(),2);
   assert.equal(await p.locator("#squality tr").count(),9);
   assert.equal(await p.locator("#sruns a").count(),file?0:2);
   assert(!/undefined|NaN/.test(await txt("steering")));
 }
 await p.selectOption("#scase","2");
 await p.selectOption("#sroute","P10_1213209");await p.selectOption("#sstart","1219701");
 if(!file)assert.equal(await p.locator("#sruns a").last().getAttribute("href"),"../?draw=P10_1213209__fresh_tour__1219701__X17W");
 await p.locator("#steering").scrollIntoViewIfNeeded();await shot("steering");
 await p.locator("#selectors").scrollIntoViewIfNeeded();await shot("selection");
 await p.locator("#results").scrollIntoViewIfNeeded();await p.waitForTimeout(240);await shot("scores");
 for(const q of ["X17A","X34A","X17M","X34M","Z17M","Z34M","X17C","X17P"]){
    await p.selectOption("#method",q);
    assert(await p.evaluate(x=>visible.length&&visible.every(t=>t.method===x),q))
 }
 await p.click("#reset");
 await p.selectOption("#condition","rotated_map");await p.selectOption("#outcome","owner");
 assert(await p.evaluate(()=>visible.every(x=>!x.released)&&visible.length>0));
 await p.click("#reset");await p.fill("#scene","P1");await p.fill("#seed","986101");
 assert(await p.evaluate(()=>visible.length>0&&visible.every(x=>x.scene.includes("P1")&&x.seed===986101)));
 await p.click("#reset");await p.click("#next");assert(await p.evaluate(()=>page===1));
 await p.evaluate(()=>window.scrollTo(0,0));
 await p.waitForTimeout(250);
 for(const width of [1040,760,390,350]){
  await p.setViewportSize({width,height:900});
  await p.waitForTimeout(220);
  const x=await p.evaluate(()=>[innerWidth,document.documentElement.scrollWidth]);
  console.log("w",x);assert(x[1]<=x[0]+1);
  if(width===390)await shot("mobile",true)
 }
 await p.goto(url+"?case=device");await ready("device");
 assert((await txt("lead")).includes("−115°"));
 if(!file){
   await p.setViewportSize({width:1380,height:940});
   const tag=await p.evaluate(()=>rows.find(v=>!D.offline.includes(v.tag)&&v.profile==="check_yaw"&&v.method==="J")?.tag||"P1__jump__986102__H");
   await p.goto(url+"?case=shared");await ready("shared");
   await Promise.all([p.waitForURL(u=>u.pathname==="/"&&u.searchParams.get("setup")==="shared",{waitUntil:"domcontentloaded"}),p.click("#editor")]);
   await p.waitForFunction(()=>typeof plan!=="undefined"&&plan?.plannedDevice&&token,null,{timeout:60000});
   assert.equal(await p.inputValue("#profile"),"same_m3");
   assert.equal(await p.inputValue("#method"),"WALL-X17");
   assert.equal(await p.inputValue("#seed"),"1105201");
   assert.match(await txt("angleMap"),/112\.0/);
   assert.equal(await p.inputValue("#offset"),"25");
   await p.goto(url+"?case=bend");await ready("bend");
   await Promise.all([p.waitForURL(u=>u.pathname==="/"&&u.searchParams.has("draw"),{waitUntil:"domcontentloaded"}),p.click("#editor")]);
   await p.waitForFunction(()=>typeof plan!=="undefined"&&plan?.corners?.length===1&&raw?.id==="P10_1114229",null,{timeout:65000});
   assert.equal(await p.inputValue("#method"),"WALL-X17C");
   assert.equal(await p.inputValue("#seed"),"1116104");
   await p.goto(url+"?record="+tag);
   await p.waitForFunction(t=>pair.length>=1&&pair.at(-1).tag===t,tag,{timeout:35000});
   console.log("registered",tag,await txt("title"));
   await p.goto(await p.locator("#detail"+(await p.evaluate(()=>pair.length-1))).evaluate(x=>x.href));
   await p.waitForFunction(t=>replay?.study===t,tag,{timeout:27000});
   await p.click("#three");await p.waitForTimeout(520);await shot("loaded")
 }
}
