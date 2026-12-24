/* Local UI / personal integration smoke. The only generated cases go to personal/. */
const {chromium}=require("playwright"),fs=require("fs"),path=require("path"),assert=require("assert").strict;
const {pathToFileURL}=require("url");
const root="http://127.0.0.1:8767/",mode=process.argv[2]||"file",file=mode==="file";
const tmp=path.join(__dirname,"scratch");fs.mkdirSync(tmp,{recursive:true});
const url=file?pathToFileURL(path.join(__dirname,"index.html")).href:root+"wall_lab/index.html";
(async()=>{
 const b=await chromium.launch({channel:"msedge",headless:true,args:["--enable-unsafe-swiftshader","--disable-background-timer-throttling"]});
 const errors=[],visits=[];
 try{
 const p=await b.newPage({viewport:{width:1440,height:990}});
 p.on("pageerror",e=>{errors.push(e.message);console.error(e.stack)});
 p.on("console",m=>{if(m.type()==="error")console.error(m.text().slice(0,200))});
 const txt=async id=>p.locator("#"+id).innerText({timeout:3500});
 const shot=async(name,fullPage=false)=>p.screenshot({path:path.join(tmp,mode+"_"+name+".png"),fullPage});
 if(mode==="freeze")await require("./testfreeze.cjs")({p,root,shot,assert,visits});
 else if(mode==="studio"){
   await p.goto(root+"?case=P1&studio=1");
   await p.waitForFunction(()=>token&&raw?.id==="P1"&&plan?.corners&&!replay,null,{timeout:65000});
   assert.equal(await p.inputValue("#quickMode"),"arrival");
   assert.equal(await p.inputValue("#method"),"V5-ENTRY");
   assert.equal(await p.inputValue("#profile"),"D2");
   assert(!await p.evaluate(()=>$("advancedWall").open));
   await p.click("#fresh");const c=p.locator("#map");await c.scrollIntoViewIfNeeded();
   for(const target of [[0,0],[10,0]]){
     const [x,y]=await p.evaluate(v=>project(v),target);await c.click({position:{x,y},modifiers:["Shift"]})
   }
   await p.keyboard.press("Escape");
   await p.fill("#lo","3");await p.fill("#hi","7");
   await p.selectOption("#basis","relative_to_path");await p.selectOption("#axis","device");
   await p.fill("#offset","25");await p.click('#presets button[data-value="-90"]');await p.click("#apply");
   await p.waitForFunction(()=>plan?.corners&&!loading&&!dirty,null,{timeout:40000});
   const orig=await p.evaluate(()=>JSON.stringify(raw));console.log(JSON.parse(orig).path);
   await shot("drawn");
   for(const [method,preset] of [["V5-ENTRY","arrival"],["V5-OMNI+","drawing"],["V5-OMNI","original"],["WALL-X17A","sharedEntry"],["WALL-X34A","sharedEntryWide"],["WALL-X17M","shared"],["WALL-X34M","sharedWide"]]){
     if(preset!=="arrival")await p.selectOption("#quickMode",preset);
     await p.waitForFunction(m=>!loading&&$("method").value===m&&plan!==null&&(!m.includes("WALL")||Math.abs(plan.plannedDevice-22)<.14)&&!$("run").disabled,method,{timeout:68000});
     await p.click("#run");
     await p.waitForFunction(m=>!loading&&(err||replay?.personal&&replay.method===m),method,{timeout:200000});
     const z=await p.evaluate(()=>[replay?.personal,replay?.metrics.ok,replay?.metrics.failure,replay?.metrics.released,replay?.metrics.max_constraint_deg,plan?.stress?.radius_m,replay?.physicalDevice,err]);
     console.log(method,z);
     if(z[0])visits.push(z[0]);
     assert(z[1]&&z[3]&&z[4]<3);
     if(method.includes("WALL")){assert.equal(z[5],method.includes("34")?3.4:1.7);assert.equal(z[6],22)}
     assert.equal(await p.evaluate(()=>JSON.stringify(raw)),orig);
     await p.evaluate(()=>{stop();seek(.5)});await shot(preset);
     if(method==="WALL-X17M"){await p.click("#three");await p.waitForTimeout(400);await shot("wheels");await p.click("#three")}
   }
   const list=await p.evaluate(async id=>(await api("paired",{id})).rows.map(t=>t.method),visits[0]);
   console.log("paired",list);assert.deepEqual(list.sort(),["V5-ENTRY","V5-OMNI","V5-OMNI+"]);
   const controlled=await p.evaluate(async id=>(await api("paired",{id})).rows.map(t=>t.method),visits[3]);
   assert.deepEqual(controlled.sort(),["WALL-X17A","WALL-X17M"]);
   await p.goto(root+"?local="+visits[0]);await p.waitForFunction(()=>replay?.personal&&replay.method==="V5-ENTRY",null,{timeout:60000});
   assert.equal(await p.inputValue("#quickMode"),"arrival")
 }
 else if(mode==="modes"||mode==="radii"){
   const openDrawing=async(tag,m)=>{
     await p.goto(root+"?draw="+encodeURIComponent(tag));
     await p.waitForFunction(v=>token&&!loading&&raw?.id===v.n&&plan?.corners&&$("method").value===v.m,{n:tag.split("__")[0],m},{timeout:125000});
     assert.equal(await p.isDisabled("#run"),false)
   };
   const execute=async m=>{
     const before=await p.evaluate(()=>JSON.stringify(raw));
     await p.click("#run");
     await p.waitForFunction(s=>!loading&&(err||replay?.personal&&replay.method===s),m,{timeout:350000});
     const record=await p.evaluate(()=>[replay?.personal,replay?.metrics.ok,replay?.metrics.failure,replay?.metrics.elapsed_s,
          replay?.metrics.released,replay?.metrics.switches,err]);
     console.log(m,record);if(record[0])visits.push(record[0]);
     assert.equal(await p.evaluate(()=>JSON.stringify(raw)),before);
     assert(record[1]&&record[4]&&record[2]==="success");
     await p.evaluate(()=>{stop();seek(.45)});await p.click("#three");await p.waitForTimeout(410);await shot(m);
     return record
   };
   if(mode==="modes"){
      const base="P10_1213001__D2__1219701__";
      for(const m of ["V5-ENTRY","ENTRY-OPT","ENTRY-EQUAL","ENTRY-RL-41001","ENTRY-RL-41002","ENTRY-RL-41003"]){
         await openDrawing(base+m,m);
         assert.equal(await p.inputValue("#profile"),"D2");
         const a=await execute(m);
         const f=path.join(__dirname,m==="V5-ENTRY"?"tour_check/runs/direct":"mode_check/runs",base+m+".json");
         const r=JSON.parse(fs.readFileSync(f,"utf8")).stats;
         assert.equal(r.elapsed_s,a[3]);assert.equal(r.switches,a[5]);
         if(m==="ENTRY-RL-41001"){
           await p.goto(root+"?local="+a[0]);
           await p.waitForFunction(()=>replay?.personal&&replay.method==="ENTRY-RL-41001",null,{timeout:90000})
         }
      }
      const controls=await p.evaluate(async id=>(await api("paired",{id})).rows.map(t=>t.method),visits[0]);
      console.log("paired",controls);assert(new Set(controls).size>=6)
   }else{
      for(const v of [20,24]){
         await openDrawing("P10_1148304__fresh_join__1149701__X17A","WALL-X17A");
         const method="WALL-X"+v+"A";
         await p.evaluate(()=>{$("advancedWall").open=true});
         await p.selectOption("#method",method);
         await p.waitForFunction(n=>!dirty&&!loading&&plan?.stress?.radius_m===n,v/10,{timeout:95000});
         assert(!await p.isDisabled("#run"));
         const a=await execute(method);
         const f=path.join(__dirname,"support_range/runs","P10_1148304__fresh_join__1149701__X"+v+"A.json");
         const r=JSON.parse(fs.readFileSync(f,"utf8")).stats;
         assert.equal(r.elapsed_s,a[3]);assert.equal(r.switches,a[5])
      }
   }
 }
 else if(mode==="entry"){
   const openDrawing=async(tag,m)=>{
     await p.goto(root+"?draw="+encodeURIComponent(tag));
     await p.waitForFunction(v=>token&&!loading&&raw?.id===v.n&&plan?.corners&&$("method").value===v.m,{n:tag.split("__")[0],m},{timeout:100000});
     assert.equal(await p.isDisabled("#run"),false)
   };
   for(const [name,w] of [["T10_681039",19],["T10_681094",20]]){
     await openDrawing(name+"__D2__731001__V5-OMNI+","V5-OMNI+");
     const r=await p.evaluate(()=>[plan.staticConflicts,raw.path]);
     const v=r[0][0];
     assert.deepEqual(r[1][4],v.xy);assert.equal(v.vertex,4);
     assert.equal(Math.ceil(1000*v.shortfall_m),w);
     console.log(name,await txt("status"));
     assert.match(await txt("status"),/净空冲突/);
     assert((await txt("status")).includes(w+" mm"));
     await shot(name)
   }
   for(const [tag,method,ok,why] of [
        ["P10_1148306__fresh_join__1149701__X17M","WALL-X17M",0,"turn"],
        ["P10_1148306__fresh_join__1149701__X17A","WALL-X17A",1,"success"],
        ["P10_1148306__D2__1149701__V5-ENTRY","V5-ENTRY",1,"success"]]){
     await openDrawing(tag,method);
     const before=await p.evaluate(()=>JSON.stringify(raw));
     if(method==="WALL-X17A"){
       assert.equal(await p.evaluate(()=>plan.corners[0]?.gate_m),.05);
       assert.match(await txt("wallEstimate"),/50 mm/);await shot("entry")
     }
     await p.click("#run");
     await p.waitForFunction(m=>!loading&&(err||replay?.personal&&replay.method===m),method,{timeout:250000});
     const r=await p.evaluate(()=>[replay?.personal,replay?.metrics.ok,replay?.metrics.failure,replay?.metrics.elapsed_s,replay?.metrics.released,err]);
     console.log(tag,r);if(r[0])visits.push(r[0]);
     assert.equal(await p.evaluate(()=>JSON.stringify(raw)),before);
     assert(r[1]==ok&&r[4]&&r[2]===why);
     if(method==="WALL-X17A")assert(Math.abs(r[3]-25.52)<.001);
     await p.evaluate(()=>{stop();seek(.55)});await p.click("#three");await p.waitForTimeout(510);await shot(method);
   }
   const z=await p.evaluate(async id=>(await api("paired",{id})).rows.map(t=>t.method),visits[1]);
   console.log(z);assert(z.includes("WALL-X17M")&&z.includes("WALL-X17A"))
 }
 else if(mode==="joined"){
   for(const [name,f,s,m,mode,duration] of [
      ["P10_1129319","fresh_corner",1129701,"X17M","same_p3",39.78],
      ["P1","fixed_body",1149801,"Z17M","check_m3",36.94],
      ["T7A","fixed_body",1149801,"Z34M","check_p3",53.60],
      ["DeviceRight","fixed_shared",1149801,"X34M","same_m3",0]
   ]){
     const tag=[name,f,s,m].join("__");
     await p.goto(root+"?draw="+tag);
     await p.waitForFunction(x=>token&&!loading&&raw?.id===x.name&&plan?.stress&&$("method").value==="WALL-"+x.m,{name,m},{timeout:68000});
     assert.equal(await p.inputValue("#seed"),""+s);
     assert.equal(await p.inputValue("#profile"),mode);
     if(m==="X17M"){
       const v=await p.evaluate(()=>plan.corners[0]);
       assert.equal(v.vertex,2);
       assert(Math.abs(v.turn_deg+159.36)<.1);
       await shot("preview")
     }
     const copy=await p.evaluate(()=>JSON.stringify(raw));
     await p.click("#run");
     await p.waitForFunction(m=>!loading&&(err||replay?.personal&&replay.method==="WALL-"+m),m,{timeout:210000});
     const r=await p.evaluate(()=>[replay?.personal,replay?.metrics.ok,replay?.metrics.failure,replay?.metrics.elapsed_s,
                      replay?.metrics.released,replay?.metrics.max_constraint_deg,plan?.stress?.radius_m,err]);
     console.log(tag,r);
     if(r[0])visits.push(r[0]);
     assert.equal(await p.evaluate(()=>JSON.stringify(raw)),copy);
     assert.equal(r[6],m.includes("17")?1.7:3.4);
     assert(r[1]&&r[4]&&r[5]<3);
     if(duration)assert(Math.abs(duration-r[3])<.001);
     await p.evaluate(()=>{stop();seek(.53)});await p.click("#three");await p.waitForTimeout(500);await shot(m)
   }
 }
 else if(mode==="corner"){
   for(const m of ["X17C","X17P"]){
    const tag="P10_1114229__fresh_phase__1116104__"+m;
    await p.goto(root+"?draw="+tag);
    await p.waitForFunction(x=>!!token&&!loading&&raw?.id==="P10_1114229"&&plan?.stress&&$("method").value==="WALL-"+x,m,{timeout:65000});
    assert.equal(await p.inputValue("#offset"),"25");assert.equal(await p.inputValue("#profile"),"same_m3");
    assert.equal(await p.inputValue("#seed"),"1116104");
    if(m==="X17C"){
      assert.equal(await p.evaluate(()=>plan.corners[0].vertex),2);
      assert.match(await txt("wallEstimate"),/停转 -112\.0/);await shot("preview")
    }else assert.equal(await p.evaluate(()=>plan.corners?.length||0),0);
    const before=await p.evaluate(()=>JSON.stringify(raw));
    await p.click("#run");
    await p.waitForFunction(m=>!loading&&replay?.personal&&replay.method==="WALL-"+m,m,{timeout:180000});
    const r=await p.evaluate(()=>[replay.personal,replay.metrics.ok,replay.metrics.failure,replay.metrics.elapsed_s,replay.metrics.released,replay.metrics.max_constraint_deg,raw.device_yaw_deg]);
    console.log(tag,r);visits.push(r[0]);assert.equal(r[6],25);
    assert.equal(await p.evaluate(()=>JSON.stringify(raw)),before);
    if(m==="X17C")assert(r[1]&&r[4]&&r[5]<.36&&Math.abs(r[3]-33.22)<.001);
    else assert(!r[1]&&!r[4]&&r[2]==="timeout"&&Math.abs(r[3]-51.88)<.001);
    await p.evaluate(()=>seek(.55));await p.click("#three");await p.waitForTimeout(480);await shot(m)
   }
   const modes=await p.evaluate(async id=>(await api("paired",{id})).rows.map(t=>t.method),visits[0]);
   assert(modes.includes("WALL-X17C")&&modes.includes("WALL-X17P"));console.log(modes);
   await p.goto(root+"?draw=P10_1103400__fresh_common__1105104__X17P");
   await p.waitForFunction(()=>raw?.id==="P10_1103400"&&plan?.stress&&token,null,{timeout:70000});
   assert.equal(await p.inputValue("#seed"),"1105104");assert.equal(await p.inputValue("#profile"),"same_p3");
   assert(Math.abs(await p.evaluate(()=>plan.plannedDevice)-28)<.15);
   await shot("copy")
 }
 else if(mode==="shared"){
   await p.goto(root+"?case=DeviceRight");
   await p.waitForFunction(()=>token&&raw?.id==="DeviceRight"&&view,null,{timeout:55000});
   await p.selectOption("#method","WALL-X17");assert(await p.isDisabled("#run"));
   await p.fill("#seed","1105201");await p.selectOption("#profile","same_m3");
   for(const method of ["WALL-Z17","WALL-X17","WALL-X34"]){
     await p.selectOption("#method",method);
     await p.waitForFunction(m=>!loading&&plan?.stress&&plan.stress.radius_m===(m.endsWith("34")?3.4:1.7)&&
             (m==="WALL-Z17"?plan.plannedDevice===25:Math.abs(plan.plannedDevice-22)<.1)&&!document.getElementById("run").disabled,method,{timeout:80000});
     await p.click("#run");
     await p.waitForFunction(m=>!loading&&replay?.personal&&replay.method===m,method,{timeout:160000});
     await p.evaluate(()=>seek(.5));
     const result=await p.evaluate(()=>[replay.personal,replay.metrics.ok,replay.metrics.failure,replay.physicalDevice,
          plan.plannedDevice,raw.device_yaw_deg,replay.metrics.max_constraint_deg,plan.stress.radius_m,replay.priorVerdict]);
     console.log(result);visits.push(result[0]);assert.equal(result[3],22);assert.equal(result[5],25);
     assert.equal(result[8],"success");
     if(method==="WALL-Z17")assert(!result[1]&&result[2]==="device_axis"&&result[6]>3);
     if(method==="WALL-X17"){assert(result[1]&&result[6]<.3);assert.match(await txt("angleMap"),/112\.0/)}
     const now=await p.evaluate(()=>[frame().yaw,document.getElementById("deviceReading").innerText]);
     assert(now[1].includes((now[0]*180/Math.PI+22).toFixed(2)));await shot(method.slice(-3))
   }
   const record=await p.evaluate(async id=>(await api("paired",{id})).rows.map(x=>x.method),visits[1]);
   console.log(record);assert(record.includes("WALL-Z17")&&!record.includes("WALL-X34"));
   await p.goto(root+"?trial=P10_1091215__fresh_service__1092401__Z17&at=13.62");
   await p.waitForFunction(()=>replay?.study&&plan?.stress?.alerts?.length,null,{timeout:60000});
   const alert=await p.evaluate(()=>[plan.visibility.alerts.length,plan.visibility.thin.length,plan.stress.alerts[0].segment,plan.loss.segment]);
   assert.deepEqual(alert,[0,0,2,2]);await shot("signal")
 }
 else if(mode==="integrity"){
   await p.goto(root+"?trial=T7A__crawl_m3__1078201__D17&at=5.6");
   await p.waitForFunction(()=>replay?.directionAlarm&&replay?.study,null,{timeout:55000});
   const first=await p.evaluate(()=>[replay.directionAlarm.time_s,replay.directionAlarm.degree,replay.metrics.ok,replay.metrics.released]);
   console.log("crawl",first);assert(Math.abs(first[0]-5.6)<1e-7&&first[1]<-1.5&&!first[2]&&first[3]);
   await shot("direction");
   await p.goto(root+"?case=P9");
   await p.waitForFunction(()=>token&&raw?.id==="P9"&&view,null,{timeout:40000});
   await p.fill("#seed","1065101");
   await p.selectOption("#method","WALL-Z17");await p.selectOption("#profile","check_p1");
   assert(await p.isDisabled("#run"));
   await p.selectOption("#profile","check_p3");
   for(const method of ["WALL-I17","WALL-Z17"]){
     await p.selectOption("#method",method);
     await p.waitForFunction(()=>!loading&&!document.getElementById("run").disabled,null,{timeout:40000});
     await p.click("#run");
     await p.waitForFunction(m=>!loading&&replay?.personal&&replay.method===m,method,{timeout:160000});
     const z=await p.evaluate(()=>[replay.personal,replay.metrics.ok,replay.metrics.released,replay.directionAlarm?.time_s,replay.calibration?.session,replay.metrics.failure]);
     console.log(z);visits.push(z[0]);assert(z[2]);
     if(method==="WALL-I17")assert(!z[1]&&z[3]>0&&z[5]==="direction_conflict");
     else assert(z[1]&&z[4]==="left_981901");
   }
   await p.goto(root+"?trial=P10_1091200__fresh_service__1092401__Z17");
   await p.waitForFunction(()=>replay?.study&&replay?.calibration?.session==="right_981901",null,{timeout:50000});
   assert((await txt("wallEstimate")).includes("独立标定"));
   await shot("joint");
 }
 else if(mode==="mount"){
   await p.goto(root+"?trial=P10_1045603__fresh_axis__1046705__V17&at=25.22");
   await p.waitForFunction(()=>plan?.loss?.age_ms===220&&replay?.study,null,{timeout:40000});
   const hint=await p.evaluate(()=>[plan.visibility.thin[0].min_sectors,plan.loss.segment,plan.loss.sectors,plan.loss.reason,plan.loss.time_s]);
   assert.deepEqual(hint,[3,2,2,"ambiguous",25.22]);await shot("thin");
   await p.goto(root+"?case=DeviceRight");
   await p.waitForFunction(()=>token&&raw?.id==="DeviceRight"&&view,null,{timeout:35000});
   await p.selectOption("#method","WALL-Z17");assert(await p.isDisabled("#run"));
   await p.fill("#seed","1053901");await p.selectOption("#profile","rolling_mount");
   for(const method of ["WALL-V17","WALL-Z17"]){
     await p.selectOption("#method",method);
     await p.waitForFunction(()=>!loading&&!document.getElementById("run").disabled,null,{timeout:40000});
     await p.click("#run");
     await p.waitForFunction(m=>!loading&&replay?.personal&&replay.method===m,method,{timeout:150000});
     const z=await p.evaluate(()=>[replay.personal,replay.metrics.ok,replay.metrics.released,replay.metrics.max_constraint_deg,replay.calibration||null]);
     console.log(z);visits.push(z[0]);assert(z[2]);
     if(method==="WALL-V17")assert(!z[1]&&z[3]>3&&!z[4]);
     else assert(z[1]&&z[3]<.5&&Math.abs(z[4].angle-28)<.1&&z[4].session==="left_981901");
   }
   await p.evaluate(()=>seek(.5));await shot("calibrated");
   await p.goto(root+"?trial=DeviceRight__rolling_mount__1053901__Z17&at=19");
   await p.waitForFunction(()=>replay?.study&&replay.calibration?.session==="left_981901",null,{timeout:45000});
   assert((await txt("wallEstimate")).includes("独立标定"));
 }
 else if(mode==="drawing"){
   await p.goto(root+"?case=DeviceRight");
   await p.waitForFunction(()=>token&&raw?.id==="DeviceRight"&&view,null,{timeout:35000});
   console.log(await p.inputValue("#method"),await p.inputValue("#profile"),await txt("wallEstimate"));
   assert.equal(await p.inputValue("#axis"),"device");assert.equal(await p.inputValue("#offset"),"25");
   assert.equal(await p.inputValue("#method"),"WALL-V17");assert.equal(await p.inputValue("#profile"),"rolling");
   await p.click("#fresh");
   const canvas=p.locator("#map");
   await canvas.scrollIntoViewIfNeeded();
   for(const xy of [[0,0],[10,0]]){
    const [x,y]=await p.evaluate(z=>project(z),xy);
    await canvas.click({position:{x,y},modifiers:["Shift"]})
   }
   await p.keyboard.press("Escape");
   assert.equal(await p.evaluate(()=>points().length),2);
   await p.fill("#lo","3");await p.fill("#hi","7");
   await p.selectOption("#basis","relative_to_path");await p.selectOption("#axis","device");
   await p.fill("#offset","25");await p.click('#presets button[data-value="-90"]');await p.click("#apply");
   console.log(await p.evaluate(()=>[raw.path,raw.heading_constraints,raw.device_yaw_deg]));
   await p.waitForFunction(()=>plan?.visibility?.complete&&!dirty&&!loading,null,{timeout:32000});
   await p.selectOption("#profile","sweep_map");
   await p.waitForFunction(()=>plan?.visibility?.range_m===1.7&&!loading,null,{timeout:35000});
   await shot("user");
   assert(await p.isEnabled("#run"));await p.click("#run");
   await p.waitForFunction(()=>!loading&&replay?.personal&&replay.method==="WALL-V17",null,{timeout:170000});
   const r=await p.evaluate(()=>[replay.personal,replay.metrics.ok,replay.metrics.released,replay.metrics.max_constraint_deg,raw.heading_constraints[0],raw.device_yaw_deg]);
   console.log(r);visits.push(r[0]);assert(r[1]&&r[2]&&r[3]<=3&&r[4].start_m===3&&r[4].end_m===7&&r[4].axis==="device"&&r[5]===25);
   await p.evaluate(()=>seek(.48));await p.waitForTimeout(300);
   console.log(await txt("deviceReading"));await shot("hold");await p.click("#three");await p.waitForTimeout(1200);await shot("look");
   await p.goto(root+"?trial=DeviceRight__look_right__1046801__V17&at=20");
   await p.waitForFunction(()=>replay?.study&&replay.method==="WALL-V17",null,{timeout:44000});assert(await p.isDisabled("#run"));
   assert.equal(await p.inputValue("#axis"),"device");
   await p.selectOption("#profile","joint_drive");await p.selectOption("#method","WALL-L34");
   await p.click("#run");
   await p.waitForFunction(()=>!loading&&replay?.personal&&replay.method==="WALL-L34",null,{timeout:165000});
   const h=await p.evaluate(()=>[replay.personal,replay.metrics.ok,replay.metrics.failure,replay.metrics.released,plan.visibility.range_m]);
   visits.push(h[0]);console.log(h);assert(h[3]&&h[4]===3.4)
 }
 else if(mode==="reach"){
   const sign="P10_1024102__sweep_unknown__1026501__R";
   await p.goto(root+"?trial="+sign+"&at=34.92");
   await p.waitForFunction(t=>replay?.study===t&&token&&plan?.visibility,sign,{timeout:55000});
   assert(await p.isDisabled("#run"));
   const alert=await p.evaluate(()=>[plan.visibility.range_m,plan.visibility.alerts[0]?.segment,plan.visibility.alerts[0]?.first_supported_m]);
   console.log(alert);assert.deepEqual(alert,[1.7,4,2.4]);
   await shot("warning");
   const live=async (m,ok)=>{
    await p.selectOption("#profile","sweep_map");await p.selectOption("#method",m);
    assert(await p.isEnabled("#run"));await p.click("#run");
    await p.waitForFunction(method=>!loading&&replay?.personal&&replay.method===method,m,{timeout:175000});
    const info=await p.evaluate(()=>[replay.personal,replay.metrics.ok,replay.metrics.failure,replay.metrics.released,plan?.visibility?.range_m,replay.anticipation?.length,replay.seed,replay.metrics.elapsed_s]);
    console.log(info);visits.push(info[0]);assert.equal(!!info[1],ok);assert(info[3]);return info
   };
   const a=await live("WALL-R34",true);assert.equal(a[4],3.4);assert.equal(+a[6],1026501);await shot("recovered");
   const stall="P10_1024120__sweep_unknown__1026503__R";
   await p.goto(root+"?trial="+stall+"&at=16");await p.waitForFunction(t=>replay?.study===t&&token,stall,{timeout:55000});
   assert(!await p.evaluate(()=>replay.metrics.released));
   const k=await live("WALL-K17",true);assert.equal(k[4],1.7);assert(k[5]);assert.equal(+k[6],1026503);
   await shot("dynamic");
   const q=await live("WALL-K34",true);assert.equal(q[4],3.4);assert(q[5]);
   const records=await p.evaluate(async id=>(await api("paired",{id})).rows.map(t=>t.method),q[0]);
   assert(!records.includes("WALL-K17"));console.log(records)
 }
 else if(mode==="sweep"){
   const tag="P1__rolling__1026301__R";
   await p.goto(root+"?trial="+tag);
   await p.waitForFunction(t=>replay?.study===t&&token,tag,{timeout:42000});
   assert.match(await txt("wallEstimate"),/按首束计龄/);
   assert(await p.isDisabled("#run"));
   await p.selectOption("#profile","bearing_3");assert(await p.isDisabled("#run"));
   await p.selectOption("#profile","rolling");
   assert(await p.isEnabled("#run"));
   await p.click("#run");
   await p.waitForFunction(()=>!loading&&replay?.personal&&replay.method==="WALL-R",null,{timeout:130000});
   const a=await p.evaluate(()=>[replay.personal,replay.metrics.ok,replay.metrics.elapsed_s,replay.alignment.values.length]);
   console.log(a);visits.push(a[0]);assert(a[1]);
   await p.selectOption("#profile","sweep_140");await p.click("#run");
   await p.waitForFunction(()=>!loading&&replay?.personal&&replay.metrics.failure==="wall_lost",null,{timeout:60000});
   const z=await p.evaluate(()=>[replay.personal,replay.metrics.released,replay.metrics.elapsed_s,replay.metrics.failure]);
   console.log(z);visits.push(z[0]);assert(z[1]);
   const links=await p.evaluate(async ()=>{const x=await api("paired",{id:replay.personal});return x.rows.map(r=>r.method)});
   assert.deepEqual(links,["WALL-R"]);
   const ok=await p.evaluate(async tag=>{
    const a=await fetch("/api/scan/"+tag);
    const binary=atob(await a.text());
    const body=await new Response(new Blob([Uint8Array.from(binary,c=>c.charCodeAt(0))]).stream().pipeThrough(new DecompressionStream("gzip"))).json();
    return [body.tag,body.scans.length,body.scans.every(s=>s[15]&&s[0]-s[1]>.099&&s[0]-s[1]<.101)];
   },tag);
   console.log(ok);assert(ok[1]>100&&ok[2]);
   await p.goto(root+"?local="+visits[0]);
   await p.waitForFunction(()=>replay?.personal&&replay?.sweep,null,{timeout:30000});
   assert.match(await p.inputValue("#scenario"),/^personal-/);
   await shot("restore")
 }
 else if(["ride","flow","flow_hard","scan_range","wide"].includes(mode))await require("./testride.cjs")({p,mode,root,txt,shot,assert,visits});
 else if(mode==="archive")await require("./testarchive.cjs")({p,root,shot,assert,visits});
 else if(mode==="axle")await require("./testaxle.cjs")({p,root,txt,shot,assert,visits});
 else if(mode==="advanced")await require("./testadvanced.cjs")({p,root,txt,shot,assert,visits});
 else if(mode==="editor"||mode==="run"){
  await p.goto(root+"?trial=P1__rotated_map__986101__H&at=13");
  await p.waitForFunction(()=>typeof replay!=="undefined"&&replay?.study==="P1__rotated_map__986101__H",null,{timeout:35000});
  console.log(await txt("wallEstimate"));
  assert(await p.isDisabled("#run"));assert.match(await p.getAttribute("#goReplay","href"),/record=P1__/);
  await p.click("#three");await p.waitForTimeout(700);await shot("3d");await p.click("#three");
  await p.goto(root);
  await p.waitForFunction(()=>document.getElementById("connection").textContent.includes("已连接"));
  console.log(await p.inputValue("#method"),await p.inputValue("#profile"));
  assert.equal(await p.inputValue("#method"),"WALL-V17");
  await p.selectOption("#scenario","P3");assert.equal(await p.inputValue("#method"),"WALL-V17");
  await p.selectOption("#profile","d3");await p.selectOption("#method","YAW-S");
  assert(await p.isDisabled("#run"));await p.selectOption("#profile","bearing_3");
  assert(await p.isEnabled("#run"));
  if(mode==="run"){
   await p.fill("#seed","972671");await p.dispatchEvent("#seed","change");
   for(const method of ["WALL-J","YAW-S","V5-OMNI"]){
    await p.selectOption("#method",method);await p.click("#run");
    await p.waitForFunction(()=>!loading&&replay?.personal,null,{timeout:120000});
    const a=await p.evaluate(()=>[replay.personal,replay.metrics.ok,replay.method,replay.alignment.values.length]);
    console.log(a);visits.push(a[0]);assert.equal(a[2],method);
    if(method==="WALL-J"){assert(a[1]);await shot("personal")}
   }
   const controls=await p.evaluate(async id=>(await api("paired",{id})).rows.map(t=>t.method),visits[0]);
   assert.equal(controls.length,3);console.log(controls);
   await p.goto(root+"?local="+visits[0]);
   await p.waitForFunction(()=>replay?.alignment?.wall&&replay?.method==="WALL-J",null,{timeout:25000});
  }
 }else{
  await p.goto(url);
  await require("./testmonitor.cjs")({p,mode,url,txt,shot,file,assert});
 }
 assert.deepEqual(errors,[]);console.log("OK",mode,visits);
 }finally{await b.close()}
})().catch(e=>{console.error(e.stack);process.exitCode=1});
