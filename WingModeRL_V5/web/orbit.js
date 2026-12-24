/* WebGL 2 inspection view. Each wheel is a rigid steer q[7+2i], spin q[8+2i] pair. */
const Orbit=(()=>{
 const sub=(a,b)=>a.map((x,i)=>x-b[i]), add=(a,b)=>a.map((x,i)=>x+b[i]), mul=(a,t)=>a.map(x=>x*t);
 const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
 const unit=a=>mul(a,1/Math.max(1e-8,Math.hypot(...a)));
 const rz=(a,p)=>[Math.cos(a)*p[0]-Math.sin(a)*p[1],Math.sin(a)*p[0]+Math.cos(a)*p[1],p[2]];
 const ry=(a,p)=>[Math.cos(a)*p[0]+Math.sin(a)*p[2],p[1],Math.cos(a)*p[2]-Math.sin(a)*p[0]];
 function quat(u,p){let w=u[0],v=u.slice(1),t=mul(cross(v,p),2);return add(add(p,mul(t,w)),cross(v,t))}
 const I=p=>p;
 let gl,canvas,program,buffer,az=-1.03,el=.55,dist=1.62,mesh=[],terrain=null,last=null,down=null;
 const vertex="#version 300 es\nin vec3 position;in vec3 rgb;uniform vec3 eye,right,up,forward;uniform float aspect;out vec3 color;void main(){vec3 p=position-eye;float z=dot(p,forward);gl_Position=vec4(2.1*dot(right,p)/aspect,2.1*dot(up,p),1.0002*z-.026,z);color=rgb;}";
 const fragment="#version 300 es\nprecision mediump float;in vec3 color;out vec4 result;void main(){result=vec4(color,1.);}";
 function init(){
  if(program)return true;
  canvas=document.getElementById("orbit");gl=canvas.getContext("webgl2",{alpha:false,antialias:true,preserveDrawingBuffer:true});
  if(!gl)return false;
  function shader(kind,code){
   let sh=gl.createShader(kind);gl.shaderSource(sh,code);gl.compileShader(sh);
   if(!gl.getShaderParameter(sh,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(sh));return sh
  }
  program=gl.createProgram();gl.attachShader(program,shader(gl.VERTEX_SHADER,vertex));gl.attachShader(program,shader(gl.FRAGMENT_SHADER,fragment));gl.linkProgram(program);
  if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));
  gl.useProgram(program);gl.enable(gl.DEPTH_TEST);
  buffer=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buffer);
  for(const [key,i] of [["position",0],["rgb",12]]){const loc=gl.getAttribLocation(program,key);gl.enableVertexAttribArray(loc);gl.vertexAttribPointer(loc,3,gl.FLOAT,false,24,i)}
  canvas.onpointerdown=e=>{down=[e.clientX,e.clientY,az,el];canvas.setPointerCapture(e.pointerId)};
  canvas.onpointerup=canvas.onpointercancel=()=>down=null;
  canvas.onpointermove=e=>{if(down){az=down[2]-(e.clientX-down[0])*.008;el=clamp(down[3]+(e.clientY-down[1])*.008,.12,1.53);paint()}};
  canvas.onwheel=e=>{e.preventDefault();dist=clamp(dist*Math.exp(e.deltaY*.001),.66,18);paint()};
  gl.clearColor(.91,.94,.96,1);return true
 }
 function face(a,b,c,d,color){
  let n=unit(cross(sub(b,a),sub(c,a))),l=.65+.35*Math.abs(n[0]*.32+n[1]*.38+n[2]*.87);
  const v=mul(color,l);for(const p of [a,b,c,a,c,d])mesh.push(...p,...v)
 }
 function box(T,o,size,color){
  let v=[];for(let i=0;i<8;i++){let p=size.map((x,k)=>o[k]+(i&(1<<k)?.5:-.5)*x);v.push(T(p))}
  for(let a of [[0,1,3,2],[4,6,7,5],[0,4,5,1],[2,3,7,6],[0,2,6,4],[1,5,7,3]])face(...a.map(i=>v[i]),color)
 }
 function rod(a,b,z,w,col){
  let t=Math.atan2(b[1]-a[1],b[0]-a[0]);box(p=>add([.5*(b[0]+a[0]),.5*(b[1]+a[1]),z],rz(t,p)),[0,0,0],[Math.hypot(a[0]-b[0],a[1]-b[1]),w,.003],col)
 }
 function cylinder(T,r,half,paint,n=36){
  const p=(t,y)=>T([r*Math.cos(t),y,r*Math.sin(t)]);
  for(let i=0;i<n;i++){
   const a=i*2*Math.PI/n,b=(i+1)*2*Math.PI/n;
   face(p(a,-half),p(a,half),p(b,half),p(b,-half),paint(i));
   for(let y of [-half,half]){let c=T([0,y,0]);face(c,p(a,y),p(b,y),c,paint(i))}
  }
 }
 const teal=[.09,.6,.49],gold=[1,.68,.16],dark=[.07,.17,.24],white=[.94,1,1],light=[.53,.75,.79];
 function build(raw){
  mesh=[];
  const rs=raw.map.free_rects;
  let x0=Math.min(...rs.map(r=>r[0])),x1=Math.max(...rs.map(r=>r[2])),y0=Math.min(...rs.map(r=>r[1])),y1=Math.max(...rs.map(r=>r[3]));
  box(I,[(x0+x1)/2,(y0+y1)/2,-.055],[x1-x0+.8,y1-y0+.8,.1],[.68,.76,.80]);
  for(const [a,b,c,d] of rs)box(I,[(a+c)/2,(b+d)/2,-.006],[c-a,d-b,.012],[.914,.945,.956]);
  for(let x=Math.ceil(2*x0)/2;x<=x1;x+=.5)rod([x,y0],[x,y1],.0004,.003,[.76,.84,.87]);
  for(let y=Math.ceil(2*y0)/2;y<=y1;y+=.5)rod([x0,y],[x1,y],.0004,.003,[.76,.84,.87]);
  const inside=(x,y)=>rs.some(r=>r[0]<=x&&r[1]<=y&&r[2]>=x&&r[3]>=y);
  for(const r of rs)for(const d of [0,1]){
   const m=1-d,z=Array.from(new Set(rs.flatMap(q=>[q[d],q[d+2]]))).sort((a,b)=>a-b);
   for(const v of [r[m],r[m+2]])for(let k=1;k<z.length;k++){
    const a=z[k-1],b=z[k],x=(a+b)/2;if(x<r[d]||x>r[d+2])continue;
    const p=(s,w)=>d?[w,s]:[s,w];
    const sign=v==r[m]?-1:1;
    if(!inside(...p(x,v+sign*.0001))){
     const sides=d?[.065,b-a,.135]:[b-a,.065,.135];box(I,[...p(x,v+sign*.0325),.067],sides,[.45,.58,.67]);
     rod(p(a,v),p(b,v),.136,.02,light)
    }
   }
  }
  for(const o of raw.map.objects||[]){const [l,b,r,t]=o.rect,[a,h]=o.z||[0,.65];box(I,[(l+r)/2,(t+b)/2,(a+h)/2],[r-l,t-b,h-a],o.kind==="overhang"?[.92,.66,.27]:[.91,.48,.31])}
  for(let i=1;i<raw.path.length;i++)rod(raw.path[i-1],raw.path[i],.004,.016,teal);
  for(let a of raw.heading_constraints){
   if(!raw.path[a.segment+1])continue;
   rod(at(a.segment,a.start_m),at(a.segment,a.end_m),.006,.025,gold);
   const start=degreesOf(a);
   for(let d=a.start_m+.15;d<a.end_m;d+=.45){
    const yaw=start+((a.end_angle_deg??a.angle_deg)-a.angle_deg)*Math.PI/180*(d-a.start_m)/(a.end_m-a.start_m);
    const p=at(a.segment,d),q=add(p,[.146*Math.cos(yaw),.146*Math.sin(yaw)]);
    rod(p,q,.007,.014,gold);for(let z of [-.55,.55])rod(q,add(q,[-.048*Math.cos(yaw+z),-.048*Math.sin(yaw+z)]),.008,.014,gold)
   }
  }
  return new Float32Array(mesh)
 }
 function chassis(fr,raw){
  if(!fr)return;
  const p=fr.pos,r=fr.r,center=[...p,r?r[25]:.0535],rot=r?r.slice(26,30):[Math.cos(fr.yaw/2),0,0,Math.sin(fr.yaw/2)];
  const T=u=>add(center,quat(rot,u));
  const shade=u=>add([p[0],p[1],.001],rz(fr.yaw,u));
  box(shade,[.012,.014,0],[.506,.393,.001],[.52,.64,.68]);
  box(T,[0,0,.1035],[.5,.4,.07],[.08,.37,.44]);
  box(T,[0,0,.14],[.495,.392,.003],[.06,.24,.33]);
  for(let side of [-1,1]){
   box(T,[0,.188*side,.142],[.46,.005,.002],teal);
   box(T,[.24,.135*side,.142],[.016,.076,.003],[.99,.92,.64]);
   box(T,[-.24,.135*side,.142],[.016,.076,.003],[.96,.32,.19]);
   box(u=>T(add([.077,.041*side,.143],rz(-side*.77,u))),[0,0,0],[.132,.023,.002],gold);
  }
  box(T,[-.02,0,.144],[.28,.026,.003],gold);
  const hubs=[[.185,.13],[.185,-.13],[-.185,.13],[-.185,-.13]];
  for(const [i,c] of hubs.entries()){
   const a=fr.angles?.[i]||0,roll=r?r[12+2*i]:0;
   const U=u=>T(add([...c,0],rz(a,u))),W=u=>U(ry(roll,u));
   box(U,[0,0,.044],[.035,.056,.049],[.5,.64,.68]);
   cylinder(W,.0535,.0205,i=>i%3===0?[.115,.16,.19]:[.051,.091,.12]);
   cylinder(W,.024,.0211,()=>[.58,.67,.7],20);
   for(let s of [-1,1]){
    box(W,[0,s*.0215,.012],[.006,.001,.019],gold);
    box(W,[0,s*.0217,-.012],[.006,.001,.019],dark)
   }
  }
  let end=add(p,[.42*Math.cos(fr.ref),.42*Math.sin(fr.ref)]);rod(p,end,.208,.005,gold);
  if(raw.heading_constraints.some(a=>a.axis==="device")){
   const yaw=fr.yaw+raw.device_yaw_deg*Math.PI/180,cyan=[.04,.77,.81];
   const at=add(p,[.50*Math.cos(yaw),.50*Math.sin(yaw)]);
   rod(p,at,.217,.009,cyan);
   for(const z of [-.52,.52])rod(at,add(at,[-.068*Math.cos(yaw+z),-.068*Math.sin(yaw+z)]),.217,.009,cyan)
  }
 }
 function render(list){gl.bufferData(gl.ARRAY_BUFFER,list,gl.DYNAMIC_DRAW);gl.drawArrays(gl.TRIANGLES,0,list.length/6)}
 function draw(raw,plan,fr,replay){
  if(!program||!canvas.clientWidth)return;
  const px=Math.min(2,devicePixelRatio||1);let w=Math.round(canvas.clientWidth*px),h=Math.round(canvas.clientHeight*px);
  if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h}
  gl.viewport(0,0,w,h);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  const center=[...(fr?.pos||raw.path[0]||[0,0]),.09];
  const eye=add(center,mul([Math.cos(el)*Math.cos(az),Math.cos(el)*Math.sin(az),Math.sin(el)],dist));
  const forward=unit(sub(center,eye)),right=unit(cross(forward,[0,0,1])),up=cross(right,forward);
  for(let [u,v] of Object.entries({eye,forward,right,up}))gl.uniform3fv(gl.getUniformLocation(program,u),v);
  gl.uniform1f(gl.getUniformLocation(program,"aspect"),w/h);
  if(last!==raw||!terrain){terrain=build(raw);last=raw}render(terrain);
  mesh=[];chassis(fr,raw);
  if(replay&&fr)for(let i=1;i<=fr.k;i+=7)rod(replay.series[i-1].slice(1,3),replay.series[Math.min(fr.k,i+6)].slice(1,3),.012,.008,[.19,.43,.94]);
  render(new Float32Array(mesh))
 }
 return {init,draw,reset(){last=null;az=-1.03;el=.55;dist=1.62},invalidate(){last=null}}
})();
