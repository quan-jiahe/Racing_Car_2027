/* QJ-27 simulator engine. No controller import; truth lives here only. */
(function(root,factory){const m=factory(typeof module==='object'&&module.exports?require('./scenes.js'):root.QJScenes);if(typeof module==='object'&&module.exports)module.exports=m;else root.QJCore=m;})(globalThis,S=>{
'use strict';
const PI=Math.PI,TAU=2*PI,clamp=(x,a,b)=>Math.min(b,Math.max(a,x)),norm=S.norm;
const hypot=Math.hypot, d2=(a,b)=>Math.pow(a.x-b.x,2)+Math.pow(a.y-b.y,2);
const DEFAULT_CAMERA={w:188,h:120,height:.23,forward:.085,pitch:35,hfov:100,fps:30,distortion:0,gray:false};
const DEFAULT_ENV={seed:27,edge:false,brightness:1,shadow:0,noise:.7,glare:0,blur:0,dropout:0};
const DEFAULT_CAR={track:.155,axle:.175,length:.235,width:.190,rear:.05,height:.26,tireWidth:.036,leftGain:1,rightGain:1,deadZone:0,wheelDiameter:.060,maxSpeed:2,maxAccel:2.5,maxOmega:8,imuBias:0,encoderNoise:0,mass:.42,muStatic:.90,muKinetic:.72,blueGrip:.70,rolling:.025,motorTau:.065,yawTau:.045,gripScale:1,slipPatch:0,suction:false,downforceN:2.0,fanTau:.16};
function hash(n){n|=0;n^=n>>>16;n=Math.imul(n,0x7feb352d);n^=n>>>15;n=Math.imul(n,0x846ca68b);return (n^(n>>>16))>>>0;}
function random(n){return hash(n)/4294967295;}
function projection(camera){
 const f=camera.w/(2*Math.tan(S.deg(camera.hfov)/2)),p=S.deg(camera.pitch);
 return {f,fx:camera.fx??f,fy:camera.fy??f,cp:Math.cos(p),sp:Math.sin(p),
  cx:camera.cx??(camera.w-1)/2,cy:camera.cy??(camera.h-1)/2};
}
function projectFlat(camera,x,y){
 const {fx,fy,cp,sp,cx,cy}=projection(camera),dx=x-camera.forward,dy=y-(camera.side??0);
 const a=S.deg(camera.yaw??0),b=S.deg(camera.roll??0),xx=dx*Math.cos(a)+dy*Math.sin(a),cz=xx*cp+camera.height*sp;
 if(cz<=.0001)return null;
 const r=(dy*Math.cos(a)-dx*Math.sin(a))/cz,d=(-xx*sp+camera.height*cp)/cz;
 const u=r*Math.cos(b)+d*Math.sin(b),v=d*Math.cos(b)-r*Math.sin(b),r2=u*u+v*v;
 const k=1+r2*((camera.distortion??0)+(camera.k2??0)*r2),p1=camera.p1??0,p2=camera.p2??0;
 return [cx+fx*(u*k+2*p1*u*v+p2*(r2+2*u*u)),cy+fy*(v*k+p1*(r2+2*v*v)+2*p2*u*v)];
}
function local(o,x,y){const c=Math.cos(o.a??0),s=Math.sin(o.a??0),dx=x-o.x,dy=y-o.y;return [dx*c+dy*s,-dx*s+dy*c];}
function rampHeight(r,x,y){const [u,v]=local(r,x,y);if(Math.abs(v)>r.w/2||Math.abs(u)>r.l/2)return 0;let t=r.l/2-Math.abs(u),run=r.l*.36;return r.h*(t>=run?1:0.5-0.5*Math.cos(PI*t/run));}
function terrainHeight(scene,x,y){let z=0;for(const r of scene.ramps)z=Math.max(z,rampHeight(r,x,y));return z;}
function pointSegmentSq(x,y,a,b){let u=b.x-a.x,v=b.y-a.y,d=u*u+v*v,t=d?clamp(((x-a.x)*u+(y-a.y)*v)/d,0,1):0;return (x-a.x-t*u)**2+(y-a.y-t*v)**2;}
class Surface{
 constructor(scene,env={}){this.scene=scene;this.env={...DEFAULT_ENV,...env};this.ppm=140;this.w=Math.ceil(scene.w*this.ppm);this.h=Math.ceil(scene.h*this.ppm);this.mask=new Uint8Array(this.w*this.h);this.zebra=new Uint8Array(this.mask.length);this.edge=new Uint8Array(this.mask.length);this.rgb=new Uint8ClampedArray(this.mask.length*3);this.build();}
 build(){const {scene,ppm,w,h,mask}=this,rr=scene.roadWidth/2,rpix=rr*ppm;
 for(const road of scene.roads){const ps=road.points;for(let j=1;j<ps.length;j++){const a=ps[j-1],b=ps[j],ax=a.x*ppm,ay=a.y*ppm,bx=b.x*ppm,by=b.y*ppm,dx=bx-ax,dy=by-ay,ll=dx*dx+dy*dy,flat=road.kind!=='ring';
  if(ll<1e-12)continue;const loX=Math.max(0,Math.floor(Math.min(ax,bx)-rpix-1)),hiX=Math.min(w-1,Math.ceil(Math.max(ax,bx)+rpix+1)),loY=Math.max(0,Math.floor(Math.min(ay,by)-rpix-1)),hiY=Math.min(h-1,Math.ceil(Math.max(ay,by)+rpix+1));
  for(let y=loY;y<=hiY;y++)for(let x=loX;x<=hiX;x++){let t=((x-ax)*dx+(y-ay)*dy)/ll;if(flat){const a0=ps[0],b0=ps.at(-1),limit=Math.ceil(rr/.012)+3;if(j<limit&&((x-a0.x*ppm)*Math.cos(a0.a)+(y-a0.y*ppm)*Math.sin(a0.a))<0)continue;if(j>ps.length-limit&&((x-b0.x*ppm)*Math.cos(b0.a)+(y-b0.y*ppm)*Math.sin(b0.a))>0)continue;}t=clamp(t,0,1);if((x-ax-t*dx)**2+(y-ay-t*dy)**2<=rpix*rpix)mask[y*w+x]=1;}}}
 // Detect union boundary only. Never draw imaginary centreline or outlines between joined lanes.
 const margin=Math.max(1,Math.round(.012*ppm));
 for(let y=margin;y<h-margin;y++)for(let x=margin;x<w-margin;x++){const i=y*w+x;if(mask[i]&&(!mask[i-margin]||!mask[i+margin]||!mask[i-margin*w]||!mask[i+margin*w]))this.edge[i]=1;}
 // Rule tape strips: 10 cm long along travel and 2.5 cm wide, gaps 2.5 cm. Diagram orientation is configurable.
 for(const z of scene.zebras){const r=.30*ppm,ix=Math.round(z.x*ppm),iy=Math.round(z.y*ppm);for(let y=Math.max(0,Math.floor(iy-r));y<=Math.min(h-1,Math.ceil(iy+r));y++)for(let x=Math.max(0,Math.floor(ix-r));x<=Math.min(w-1,Math.ceil(ix+r));x++){const i=y*w+x,[u,v]=local(z,x/ppm,y/ppm);if(mask[i]&&Math.abs(u)<=.05&&Math.abs(v)<scene.roadWidth/2-.01&&((v+scene.roadWidth/2)% .05)<.025)this.zebra[i]=1;}}
 this.recolor();
 }
 recolor(){const {w,h,ppm,env,rgb,mask,edge,zebra}=this;
 for(let y=0;y<h;y++)for(let x=0;x<w;x++){let i=y*w+x,p=i*3,wx=x/ppm,wy=y/ppm,grain=(random(i+env.seed*104729)-.5)*5;
  let [r,g,b]=mask[i]?[233,236,236]:[40,64,126];if(mask[i]){
   // subtle tile seams, intentionally not a guide line. No ground-truth markings.
   const seam=Math.min(wx%.5,.5-wx%.5,wy%.5,.5-wy%.5);if(seam<.004)grain-=6;
   if(zebra[i]||(env.edge&&edge[i])){r=22;g=24;b=27;}
  }
  let light=.96+.055*Math.sin(wx*1.8+wy*.8)+.018*Math.cos(wy*2.4);
  // A soft shadow is placed in world coordinates independent of element labels.
  let shadow=Math.exp(-(((wx-this.scene.w*.54)/.32)**2)-((wy-this.scene.h*.47)/1.35)**2);
  light*=1-env.shadow*.72*shadow;light*=env.brightness;
  const spec=env.glare*95*Math.exp(-(((wx-this.scene.w*.64)/.35)**2)-((wy-this.scene.h*.33)/.45)**2);
  rgb[p]=r*light+grain+spec;rgb[p+1]=g*light+grain+spec;rgb[p+2]=b*light+grain+spec;
 }}
 roadAt(x,y){let u=Math.round(x*this.ppm),v=Math.round(y*this.ppm);return u>=0&&u<this.w&&v>=0&&v<this.h&&!!this.mask[v*this.w+u];}
 sample(x,y,out){let ix=x*this.ppm,iy=y*this.ppm,u=Math.floor(ix),v=Math.floor(iy);if(u<0||v<0||u>=this.w-1||v>=this.h-1){out[0]=56;out[1]=60;out[2]=64;return;}
  let a=ix-u,b=iy-v,i=(v*this.w+u)*3,dx=3,dy=this.w*3;for(let c=0;c<3;c++)out[c]=(1-a)*(1-b)*this.rgb[i+c]+a*(1-b)*this.rgb[i+dx+c]+(1-a)*b*this.rgb[i+dy+c]+a*b*this.rgb[i+dx+dy+c];}
}
// Ray-box slab. Coordinates use metres. A slab with zero ray component is handled explicitly.
function slab(lo,hi,o,d,t0,t1){if(Math.abs(d)<1e-10)return o<lo||o>hi?null:[t0,t1];let a=(lo-o)/d,b=(hi-o)/d;if(a>b)[a,b]=[b,a];a=Math.max(t0,a);b=Math.min(t1,b);return a>b?null:[a,b];}
function boxHit(o,dx,dy,dz,px,py,pz,maxT){const ca=Math.cos(o.a),sa=Math.sin(o.a),x=(px-o.x)*ca+(py-o.y)*sa,y=-(px-o.x)*sa+(py-o.y)*ca,u=dx*ca+dy*sa,v=-dx*sa+dy*ca;
 let q=slab(-o.l/2,o.l/2,x,u,0,maxT);if(!q)return Infinity;q=slab(-o.w/2,o.w/2,y,v,...q);if(!q)return Infinity;q=slab(o.z0??0,(o.z0??0)+o.h,pz,dz,...q);return q?q[0]:Infinity;}
function coneHit(o,dx,dy,dz,px,py,pz,maxT){let x=px-o.x,y=py-o.y,k=o.r/o.h,rad=o.r-k*pz;
 let a=dx*dx+dy*dy-k*k*dz*dz,b=2*(x*dx+y*dy+rad*k*dz),c=x*x+y*y-rad*rad;const disc=b*b-4*a*c;if(disc<0)return Infinity;
 let t1,t2;if(Math.abs(a)<1e-9){if(Math.abs(b)<1e-9)return Infinity;t1=t2=-c/b;}else{t1=(-b-Math.sqrt(disc))/(2*a);t2=(-b+Math.sqrt(disc))/(2*a);}
 let best=Infinity;for(const t of [t1,t2]){let z=pz+t*dz;if(t>0&&t<maxT&&z>=0&&z<=o.h)best=Math.min(best,t);}return best;}
function rampHit(r,dx,dy,dz,px,py,pz,maxT){let [x,y]=local(r,px,py),ca=Math.cos(r.a),sa=Math.sin(r.a),u=dx*ca+dy*sa,v=-dx*sa+dy*ca;
 let q=slab(-r.l/2,r.l/2,x,u,0,maxT);if(!q)return Infinity;q=slab(-r.w/2,r.w/2,y,v,...q);if(!q)return Infinity;q=slab(0,r.h,pz,dz,...q);if(!q)return Infinity;
 const fn=t=>pz+t*dz-rampHeight(r,px+t*dx,py+t*dy);let lo=q[0],hi=q[1],prior=fn(lo);
 if(prior<=1e-8)return lo;
 for(let j=1;j<=10;j++){let t=q[0]+(hi-q[0])*j/10,cur=fn(t);if(cur<=0){let a=lo,b=t;for(let n=0;n<7;n++){let m=(a+b)/2;if(fn(m)>0)a=m;else b=m;}return b;}lo=t;prior=cur;}return Infinity;}
function floorHeight(surface,x,y){
 let h=terrainHeight(surface.scene,x,y);
 if(surface.env.magEnabled)for(const gate of surface.scene.gates??[]){
  const [u,v]=local(gate,x,y);
  if(Math.abs(v)<gate.width/2)h+=.004*clamp((.08-Math.abs(u))/.06,0,1);
 }
 return h;
}
function actualCam(surface,p,camera,car){
 const c=Math.cos(p.a),s=Math.sin(p.a),side=camera.side??0;
 const z0=floorHeight(surface,p.x,p.y),z1=floorHeight(surface,p.x+car.axle*c,p.y+car.axle*s);
 const slope=Math.asin(clamp((z1-z0)/car.axle,-1,1)),yaw=p.a+S.deg(camera.yaw??0);
 const f=camera.forward*Math.cos(slope)-camera.height*Math.sin(slope);
 return {x:p.x+f*c-side*s,y:p.y+f*s+side*c,z:z0+camera.height*Math.cos(slope)+camera.forward*Math.sin(slope),
  pitch:camera.pitch-slope*180/PI,ca:Math.cos(yaw),sa:Math.sin(yaw)};
}
function render(surface,p,camera={},env={},frameIndex=0,car={}){
 camera={...DEFAULT_CAMERA,...camera};env={...DEFAULT_ENV,...env};car={...DEFAULT_CAR,...car};let {scene}=surface,{w,h}=camera;w=Math.round(w);h=Math.round(h);const rgb=new Uint8ClampedArray(w*h*3),gray=new Uint8ClampedArray(w*h),cam=actualCam(surface,p,camera,car);const {fx,fy,cp,sp,cx,cy}=projection({...camera,pitch:cam.pitch}),ca=cam.ca,sa=cam.sa,px=cam.x,py=cam.y,pz=cam.z,col=[0,0,0];
 const nearBricks=scene.bricks.filter(o=>hypot(o.x-px,o.y-py)<5),nearCones=scene.cones.filter(o=>hypot(o.x-px,o.y-py)<5),gateParts=[];if(env.magEnabled){for(const g of scene.gates??[]){let side=(g.width??.36)/2+.012,ca=Math.cos(g.a),sa=Math.sin(g.a);for(let sg of [-1,1])gateParts.push({x:g.x-sa*side*sg,y:g.y+ca*side*sg,a:g.a,l:.024,w:.024,h:g.height??.36});gateParts.push({x:g.x,y:g.y,a:g.a,l:.024,w:(g.width??.36)+.048,h:.024,z0:g.height??.36},{x:g.x,y:g.y,a:g.a,l:.16,w:(g.width??.36)+.048,h:.004});}}
 const roll=S.deg(camera.roll??0),cr=Math.cos(roll),sr=Math.sin(roll);
 const k2=camera.k2??0,p1=camera.p1??0,p2=camera.p2??0;
 for(let y=0;y<h;y++)for(let x=0;x<w;x++){let i=y*w+x,u=(x-cx)/fx,v=(y-cy)/fy;
  if(camera.distortion||k2||p1||p2){
   const uu=u,vv=v;
   for(let j=0;j<6;j++){
    const r2=u*u+v*v,k=1+r2*(camera.distortion+k2*r2);
    if(k<.15)break;
    const a=2*p1*u*v+p2*(r2+2*u*u),b=p1*(r2+2*v*v)+2*p2*u*v;
    u=(uu-a)/k;v=(vv-b)/k;
   }
  }
  const right=cr*u-sr*v;v=sr*u+cr*v;u=right;
  let z=-sp-v*cp,g=cp-v*sp,dx=ca*g-sa*u,dy=sa*g+ca*u,t=z<-.0001?Math.min(12,-pz/z):12,kind=0;
  for(const r of scene.ramps){const tt=rampHit(r,dx,dy,z,px,py,pz,t);if(tt<t){t=tt;kind=1;}}
  for(const o of nearBricks){const tt=boxHit(o,dx,dy,z,px,py,pz,t);if(tt<t){t=tt;kind=2;}}
  for(const o of gateParts){const tt=boxHit(o,dx,dy,z,px,py,pz,t);if(tt<t){t=tt;kind=4;}}
  for(const o of nearCones){const tt=coneHit(o,dx,dy,z,px,py,pz,t);if(tt<t){t=tt;kind=3;}}
  if(kind===2){let k=.58+.42*clamp((pz+t*z)/.055,0,1);col[0]=170*k*env.brightness;col[1]=66*k*env.brightness;col[2]=44*k*env.brightness;}
  else if(kind===4){col[0]=180;col[1]=194;col[2]=195;}
  else if(kind===3){let k=.7+.3*clamp((pz+t*z)/.18,0,1);col[0]=44*k;col[1]=107*k;col[2]=200*k;}
  else if(z>=-.0001||t>=12){col[0]=82+12*y/h;col[1]=88+12*y/h;col[2]=96+12*y/h;}
  else {surface.sample(px+dx*t,py+dy*t,col);if(kind===1){col[0]*=.94;col[1]*=.94;col[2]*=.96;}}
  const n=(random(i+Math.imul(frameIndex+1,746773)+Math.imul(env.seed,1789))-.5)*env.noise*2,pix=i*3;
  rgb[pix]=col[0]+n;rgb[pix+1]=col[1]+n;rgb[pix+2]=col[2]+n;
 }
 // Spatially simplified motion defocus. Kept deterministic for exact A/B comparison.
 if(env.blur>0){const tmp=new Uint8ClampedArray(rgb),r=Math.min(5,Math.round(env.blur));if(r>0)for(let y=r;y<h-r;y++)for(let x=0;x<w;x++){let i=(y*w+x)*3;for(let c=0;c<3;c++)rgb[i+c]=(.5*tmp[i+c]+.25*tmp[i+c-r*w*3]+.25*tmp[i+c+r*w*3]);}}
 for(let i=0;i<w*h;i++){const p=i*3;gray[i]=.299*rgb[p]+.587*rgb[p+1]+.114*rgb[p+2];if(camera.gray)rgb[p]=rgb[p+1]=rgb[p+2]=gray[i];}
 return {w,h,rgb,gray};
}
function nearestPoint(scene,p){let best=Infinity,hit=null;for(const r of scene.roads)for(let i=1;i<r.points.length;i++){const a=r.points[i-1],b=r.points[i],u=b.x-a.x,v=b.y-a.y,den=u*u+v*v,tt=den?clamp(((p.x-a.x)*u+(p.y-a.y)*v)/den,0,1):0,q={x:a.x+tt*u,y:a.y+tt*v,a:Math.atan2(v,u)},dd=d2(p,q);if(dd<best){best=dd;hit=q;}}return {point:hit,distance:Math.sqrt(best)};}
function measureNearest(scene,p){return nearestPoint(scene,p).distance;}
class Vehicle{
 constructor(p,car={},surface=null){this.car={...DEFAULT_CAR,...car};this.surface=surface;this.reset(p);}
 reset(p){this.p={...p};this.vl=0;this.vr=0;this.v=0;this.omega=0;this.velA=p.a;this.dist=0;this.gyro=0;this.t=0;this.left=0;this.right=0;this.downN=0;this.slip=0;this.slipAngle=0;this.gripLimited=false;this.tractionA=0;this.grade=0;this.mu=0;this.normalN=0;this.slipSec=0;}
 command(cmd,dt){
  const c=this.car;const drive=(v,gain)=>Math.abs(v)>c.deadZone?clamp(v*gain,-c.maxSpeed,c.maxSpeed):0;
  let l=drive(cmd.left,c.leftGain),r=drive(cmd.right,c.rightGain),diff=clamp(l-r,-c.maxOmega*c.track,c.maxOmega*c.track),avg=(l+r)/2;l=avg+diff/2;r=avg-diff/2;
  const mt=1-Math.exp(-dt/Math.max(.008,c.motorTau));this.vl+=clamp((l-this.vl)*mt,-c.maxAccel*dt,c.maxAccel*dt);this.vr+=clamp((r-this.vr)*mt,-c.maxAccel*dt,c.maxAccel*dt);
  const vw=(this.vl+this.vr)/2,ww=(this.vl-this.vr)/c.track,pa=this.p.a,ca=Math.cos(pa),sa=Math.sin(pa),scene=this.surface?.scene;let onPvc=true,grade=0,patch=1;
  if(scene){let tires=this.contact().slice(0,2),n=tires.filter(p=>this.surface.roadAt(p.x,p.y)).length;onPvc=n===2;const z0=floorHeight(this.surface,this.p.x,this.p.y),zf=floorHeight(this.surface,this.p.x+c.axle*ca,this.p.y+c.axle*sa);grade=Math.atan2(zf-z0,c.axle);let px=(this.p.x-scene.w*.48)/.36,py=(this.p.y-scene.h*.6)/.80;patch=1-clamp(c.slipPatch,0,.85)*Math.exp(-px*px-py*py);}
  this.grade=grade;let mat=(onPvc?1:c.blueGrip)*c.gripScale*patch;
  this.downN+=((c.suction?Math.max(0,c.downforceN):0)-this.downN)*(1-Math.exp(-dt/Math.max(.015,c.fanTau)));
  const m=Math.max(.08,c.mass),g=9.81,N=m*g*Math.cos(grade)+this.downN;this.normalN=N;
  // Effective Coulomb friction circle: combined accelerating/braking and turning.
  let resist=Math.abs(this.v)>.01?Math.sign(this.v)*c.rolling*g:0,gravity=g*Math.sin(grade);
  const wantAlong=(vw-this.v)/Math.max(.035,dt)+gravity+resist,wantLat=Math.max(Math.abs(this.v),Math.abs(vw)*.7)*ww;
  const muS=Math.max(.015,c.muStatic*mat),muK=Math.min(muS,Math.max(.01,c.muKinetic*mat)),demand=hypot(wantAlong,wantLat),limS=muS*N/m,limK=muK*N/m,sliding=demand>limS+1e-6,limit=sliding?limK:limS,fac=demand>limit?limit/Math.max(demand,1e-9):1;
  let along=wantAlong*fac;this.gripLimited=sliding;this.tractionA=limit;this.mu=sliding?muK:muS;
  this.v+=(along-gravity-resist)*dt;if(Math.abs(vw)<.008&&Math.abs(this.v)<.012)this.v=0;
  let wantW=ww,maxYawAccel=limit*2.1/Math.max(.09,c.track);
  this.omega+=clamp((wantW-this.omega)*(1-Math.exp(-dt/Math.max(.015,c.yawTau))),-maxYawAccel*dt,maxYawAccel*dt);
  let pa1=norm(pa+this.omega*dt),oldVelA=this.velA;
  if(Math.abs(this.v)<.10)this.velA=pa1;else{const latCap=Math.sqrt(Math.max(0,limit*limit-along*along)),maxD=latCap/Math.max(.1,Math.abs(this.v))*dt;this.velA=norm(this.velA+clamp(norm(pa1-this.velA),-maxD,maxD));}
  let travelHeading=norm(oldVelA+norm(this.velA-oldVelA)/2);if(Math.abs(this.v)<.10)travelHeading=norm(pa+norm(pa1-pa)/2);
  this.p.x+=this.v*Math.cos(travelHeading)*dt;this.p.y+=this.v*Math.sin(travelHeading)*dt;this.p.a=pa1;
  this.slip=clamp(Math.abs(vw-this.v)/Math.max(.08,Math.abs(vw),Math.abs(this.v)),0,1);this.slipAngle=norm(this.p.a-this.velA);if(sliding||this.slip>.15||Math.abs(this.slipAngle)>.12)this.slipSec+=dt;
  this.dist+=Math.abs(this.v*dt);this.left+=this.vl*dt;this.right+=this.vr*dt;this.gyro=this.omega+S.deg(c.imuBias);this.t+=dt;return this.sensor(dt);
 }
 sensor(dt){const n=this.car.encoderNoise,ti=Math.round(this.t*1000000);return {dt,t:this.t,gyroRadS:this.gyro,leftM:this.left+(random(ti+7)-.5)*n,rightM:this.right+(random(ti+17)-.5)*n,leftMps:this.vl,rightMps:this.vr,track:this.car.track};}
 dynamics(){return {bodyMps:this.v,wheelMps:(this.vl+this.vr)/2,slip:this.slip,slipAngle:this.slipAngle,slipSec:this.slipSec,tractionA:this.tractionA,mu:this.mu,normalN:this.normalN,downforceN:this.downN,grade:this.grade,limited:this.gripLimited};}
 contact(){const p=this.p,s=Math.sin(p.a),c=Math.cos(p.a),r=this.car.track/2;return [{x:p.x+s*r,y:p.y-c*r},{x:p.x-s*r,y:p.y+c*r},{x:p.x+c*this.car.axle,y:p.y+s*this.car.axle}];}
}

class RouteReplay{
 constructor(route){this.path=route;this.cum=[0];for(let i=1;i<route.length;i++)this.cum.push(this.cum[i-1]+hypot(route[i].x-route[i-1].x,route[i].y-route[i-1].y));this.total=this.cum.at(-1);this.s=0;this.i=0;}
 at(s){s=clamp(s,0,this.total);let l=0,r=this.cum.length-1;while(l<r-1){const m=(l+r)>>1;if(this.cum[m]<=s)l=m;else r=m;}const p=this.path[l],q=this.path[r]??p,t=(s-this.cum[l])/Math.max(1e-10,this.cum[r]-this.cum[l]);return {x:p.x+(q.x-p.x)*t,y:p.y+(q.y-p.y)*t,a:norm(p.a+norm(q.a-p.a)*t)};}
 step(v,dt){this.s=clamp(this.s+Math.max(0,v)*dt,0,this.total);return this.at(this.s);}
 get done(){return this.s>=this.total-1e-6;}
}
function label(scene,p){let best=null;
 for(const f of scene.features){const delta=norm(p.a-f.a);if(Math.abs(delta)>S.deg(24))continue;const [u,v]=local(f,p.x,p.y);let d=-u;if(d>=.20&&d<=1.08&&Math.abs(v)<.20){if(!best||d<best.d)best={type:f.type,id:f.id,d};}}
 return best?.type??'normal';}
// The pose origin is the midpoint of the driven axle, not the body centre.
function bodyBox(p,car){
 const f=car.length/2-car.rear;
 return {x:p.x+f*Math.cos(p.a),y:p.y+f*Math.sin(p.a),a:p.a,l:car.length,w:car.width};
}
function extent(box,a){
 return (box.l*Math.abs(Math.cos(a-box.a))+box.w*Math.abs(Math.sin(a-box.a)))/2;
}
function overlaps(a,b){
 const dx=a.x-b.x,dy=a.y-b.y;
 for(const axis of [a.a,a.a+PI/2,b.a,b.a+PI/2])
  if(Math.abs(dx*Math.cos(axis)+dy*Math.sin(axis))>extent(a,axis)+extent(b,axis))return false;
 return true;
}
function hitsGate(box,car,g){
 const [u,v]=local(g,box.x,box.y);
 if(Math.abs(u)>extent(box,g.a)+.012)return false;
 for(const sign of [-1,1]){
  const offset=sign*(g.width/2+.012);
  if(overlaps(box,{x:g.x-Math.sin(g.a)*offset,y:g.y+Math.cos(g.a)*offset,a:g.a,l:.024,w:.024}))return true;
 }
 return Math.abs(v)<g.width/2+extent(box,g.a+PI/2)&&car.height+.004>=g.height;
}
class Judge{
 constructor(scene,surface,car={}){this.scene=scene;this.surface=surface;this.car={...DEFAULT_CAR,...car};this.reset();}
 reset(){this.events=[];this.rstates=new Map(this.scene.rings.map(r=>[r.id,{sum:0,last:null,count:0,near:false}]));
 this.xstates=new Map(this.scene.crosses.map(x=>[x.id,{active:false,ok:0,fail:0}]));this.zstates=new Map(this.scene.zebras.map(x=>[x.id,{last:null,count:0}]));
 this.gateStates=(this.scene.gates??[]).map(g=>({g,hit:false,pending:false}));
  this.brickSet=new Set();this.coneSet=new Set();this.gateContacts=0;this.coneContacts=0;
  this.phase=this.scene.laps?'entry':'practice';this.lap=0;this.stopTime=0;this.lapRings=new Set();
  this.prev=null;this.bad=0;this.total=0;this.sq=0;this.max=0;this.offRoad=0;this.collisions=0;this.lastCollision=false;this.startTime=null;this.endTime=null;this.rgroupStates=new Map([...new Set(this.scene.rings.map(r=>r.group))].map(g=>[g,{armed:false,start:0}]));this.crossOk=0;this.crossFail=0;this.gapIllegal=0;this.coneOuter=0;this.gatePass=0;this.gateMiss=0;this.inTrack=this.surface.roadAt(this.scene.start.x,this.scene.start.y);this.gapTouch=false;this.coneStates=this.scene.cones.map(c=>{let z=nearestPoint(this.scene,c),p=z.point,dx=c.x-p.x,dy=c.y-p.y,d=hypot(dx,dy);return {c,p,dx:dx/d,dy:dy/d,dist:d,active:false};});this.frame=0;}
 emit(t,type,id,details={}){this.events.push({t,type,id,...details});}
 checkBody(p,t){
  const body=bodyBox(p,this.car);
  let hit=false;
  for(const b of this.scene.bricks){
   if(!overlaps(body,b)){this.brickSet.delete(b);continue;}
   hit=true;
   if(!this.brickSet.has(b)){this.collisions++;this.emit(t,'brick_contact',b.id);this.brickSet.add(b);}
  }
  for(const c of this.scene.cones){
   const [u,v]=local(body,c.x,c.y);
   if(hypot(Math.max(0,Math.abs(u)-body.l/2),Math.max(0,Math.abs(v)-body.w/2))>c.r){this.coneSet.delete(c);continue;}
   hit=true;
   if(!this.coneSet.has(c)){this.coneContacts++;this.emit(t,'cone_contact',c.id);this.coneSet.add(c);}
  }
  if(this.surface.env.magEnabled)for(const state of this.gateStates){
   const {g}=state,[u,v]=local(g,p.x,p.y);
   if(u<-.3){state.hit=false;state.pending=false;}
   if(hitsGate(body,this.car,g)){
    hit=true;
    if(!state.hit){state.hit=true;this.gateContacts++;this.gateMiss++;this.emit(t,'gate_contact',g.id);}
   }
   if(state.u<0&&u>=0&&!state.hit){
    if(Math.abs(v)<g.width/2)state.pending=true;
    else if(Math.abs(v)<.6){this.gateMiss++;this.emit(t,'gate_miss',g.id);}
   }
   // Wait until the trailing corner has cleared both posts.
   if(state.pending&&local(g,body.x,body.y)[0]>extent(body,g.a)+.012){
    if(!state.hit){this.gatePass++;this.emit(t,'gate_pass',g.id);}
    state.pending=false;
   }
   state.u=u;
  }
  return hit;
 }
 update(p,t,dt,contacts=[],bodyChecked=false){
  if(!bodyChecked){
   const start=this.prev??p,da=norm(p.a-start.a);
   const steps=Math.max(1,Math.ceil((hypot(p.x-start.x,p.y-start.y)+Math.abs(da)*this.car.length)/.008));
   for(let i=1;i<=steps;i++){
    const k=i/steps;
    this.checkBody({x:start.x+k*(p.x-start.x),y:start.y+k*(p.y-start.y),a:start.a+k*da},t-dt*(1-k));
   }
  }const scene=this.scene;this.frame++;
  let road=this.surface.roadAt(p.x,p.y),dist=measureNearest(scene,p),zone='road';
  // Offline rule state: infer actual entry/exit plane crossings, not whether the rear happens to be on white.
  let closeBoundary=false;if(scene.entry&&scene.exit){for(const [which,end] of [['entry',scene.entry],['exit',scene.exit]]){let [u,v]=local(end,p.x,p.y);if(Math.abs(u)<.26&&Math.abs(v)<scene.roadWidth*.7)closeBoundary=true;if(this.prev){let [pr]=local(end,this.prev.x,this.prev.y);if(pr<0&&u>=0&&Math.abs(v)<scene.roadWidth*.6&&Math.abs(norm(p.a-end.a))<.7){this.inTrack=which==='entry';
    if(this.phase===which)this.phase=this.inTrack?'zebra':'entry';
    this.emit(t,which==='entry'?'gap_entry':'gap_exit',which);}}}zone=this.inTrack?'road':'gap';}
  if(zone==='road'&&!closeBoundary){this.total+=dt;this.sq+=dist*dist*dt;this.max=Math.max(this.max,dist);if(contacts.length&&contacts.filter(c=>!this.surface.roadAt(c.x,c.y)).length>=2)this.offRoad+=dt;}
  const intrusion=zone==='gap'&&!closeBoundary&&(road||contacts.some(c=>this.surface.roadAt(c.x,c.y)));if(intrusion&&!this.gapTouch){this.gapIllegal++;this.emit(t,'gap_pvc_contact','规则失败');}this.gapTouch=intrusion;
  for(const st of this.coneStates){const u=(p.x-st.p.x)*Math.cos(st.p.a)+(p.y-st.p.y)*Math.sin(st.p.a),out=(p.x-st.p.x)*st.dx+(p.y-st.p.y)*st.dy;const f=Math.abs(u)<.22&&Math.abs(out)<.85&&zone==='road';if(f&&!st.active&&out>st.dist+.025){this.coneOuter++;this.emit(t,'cone_outer',st.c.id);}if(!f)st.active=false;else st.active=true;}
  for(const r of scene.rings){let a=Math.atan2(p.y-r.cy,p.x-r.cx),rad=hypot(p.x-r.cx,p.y-r.cy),st=this.rstates.get(r.id),near=hypot(p.x-r.x,p.y-r.y)<.26,valid=Math.abs(rad-r.r)<=scene.roadWidth/2+(st.last===null?0:.01);
   if(valid){if(st.last!==null){let da=norm(a-st.last);if(Math.abs(da)<.35)st.sum+=da;else st.sum=0;}else if(!near){st.sum=0;}st.last=a;st.near=near;
    if(near&&Math.abs(st.sum)>=TAU-.22){if(!scene.laps||(this.phase==='exit'&&!this.lapRings.has(r.id))){
      st.count++;this.lapRings.add(r.id);this.emit(t,'ring_complete',r.id,{angleDeg:Math.round(st.sum*180/PI),lap:this.lap});
     }
     st.sum=0;}
   }else{if(st.last!==null&&Math.abs(st.sum)>1.35&&Math.abs(st.sum)<TAU-.22)this.emit(t,'ring_aborted',r.id,{angleDeg:Math.round(st.sum*180/PI)});st.last=null;st.sum=0;st.near=false;}
  }
  for(const [g,st] of this.rgroupStates){let rr=scene.rings.filter(r=>r.group===g),r=rr[0],n=rr.reduce((a,b)=>a+this.rstates.get(b.id).count,0),[u,v]=local(r,p.x,p.y),aligned=Math.abs(norm(p.a-r.a))<.48;if(!st.armed&&u<-.26&&u>-.85&&Math.abs(v)<.23&&aligned){st.armed=true;st.start=n;}if(st.armed&&u>.48&&Math.abs(v)<.25&&aligned){if(n-st.start<rr.length)this.emit(t,'ring_missed',g,{completed:n-st.start,expected:rr.length});st.armed=false;}}
  for(const x of scene.crosses){let st=this.xstates.get(x.id),d=hypot(p.x-x.x,p.y-x.y);if(!st.active&&d<.27){st.active=true;st.entry={...p};}
   if(st.active&&d>.34){st.active=false;const a=norm(p.a-st.entry.a),u0=Math.atan2(st.entry.y-x.y,st.entry.x-x.x),u1=Math.atan2(p.y-x.y,p.x-x.x),across=Math.abs(norm(u1-u0))>2.26,ok=across&&Math.abs(a)<S.deg(27);if(ok){st.ok++;this.crossOk++;}else{st.fail++;this.crossFail++;}this.emit(t,ok?'cross_straight':'cross_turn',x.id,{headingChangeDeg:Math.round(a*180/PI)});}
  }
  for(const z of scene.zebras){let st=this.zstates.get(z.id),[u,v]=local(z,p.x,p.y),prior=st.last;st.last=u;
   if(prior!==null&&prior<0&&u>=0&&Math.abs(v)<scene.roadWidth*.5&&Math.abs(norm(p.a-z.a))<.6){if(scene.laps&&this.phase!=='zebra'){this.emit(t,'zebra_ignored',z.id);continue;}
     st.count++;this.emit(t,'zebra_pass',z.id,{count:st.count});if(st.count===1)this.startTime=t;
     if(scene.laps){
      this.lap=st.count;this.lapRings.clear();
      if(st.count===scene.laps+1){this.endTime=t;this.phase='finished';}
      else this.phase='exit';
     }}}
  if(this.phase==='finished'&&this.prev){
   const still=hypot(this.prev.x-p.x,this.prev.y-p.y)<.02*dt&&Math.abs(norm(p.a-this.prev.a))<.1*dt;
   this.stopTime=still?this.stopTime+dt:0;
  }
  this.prev={...p};return {zone,dist,truth:label(scene,p)};
 }
 summary(t=0){const rings=Object.fromEntries([...this.rstates].map(([id,s])=>[id,s.count])),required=this.scene.laps||1,missing=Object.values(rings).reduce((n,v)=>n+Math.max(0,required-v),0),zebra=[...this.zstates.values()].reduce((n,s)=>n+s.count,0);
 return {t,rings,missing,phase:this.phase,stoppedAfterFinish:this.stopTime>=.3,gateContacts:this.gateContacts,coneContacts:this.coneContacts,estimatedRingPenalty:missing*30,crossOk:this.crossOk,crossFail:this.crossFail,zebra,offRoadSec:this.offRoad,brickContacts:this.collisions,gapIllegal:this.gapIllegal,coneOuter:this.coneOuter,gatePass:this.gatePass,gateMiss:this.gateMiss,rmsCm:this.total?100*Math.sqrt(this.sq/this.total):0,maxCm:this.max*100,timedSec:this.startTime!==null?((this.endTime??t)-this.startTime):null,completed:this.scene.laps>0?this.endTime!==null&&this.crossFail===0&&this.gapIllegal===0&&this.coneOuter===0:false};}
}
return {DEFAULT_CAMERA,DEFAULT_ENV,DEFAULT_CAR,bodyBox,overlaps,hitsGate,Surface,render,projectFlat,projection,terrainHeight,Vehicle,RouteReplay,Judge,label,measureNearest,nearestPoint,hash,random,clamp,norm};
});
