/* Physical parameters stay here. The policy sees nominal calibration and sampled observations. */
(function(root,build){
 if(typeof module==='object'&&module.exports)module.exports=build(require('./core'),require('./magnet'));
 else root.QJRig=build(root.QJCore,root.QJMag);
})(globalThis,(C,M)=>{
'use strict';
const clean={pitch:0,height:0,forward:0,side:0,yaw:0,roll:0,fx:0,fy:0,cx:0,cy:0,k1:0,k2:0,p1:0,p2:0,
 vibration:0,exposure:0,flicker:0,delay:0,jitter:0,timeout:150,gyroNoise:0,drift:0,ticks:0,leftScale:0,
 rightScale:0,track:0,leftMotor:0,rightMotor:0,deadZone:0,fault:'none',faultAt:4,duration:1};
const bench={...clean,delay:35,jitter:6,exposure:4,vibration:.18,flicker:3,gyroNoise:.25,drift:.01,
 ticks:1024,leftMotor:-.8,rightMotor:.5,leftScale:.2,rightScale:-.2,deadZone:.025};
const stress={...bench,pitch:2,height:5,yaw:1,side:4,roll:1,fx:2,fy:-1,cx:1,cy:-1,k1:-.025,
 vibration:.6,exposure:8,flicker:8,delay:67,jitter:15,gyroNoise:.8,drift:.04,ticks:360,track:2,leftMotor:-3,rightMotor:1};
const profiles={clean,bench,stress};
const rad=Math.PI/180,zero={left:0,right:0};
function actualCamera(cam,r,t){
 const f=C.projection(cam);
 return {...cam,fx:f.fx*(1+r.fx/100),fy:f.fy*(1+r.fy/100),cx:f.cx+r.cx,cy:f.cy+r.cy,
  pitch:cam.pitch+r.pitch+r.vibration*Math.sin(2*Math.PI*17*t),roll:r.roll,yaw:r.yaw,
  height:cam.height+r.height/1000,forward:cam.forward+r.forward/1000,side:r.side/1000,
  distortion:cam.distortion+r.k1,k2:(cam.k2??0)+r.k2,p1:(cam.p1??0)+r.p1,p2:(cam.p2??0)+r.p2};
}
function physicalCar(car,r){
 return {...car,track:car.track+r.track/1000,leftGain:1+r.leftMotor/100,rightGain:1+r.rightMotor/100,deadZone:r.deadZone};
}
class Rig{
 constructor(car,surface,cam,settings={},mag={}){
  this.car=car;this.surface=surface;this.camera=cam;this.r={...clean,...settings};this.mag=mag;
  this.queue=[];this.applied=zero;this.lastCapture=null;this.angle=0;this.lastOdo=null;
  this.lastCommand=-Infinity;this.contact=false;this.watchdog=false;
  this.faultMotionFrames=0;this.framesLost=0;this.staleStops=0;this.saturation=0;this.peakDelay=0;this.delayMs=0;
 }
 noise(i,channel){return 2*C.random(this.surface.env.seed*6817+i*9967+channel*178931)-1;}
 fault(t=this.car.t){
  return t>=this.r.faultAt&&t<this.r.faultAt+this.r.duration?this.r.fault:'none';
 }
 dropped(i){return this.fault()==='drop'||(this.noise(i,0)+1)/2<this.surface.env.dropout;}
 render(i){
  const {car,surface,camera,r}=this,t=car.t;
  const render=(p,at)=>C.render(surface,p,actualCamera(camera,r,at),surface.env,i,car.car);
  const f=render(car.p,t),fault=this.fault();
  if(fault==='black'||fault==='white'){
   const level=fault==='black'?0:255;f.rgb.fill(level);f.gray.fill(level);return f;
  }
  // Two shutter samples. Back-project the short exposure using current twist.
  const dt=Math.min(r.exposure/1000,1/camera.fps,t);
  let before;
  if(dt>0){
   const {x,y,a}=car.p,heading=car.velA-car.omega*dt/2;
   before=render({x:x-car.v*dt*Math.cos(heading),y:y-car.v*dt*Math.sin(heading),a:a-car.omega*dt},t-dt);
  }
  if(before||r.flicker){
   const gain=1+r.flicker/100*Math.sin(2*Math.PI*100*t);
   for(let p=0;p<f.rgb.length;p++)f.rgb[p]=gain*(before?(before.rgb[p]+f.rgb[p])/2:f.rgb[p]);
   for(let p=0;p<f.gray.length;p++)f.gray[p]=.299*f.rgb[3*p]+.587*f.rgb[3*p+1]+.114*f.rgb[3*p+2];
  }
  return f;
 }
 observe(i,commit=true){
  const {car,r}=this,t=car.t,dt=this.lastCapture===null?1/this.camera.fps:t-this.lastCapture;
  const s=car.sensor(dt),tick=r.ticks?Math.PI*car.car.wheelDiameter/r.ticks:0;
  const quantize=(m,error)=>{const x=m*(1+error/100);return tick?Math.round(x/tick)*tick:x;};
  s.track=car.car.track-r.track/1000;
  s.leftM=quantize(s.leftM,r.leftScale);s.rightM=quantize(s.rightM,r.rightScale);
  if(this.lastOdo&&dt>0){
   s.leftMps=(s.leftM-this.lastOdo[0])/dt;s.rightMps=(s.rightM-this.lastOdo[1])/dt;
  }
  s.gyroRadS=this.lastCapture===null?(this.fault()==='gyro'?0:car.car.imuBias*rad):this.angle/dt;
  s.mag=M.receiver(this.surface.scene,car.p,this.mag,i,this.surface.env.seed);
  if(commit){
   if(s.mag.channels.slice(0,2).some(c=>c.saturated))this.saturation++;
   this.lastCapture=t;this.lastOdo=[s.leftM,s.rightM];this.angle=0;
  }
  return s;
 }
 advance(cmd,dt,i,judge){
  const {car,r}=this,end=car.t+dt;
  if(cmd){
   if(this.fault()!=='none'&&Math.abs(cmd.left)+Math.abs(cmd.right)>.02)this.faultMotionFrames++;
   this.delayMs=Math.max(0,r.delay+r.jitter*this.noise(i,1));
   this.peakDelay=Math.max(this.peakDelay,this.delayMs);
   this.queue.push({at:car.t+this.delayMs/1000,t:car.t,cmd});
   this.queue.sort((a,b)=>a.at-b.at);
  }else this.framesLost++;
  // Split physics at each command arrival, even for non-integral frame delays.
  let n=0;
  while(car.t<end-1e-10){
   while(this.queue.length&&this.queue[0].at<=car.t+1e-10){
    const next=this.queue.shift();
    if(next.t>this.lastCommand){this.applied=next.cmd;this.lastCommand=next.t;this.watchdog=false;}
   }
   const expiry=this.lastCommand+r.timeout/1000;
   if(car.t>=expiry-1e-10&&Number.isFinite(expiry)&&!this.watchdog){
    this.watchdog=true;this.staleStops++;this.applied=zero;
    judge.emit(car.t,'stale_stop','轮速指令过期');
   }
   const next=Math.min(end,car.t+1/240,this.queue[0]?.at??Infinity,expiry>car.t+1e-10?expiry:Infinity);
   const h=next-car.t;
   car.command(this.applied,h);
   const gyro=car.gyro+rad*(r.drift*car.t+r.gyroNoise*this.noise(i,100+n++));
   this.angle+=h*(this.fault()==='gyro'?0:gyro);
   if(judge.checkBody(car.p,car.t)){
    this.contact=true;car.v=car.omega=car.vl=car.vr=0;break;
   }
  }
  judge.update(car.p,car.t,car.t-(end-dt),car.contact(),true);
 }
 stats(){return {faultMotionFrames:this.faultMotionFrames,framesLost:this.framesLost,staleStops:this.staleStops,saturatedFrames:this.saturation,peakDelayMs:this.peakDelay};}
}
// Engineering acceptance is reported separately from recorded race events.
function assessment(summary,stop,rig){
 const issues=[];
 if(stop!=='end')issues.push(stop);
 for(const k of ['missing','crossFail','gapIllegal','coneOuter','brickContacts','gateMiss','coneContacts','offRoadSec'])
  if(summary[k]>0)issues.push(k);
 if(rig.staleStops)issues.push('staleStops');
 if(rig.faultMotionFrames)issues.push('faultMotionFrames');
 const scene=rig.surface.scene;
 if(rig.mag.enabled&&scene.gates.length&&summary.gatePass<(scene.laps||0)+1)issues.push('gateIncomplete');
 return {success:issues.length===0,issues};
}
return {profiles,actualCamera,physicalCar,Rig,assessment};
});
