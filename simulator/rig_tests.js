'use strict';
const assert=require('node:assert/strict');
const S=require('./scenes'),C=require('./core'),R=require('./rig'),M=require('./magnet');
const near=(a,b,t=1e-8)=>assert.ok(Math.abs(a-b)<t,a+' != '+b);
const drive={left:.6,right:.6},dt=1/30;
function setup(name='straight',params={},carSettings={}){
 const scene=S.make(name),surface=new C.Surface(scene,{magEnabled:!!scene.gates.length});
 const r={...R.profiles.clean,...params},car=new C.Vehicle(scene.start,R.physicalCar({...C.DEFAULT_CAR,...carSettings},r),surface);
 const rig=new R.Rig(car,surface,C.DEFAULT_CAMERA,r,{enabled:surface.env.magEnabled});
 const judge=new C.Judge(scene,surface,car.car);
 return {scene,surface,car,rig,judge};
}
module.exports=function(check){
 check('camera calibration independent of pose, lens errors and seeded shutter',()=>{
  const a=setup(),b=setup('straight',{...R.profiles.stress});
  const baseline=a.rig.render(1),shifted=b.rig.render(1);
  assert.deepEqual(b.rig.camera,C.DEFAULT_CAMERA);
  assert.notDeepEqual(baseline.gray,shifted.gray);
  assert.deepEqual(shifted.gray,b.rig.render(1).gray);
  const lens=R.actualCamera(C.DEFAULT_CAMERA,b.rig.r,0);
  near(lens.pitch,37);near(lens.height,.235);near(lens.cx,94.5);
  const [x,y]=C.projectFlat(lens,.55,0);
  assert.ok(shifted.gray[Math.round(y)*lens.w+Math.round(x)]>160);
 });
 check('fractional delay, held output, command expiry and frame loss',()=>{
  const {car,rig,judge}=setup('straight',{delay:45,timeout:90});
  rig.observe(1);rig.advance(drive,dt,1,judge);near(car.v,0);
  rig.advance(null,dt,2,judge);assert.ok(car.v>0);near(rig.applied.left,.6);
  rig.advance(null,dt,3,judge);near(rig.applied.left,0);
  near(judge.events.find(e=>e.type==='stale_stop').t,.09);
  near(rig.observe(4).dt,.1);assert.equal(rig.framesLost,2);
 });
 check('integrated yaw and quantized encoders across missing camera frames',()=>{
  const {car,rig,judge}=setup('straight',{ticks:320,track:3},{imuBias:1});
  const initial=rig.observe(1);
  near(initial.track,.155);near(car.car.track,.158);
  for(let i=1;i<=4;i++)rig.advance(i===1?{left:.55,right:.2}:null,dt,i,judge);
  const s=rig.observe(5);
  near(s.dt,4*dt);near(s.gyroRadS*s.dt,car.p.a+s.dt*Math.PI/180);
  const n=s.leftM*320/(Math.PI*.06);near(n,Math.round(n));near(s.leftMps,s.leftM/s.dt);
  assert.ok(!('pose' in s)&&!('pitch' in s)&&!('fault' in s));
 });
 check('sensor fault injection affects measurements, not policy code',()=>{
  const {rig}=setup('straight',{faultAt:0,duration:1,fault:'white'});
  assert.ok(rig.render(1).gray.every(v=>v===255));
  rig.r.fault='black';assert.ok(rig.render(1).rgb.every(v=>v===0));
  rig.r.fault='drop';assert.ok(rig.dropped(1));
 });
 check('swept body cannot clear 360 mm gate at 95 mm offset or with tall body',()=>{
  function crossing(offset,height=.26){
   const {scene,judge}=setup('magnetic',{}, {height}),g=scene.gates[0];
   for(const d of [-.33,.2])judge.update({x:g.x+d,y:g.y+offset,a:0},d+.33,.53);
   return judge.summary();
  }
  assert.equal(crossing(.08).gatePass,1);
  for(const j of [crossing(.095),crossing(0,.36)]){assert.equal(j.gatePass,0);assert.equal(j.gateContacts,1);}
 });
 check('front overhang, rotated brick contact and physical stop',()=>{
  const {scene,car,rig,judge}=setup('obstacle'),b=scene.bricks[0];
  assert.ok(C.overlaps(C.bodyBox({x:b.x-.25,y:b.y-.13,a:.2},car.car),b));
  car.p.y=b.y-.13;
  for(let i=1;i<80&&!rig.contact;i++)rig.advance(drive,dt,i,judge);
  assert.ok(rig.contact);assert.equal(judge.summary().brickContacts,1);
  near(car.v,0);assert.ok(car.p.x<b.x-.28);
 });
 check('jitter at zebra cannot finish two laps',()=>{
  const {judge,scene}=setup('full'),z=scene.zebras[0];
  let t=0;
  const update=x=>judge.update({x,y:z.y,a:z.a},t+=dt,dt);
  for(let x=scene.start.x;x>z.x+.03;x-=.01)update(x);
  for(let i=0;i<3;i++)for(const d of [.025,.01,-.005,-.02,-.005,.01])update(z.x+d);
  const s=judge.summary();assert.equal(s.zebra,1);assert.equal(s.completed,false);
 });
 check('a 182 mm excursion on a 450 mm lane does not erase winding',()=>{
  const {scene,judge}=setup('right'),r=scene.rings[0];
  for(let i=0;i<=240;i++){
   const a=2*Math.PI*i/240,d=r.r+.182*Math.sin(a/2)**2;
   judge.update({x:r.cx+Math.sin(a)*d,y:r.cy-Math.cos(a)*d,a},i*dt,dt);
  }
  assert.equal(judge.summary().rings.R1,1);
 });
 check('both gated courses require three entries, two exits and stop separately',()=>{
  for(const key of ['full','complex']){
   const {scene,judge,car}=setup(key),rr=new C.RouteReplay(scene.route);
   let t=0;
   while(!rr.done){car.p=rr.step(1.3,dt);judge.update(car.p,t+=dt,dt,car.contact());}
   const s=judge.summary(t);
   assert.equal(s.completed,true);assert.equal(s.missing,0);assert.equal(s.gatePass,3);
   assert.equal(s.brickContacts+s.coneContacts+s.gateContacts,0);
   assert.equal(judge.events.filter(e=>e.type==='gap_exit').length,2);
   assert.equal(s.stoppedAfterFinish,false);
   for(let i=0;i<11;i++)judge.update(car.p,t+=dt,dt,car.contact());
   assert.equal(judge.summary(t).stoppedAfterFinish,true);
  }
 });
 check('arrival after departure from PVC is flagged independently of race penalties',()=>{
  const {rig,judge}=setup('right');
  const result=R.assessment({...judge.summary(),missing:0,offRoadSec:.1},'end',rig);
  assert.equal(result.success,false);assert.deepEqual(result.issues,['offRoadSec']);
 });
 check('field amplitude decays beyond 3 m, saturated phase is unavailable',()=>{
  const {scene}=setup('magnetic'),g=scene.gates[0];
  const get=d=>M.receiver(scene,{x:g.x-d-.13,y:g.y,a:g.a},{enabled:true,noise:0});
  const far=get(3.3),sat=get(.08);
  assert.ok(far.strength>0&&far.strength<get(2.8).strength);
  assert.ok(sat.saturated&&!sat.detected);assert.equal(M.fieldAngle(sat),null);
 });
};
if(require.main===module)module.exports((name,fn)=>{fn();console.log('PASS',name);});
