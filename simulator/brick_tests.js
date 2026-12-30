/* 用真实闭环和车身碰撞判定验证避砖。真值只用于摆放、测量与断言。 */
'use strict';
const C = require('./core');
const S = require('./scenes');
const R = require('./rig');
const fs = require('node:fs');
const path = require('node:path');
const base = 'http://127.0.0.1:' + (process.argv[2] || 8778);
const cases = [
  {name:'bench'},
  {name:'mirror', mirror:true},
  {name:'rightStart', offset:.035, yaw:.045},
  {name:'leftStart', offset:-.035, yaw:-.045},
  {name:'singleRight', single:true},
  {name:'singleLeft', single:true, mirror:true},
  {name:'bend', scene:'full'},
  {name:'complex', scene:'complex'},
  {name:'shadow', env:{brightness:.78,shadow:.8,noise:15,blur:1,glare:.12}},
  {name:'drop', env:{seed:93,dropout:.05}},
  {name:'stress', profile:'stress'},
  {name:'tight', inner:.10, gap:.10},
];
async function api(url,payload) {
  const res = await fetch(base+url,payload && {method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)});
  if (!res.ok) throw Error(await res.text());
  return res.json();
}

// 两个矩形在四个分离轴上的最大间隔，是实际最短距离的保守下界。
function separation(a,b) {
  const radius = (box,angle) => (box.l*Math.abs(Math.cos(angle-box.a))+box.w*Math.abs(Math.sin(angle-box.a)))/2;
  let gap=-Infinity;
  for(const angle of [a.a,a.a+Math.PI/2,b.a,b.a+Math.PI/2]){
    const distance=Math.abs((a.x-b.x)*Math.cos(angle)+(a.y-b.y)*Math.sin(angle));
    gap=Math.max(gap,distance-radius(a,angle)-radius(b,angle));
  }
  return gap;
}

async function run(test,cal) {
  const scene=S.make(test.scene || 'obstacle');
  let start={...scene.start};
  if(test.scene==='full') start={x:.632,y:4.146,a:1.433};
  if(test.scene==='complex') start={x:3.20,y:6.758,a:0};
  if(test.single) scene.bricks.length=1;
  if(!test.scene){
    for(const [i,b] of scene.bricks.entries()){
      const side=(test.mirror?-1:1)*(i%2?-1:1);
      b.y=start.y+side*((test.inner??.1125)+b.w/2);
      b.x=scene.bricks[0].x+i*(b.l+(test.gap??.20));
    }
  }
  start.y+=test.offset??0;
  start.a+=test.yaw??0;
  const surface=new C.Surface(scene,{...C.DEFAULT_ENV,...test.env});
  const settings=R.profiles[test.profile || 'bench'];
  const camera={...C.DEFAULT_CAMERA,...cal.camera,gray:false};
  const car=new C.Vehicle(start,R.physicalCar({...C.DEFAULT_CAR,...cal.vehicle},settings),surface);
  const rig=new R.Rig(car,surface,camera,settings,{enabled:false});
  const judge=new C.Judge(scene,surface,car.car);
  const gap=scene.bricks.map(()=>Infinity), check=judge.checkBody.bind(judge);
  judge.checkBody=(pose,t)=>{
    const body=C.bodyBox(pose,car.car);
    scene.bricks.forEach((b,i)=>{gap[i]=Math.min(gap[i],separation(body,b));});
    return check(pose,t);
  };
  const sessionId='bricks-'+test.name;
  await api('/api/reset',{sessionId});
  let seen=0;
  const last=scene.bricks.at(-1);
  const finish=test.scene?last.x+last.l/2+.40:scene.route.at(-1).x-.15;
  for(let i=1;car.t<15 && car.p.x<finish && !rig.contact;i++){
    const frame=rig.dropped(i)?null:rig.render(i);
    const sensors=rig.observe(i,!!frame);
    let cmd=null;
    if(frame){
      cmd=await api('/api/step',{sessionId,camera,sensors,options:cal.options,
        frame:{w:frame.w,h:frame.h,format:'RGB888',pixels:Buffer.from(frame.rgb).toString('base64')}});
      if(cmd.prediction==='obstacle')++seen;
      if(process.env.BRICK_TRACE && i%6===1)
        console.log(i,car.p.x.toFixed(3),car.p.y.toFixed(4),car.p.a.toFixed(3),cmd.stage,cmd.target?.c.toFixed(4),(cmd.left-cmd.right).toFixed(3));
    }
    rig.advance(cmd,1/camera.fps,i,judge);
  }
  const result=judge.summary(car.t);
  const passed=car.p.x>=finish && seen>0 && !rig.contact && !result.brickContacts && !result.offRoadSec;
  const report={name:test.name,passed,seconds:+car.t.toFixed(3),seen,contacts:result.brickContacts,
    offRoadSec:result.offRoadSec,clearanceMm:gap.map(v=>+(1000*v).toFixed(2))};
  console.log(JSON.stringify(report));
  return report;
}
(async()=>{
  const health=await api('/api/health');
  if(health.policy!=='simulator.native.Policy') throw Error('需要本地 C99 控制器');
  const selected=process.argv.slice(3);
  const results=[];
  for(const test of cases)
    if(!selected.length || selected.includes(test.name)) results.push(await run(test,health.calibration));
  if(!results.length) throw Error('没有匹配的工况');
  const dir=path.resolve(__dirname,'../reports');
  fs.mkdirSync(dir,{recursive:true});
  fs.writeFileSync(path.join(dir,'brick_tests.json'),JSON.stringify(results,null,2));
  if(results.some(t=>!t.passed))process.exitCode=1;
})().catch(e=>{console.error(e);process.exitCode=1;});
