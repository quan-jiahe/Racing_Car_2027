/* Independent-process closed-loop test: same HTTP interface as dashboard. */
'use strict';
const fs=require('fs'),path=require('path'),{performance}=require('node:perf_hooks');
const S=require('./scenes'),C=require('./core'),R=require('./rig');
const args=Object.fromEntries(process.argv.slice(2).filter(x=>x.startsWith('--')).map(x=>{const k=x.slice(2).split('=');return [k[0],k.length>1?k.slice(1).join('='):true];}));
const eightCheck=args['check-eight']?require('./eight_checks'):null;
const port=Number(args.port||8778),base='http://127.0.0.1:'+port,families=new Set(['ring_left','ring_right','figure8','cross']);
const root=path.join(__dirname,'..','reports','adapter-'+new Date().toISOString().replace(/[:.]/g,'-'));
fs.mkdirSync(root,{recursive:true});
async function api(url,body){let rsp=await fetch(base+url,body===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body),signal:AbortSignal.timeout(5000)});let q=await rsp.json().catch(()=>({error:'invalid JSON'}));if(!rsp.ok)throw Error(url+' '+rsp.status+' '+JSON.stringify(q));return q;}
function ppm(frame){return Buffer.concat([Buffer.from('P6\n'+frame.w+' '+frame.h+'\n255\n'),Buffer.from(frame.rgb)]);}
async function closed(name,opts={}){
 const [key,variant]=name.split(':'),sc={order:variant==='left'?-1:1,magStartOffset:variant==='right'?.25:-.25};
 if(args.radius)sc.ringRadius=Number(args.radius);
 const env={...C.DEFAULT_ENV,seed:Number(args.seed??27),dropout:Number(args.dropout??0),
  magEnabled:args.mag===undefined?['magnetic','distant'].includes(key):args.mag!=='off'};
 const cal=opts.calibration??{},profile=args.profile??'bench';
 const settings=args.rig?JSON.parse(fs.readFileSync(args.rig,'utf8')).settings:R.profiles[profile];
 if(!settings)throw Error('Use --profile=clean|bench|stress or --rig=path.json');
 const cam={...C.DEFAULT_CAMERA,...cal.camera};
 for(const [arg,key] of [['width','w'],['height','h'],['fps','fps']])if(args[arg])cam[key]=Number(args[arg]);
 if(args.gray)cam.gray=true;
 const dt=1/cam.fps,scenario=S.make(key,sc),surface=new C.Surface(scenario,env);
 const tangent=scenario.rings.find(r=>r.group==='F8');
 if(eightCheck&&!tangent)throw Error('No figure eight in '+name);
 const car=new C.Vehicle(scenario.start,R.physicalCar({...C.DEFAULT_CAR,...cal.vehicle,imuBias:Number(args.bias??0)},settings),surface);
 const rig=new R.Rig(car,surface,cam,settings,{enabled:env.magEnabled}),judge=new C.Judge(scenario,surface,car.car);
 const opts2={laneWidth:.45,speed:.55,ringSpeed:.35,lookahead:.43,maxGap:.85,magAssist:true,magAxisDeg:0,magPhaseBias:0,
  ...cal.options,order:sc.order,allowStraightGap:key==='gap'||!!cal.options?.allowStraightGap};
 let sessionId='batch-'+Date.now().toString(36)+'-'+name.replace(':','_');
 let max=Number(args.max||(key==='full'?210:key==='complex'?300:key==='eight'?50:35)),last='timeout',rows=[],map={},latest=[],saved=0,prevOff=0,priorEvents=0,stageChanges=[],priorStage='',ms=[],hold=0,firstFailure=null;
 await api('/api/reset',{sessionId});
 for(let i=0;i<max/dt;i++){
  const pose={...car.p},dropped=rig.dropped(i+1);
  const frame=dropped?null:rig.render(i+1),sensors=rig.observe(i+1,!dropped);
  let q={prediction:'unknown',stage:'dropped',confidence:0},cmd=null;
  if(frame){
   const payload={sessionId,frame:{w:frame.w,h:frame.h,format:cam.gray?'GRAY8':'RGB888',
    pixels:Buffer.from(cam.gray?frame.gray:frame.rgb).toString('base64')},sensors,camera:cam,options:opts2};
   const t=performance.now();q=await api('/api/step',payload);ms.push(performance.now()-t);
   cmd={left:Number(q.left),right:Number(q.right)};
  }
  let truth=C.label(scenario,pose),pred=q.prediction??'unknown';
  let row={frame:i+1,t:car.t,pose,dropped,dt:sensors.dt,gyroMeasured:sensors.gyroRadS,fault:rig.fault(),truth,prediction:pred,conf:q.confidence,stage:q.stage,cmd,offset:q.offset??null,dynamics:car.dynamics()};
  if(q.eightSide)Object.assign(row,{eightSide:q.eightSide,eightRadius:q.eightRadius,eightRemaining:q.eightRemaining,turn:q.turn});
  rows.push(row);
  let k=truth+'→'+pred;map[k]=(map[k]??0)+1;
  if(frame)latest.push({frame,row});if(latest.length>5)latest.shift();
  if(priorStage!==q.stage){stageChanges.push({t:car.t,stage:q.stage,pred});priorStage=q.stage;}
  rig.advance(cmd,dt,i+1,judge);row.applied={...rig.applied};row.delayMs=dropped?null:rig.delayMs;row.watchdog=rig.watchdog;let sum=judge.summary(car.t),fail=null;
  const problem=judge.events.slice(priorEvents).find(x=>['cross_turn','ring_missed','ring_aborted','brick_contact','gap_pvc_contact','cone_outer','gate_miss','gate_contact','cone_contact','stale_stop'].includes(x.type));if(problem)fail=problem.type;priorEvents=judge.events.length;
  if(sum.offRoadSec>prevOff&&!fail)fail='offroad';prevOff=sum.offRoadSec;
  if(!dropped&&families.has(truth)&&pred!==truth){hold++;if(hold>=3&&!fail)fail='missed_or_wrong_class';}else hold=0;
  if(fail&&!firstFailure){firstFailure={reason:fail,frame:i+1,t:row.t,pose};let d=path.join(root,name.replace(':','_')+'-failure');fs.mkdirSync(d,{recursive:true});for(const o of latest)fs.writeFileSync(path.join(d,'F'+o.row.frame+'.ppm'),ppm(o.frame));fs.writeFileSync(path.join(d,'before.json'),JSON.stringify(latest.map(x=>x.row),null,2));}
  if(frame&&firstFailure&&row.frame>firstFailure.frame&&row.frame<=firstFailure.frame+4){let d=path.join(root,name.replace(':','_')+'-failure');fs.writeFileSync(path.join(d,'F'+row.frame+'.ppm'),ppm(frame));}
  if(rig.contact){last='contact';break;}
  if(eightCheck&&key!=='eight'&&eightCheck.exited(tangent,car.p)){last='eight_exit';break;}
  let e=scenario.route.at(-1);if(scenario.laps?sum.completed&&sum.stoppedAfterFinish:(Math.hypot(car.p.x-e.x,car.p.y-e.y)<.15&&Math.abs(C.norm(car.p.a-e.a))<.66)){last='end';break;}
  if(car.p.x<-.04||car.p.y<-.04||car.p.x>scenario.w+.04||car.p.y>scenario.h+.04){last='bounds';break;}
  if(i>210&&Math.abs(car.vl)+Math.abs(car.vr)<.018){last='stopped';break;}
 }
 const s=judge.summary(car.t),assessment=R.assessment(s,last,rig);
 ms.sort((a,b)=>a-b);const report={scenario:name,settings,camera:cam,environment:env,...rig.stats(),stop:last,...assessment,frames:rows.length,t:car.t,pose:car.p,...s,stageChanges,firstFailure,recognitionConfusion:map,httpMeanMs:ms.length?ms.reduce((a,b)=>a+b,0)/ms.length:null,httpP95Ms:ms[Math.floor(ms.length*.95)]??null};
 if(eightCheck)report.figure8=eightCheck.evaluate(scenario,rows,judge.events,report);
 fs.writeFileSync(path.join(root,name.replace(':','_')+'.json'),JSON.stringify({report,records:rows,events:judge.events},null,2));return report;
}
(async()=>{
 const health=await api('/api/health');
 const defaults=eightCheck?'eight,eight:left,full,full:left,complex,complex:left':
  'straight,left,right,eight,eight:left,cross,gap,magnetic,magnetic:right,curve,ramp,obstacle,full';
 const scenes=String(args.scenes||defaults).split(',');
 const out={mode:'external independent Python HTTP closed-loop',health,scenes:[]};
 console.log(JSON.stringify(health));
 for(const name of scenes){
  const q=await closed(name,health);
  out.scenes.push(q);
  if(eightCheck){
   const f=q.figure8;
   console.log('EIGHT',name,f.success?'PASS':'FAIL',f.issues.join(','),f.actual.join(' → '),q.stop);
   if(!f.success)process.exitCode=1;
  }else{
   console.log('RESULT',name,q.success?'PASS':'LIMIT',q.stop,q.issues.join(','),'rings',JSON.stringify(q.rings),'cross',q.crossOk,'gate',q.gatePass,'RMS',q.rmsCm.toFixed(2),'first issue',q.firstFailure?.reason??'none');
  }
  fs.writeFileSync(path.join(root,'summary.json'),JSON.stringify(out,null,2));
 }
 if(eightCheck){
  const result={scope:'first figure eight only',profile:args.rig?'custom':args.profile||'bench',
   seed:Number(args.seed??27),radiusM:Number(args.radius??.60),cases:out.scenes.map(q=>q.figure8)};
  fs.writeFileSync(path.join(root,'eight_checks.json'),JSON.stringify(result,null,2));
 }
 console.log('REPORT',root);
})().catch(e=>{console.error(e);process.exitCode=1;});
