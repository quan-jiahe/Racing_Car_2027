/* Independent-process closed-loop test: same HTTP interface as dashboard. */
'use strict';
const fs=require('fs'),path=require('path'),{performance}=require('node:perf_hooks');
const S=require('./scenes'),C=require('./core'),M=require('./magnet');
const args=Object.fromEntries(process.argv.slice(2).filter(x=>x.startsWith('--')).map(x=>{const k=x.slice(2).split('=');return [k[0],k.length>1?k.slice(1).join('='):true];}));
const port=Number(args.port||8778),base='http://127.0.0.1:'+port,families=new Set(['ring_left','ring_right','figure8','cross']);
const root=path.join(__dirname,'reports','adapter-'+new Date().toISOString().replace(/[:.]/g,'-'));
fs.mkdirSync(root,{recursive:true});
async function api(url,body){let rsp=await fetch(base+url,body===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body),signal:AbortSignal.timeout(5000)});let q=await rsp.json().catch(()=>({error:'invalid JSON'}));if(!rsp.ok)throw Error(url+' '+rsp.status+' '+JSON.stringify(q));return q;}
function ppm(frame){return Buffer.concat([Buffer.from('P6\n'+frame.w+' '+frame.h+'\n255\n'),Buffer.from(frame.rgb)]);}
async function closed(name,opts={}){
 const [key,variant]=name.split(':'),sc={order:variant==='left'?-1:1,magStartOffset:variant==='right'?.25:-.25},env={...C.DEFAULT_ENV,magEnabled:key==='magnetic'},cam={...C.DEFAULT_CAMERA,w:Number(args.width||188),h:Number(args.height||120),fps:Number(args.fps||30)},dt=1/cam.fps,scenario=S.make(key,sc),surface=new C.Surface(scenario,env),car=new C.Vehicle(scenario.start,{},surface),judge=new C.Judge(scenario,surface),opts2={laneWidth:.45,speed:.55,ringSpeed:.35,lookahead:.43,order:sc.order,allowStraightGap:key==='gap',maxGap:.85,magAssist:key==='magnetic',magAxisDeg:0,magPhaseBias:0,...opts};
 let sessionId='batch-'+Date.now().toString(36)+'-'+name.replace(':','_');
 let max=Number(args.max||(key==='full'?210:key==='complex'?300:key==='eight'?50:35)),last='timeout',rows=[],map={},latest=[],saved=0,prevOff=0,priorEvents=0,stageChanges=[],priorStage='',ms=[],hold=0,firstFailure=null;
 await api('/api/reset',{sessionId});
 for(let i=0;i<max/dt;i++){
  let pose={...car.p},frame=C.render(surface,pose,cam,env,i,car.car),sensors=car.sensor(dt);sensors.mag=M.receiver(scenario,pose,{enabled:env.magEnabled},i,env.seed);let payload={sessionId,frame:{w:frame.w,h:frame.h,format:'RGB888',pixels:Buffer.from(frame.rgb).toString('base64')},sensors,camera:cam,options:opts2};
  // Only payload above crosses process boundary; label is computed AFTER response.
  let t=performance.now(),q=await api('/api/step',payload);ms.push(performance.now()-t);const cmd={left:Number(q.left),right:Number(q.right)};
  let truth=C.label(scenario,pose),pred=q.prediction??'unknown';
  let row={frame:i,t:car.t,pose,truth,prediction:pred,conf:q.confidence,stage:q.stage,cmd,offset:q.offset??null,dynamics:car.dynamics()};rows.push(row);
  let k=truth+'→'+pred;map[k]=(map[k]??0)+1;
  latest.push({frame,row});if(latest.length>5)latest.shift();
  if(priorStage!==q.stage){stageChanges.push({t:car.t,stage:q.stage,pred});priorStage=q.stage;}
  car.command(cmd,dt);judge.update(car.p,car.t,dt,car.contact());let sum=judge.summary(car.t),fail=null;
  const problem=judge.events.slice(priorEvents).find(x=>['cross_turn','ring_missed','ring_aborted','brick_contact','gap_pvc_contact','cone_outer','gate_miss'].includes(x.type));if(problem)fail=problem.type;priorEvents=judge.events.length;
  if(sum.offRoadSec>prevOff&&!fail)fail='offroad';prevOff=sum.offRoadSec;
  if(families.has(truth)&&pred!==truth){hold++;if(hold>=3&&!fail)fail='missed_or_wrong_class';}else hold=0;
  if(fail&&!firstFailure){firstFailure={reason:fail,frame:i,t:row.t,pose};let d=path.join(root,name.replace(':','_')+'-failure');fs.mkdirSync(d,{recursive:true});for(const o of latest)fs.writeFileSync(path.join(d,'F'+o.row.frame+'.ppm'),ppm(o.frame));fs.writeFileSync(path.join(d,'before.json'),JSON.stringify(latest.map(x=>x.row),null,2));}
  if(firstFailure&&i>firstFailure.frame&&i<=firstFailure.frame+4){let d=path.join(root,name.replace(':','_')+'-failure');fs.writeFileSync(path.join(d,'F'+i+'.ppm'),ppm(frame));}
  let e=scenario.route.at(-1);if(scenario.laps?sum.completed:(Math.hypot(car.p.x-e.x,car.p.y-e.y)<.15&&Math.abs(C.norm(car.p.a-e.a))<.66)){last='end';break;}
  if(car.p.x<-.04||car.p.y<-.04||car.p.x>scenario.w+.04||car.p.y>scenario.h+.04){last='bounds';break;}
  if(i>210&&Math.abs(car.vl)+Math.abs(car.vr)<.018){last='stopped';break;}
 }
 let s=judge.summary(car.t),ok=last==='end'&&s.missing===0&&s.crossFail===0&&s.gapIllegal===0&&s.coneOuter===0&&s.brickContacts===0&&(!env.magEnabled||s.gatePass>=1);
 ms.sort((a,b)=>a-b);const report={scenario:name,stop:last,success:ok,frames:rows.length,t:car.t,pose:car.p,...s,stageChanges,firstFailure,recognitionConfusion:map,httpMeanMs:ms.reduce((a,b)=>a+b,0)/ms.length,httpP95Ms:ms[Math.floor(ms.length*.95)]};
 fs.writeFileSync(path.join(root,name.replace(':','_')+'.json'),JSON.stringify({report,records:rows,events:judge.events},null,2));return report;
}
(async()=>{let health=await api('/api/health'),scenes=String(args.scenes||'straight,left,right,eight,eight:left,cross,gap,magnetic,magnetic:right,curve,ramp,obstacle,full').split(','),out={mode:'external independent Python HTTP closed-loop',health,scenes:[]};console.log(JSON.stringify(health));for(let s of scenes){const q=await closed(s);out.scenes.push(q);console.log('RESULT',s,q.success?'PASS':'LIMIT',q.stop,'rings',JSON.stringify(q.rings),'cross',q.crossOk,'gate',q.gatePass,'RMS',q.rmsCm.toFixed(2),'first issue',q.firstFailure?.reason??'none');fs.writeFileSync(path.join(root,'summary.json'),JSON.stringify(out,null,2));}console.log('REPORT',root);})().catch(e=>{console.error(e);process.exitCode=1;});
