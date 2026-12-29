/* Independent Python perception fixture test; truth stays in this evaluator. */
'use strict';
const fs=require('fs'),path=require('path'),{performance}=require('node:perf_hooks'),S=require('./scenes'),C=require('./core');
const base='http://127.0.0.1:'+Number(process.argv[2]||8778),sessionId='recog-'+Date.now(),families=['ring_left','ring_right','figure8','cross'];
const family=x=>families.includes(x)?x:'other';
async function api(url,body){let r=await fetch(base+url,body?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body),signal:AbortSignal.timeout(5000)}:{});if(!r.ok)throw Error(url+' '+r.status+' '+await r.text());return r.json();}
// Keep task-level results separate from the four-class ring/cross benchmark.
async function elements(profile){
 const confusion={};let n=0,correct=0;
 for(const [key,label] of [['obstacle','obstacle'],['straight','zebra'],['gap','gap'],['ramp','ramp']]){
  const scene=S.make(key),feature=scene.features.find(f=>f.type===label);
  // Isolate stripes from the end of the short straight in this recognition fixture.
  if(label==='zebra')feature.x=scene.zebras[0].x=2;
  const surface=new C.Surface(scene,profile.env);
  for(let i=0;i<9;i++){
   const d=.3+i*.035,p={x:feature.x-d,y:feature.y+.012*(i%3-1),a:0};
   const f=C.render(surface,p,profile.cam,profile.env,i);
   const gray=profile.cam.gray;
   await api('/api/reset',{sessionId});
   const q=await api('/api/step',{sessionId,frame:{w:f.w,h:f.h,format:gray?'GRAY8':'RGB888',pixels:Buffer.from(gray?f.gray:f.rgb).toString('base64')},
    camera:profile.cam,sensors:{dt:1/30,track:.155},options:{laneWidth:.45,magAssist:false}});
   const pair=label+'→'+q.prediction;
   confusion[pair]=(confusion[pair]??0)+1;n++;if(q.prediction===label)correct++;
  }
 }
 return {n,correct,confusion,notice:'Geometric approach samples, 0.30–0.58 m from each feature; includes unsupported classes.'};
}
async function run(profile){let matrix={},rawMatrix={},lat=[],errors=[],n=0,correct=0;const dir=path.join(__dirname,'..','reports','recognition-fixtures');fs.mkdirSync(dir,{recursive:true});const add=async(s,surf,p,truth,k)=>{
 let f=C.render(surf,p,profile.cam,profile.env,k),sensors={t:0,dt:1/30,leftM:0,rightM:0,leftMps:0,rightMps:0,gyroRadS:0,track:.155};await api('/api/reset',{sessionId});
 let t=performance.now(),q=await api('/api/step',{sessionId,frame:{w:f.w,h:f.h,format:profile.cam.gray?'GRAY8':'RGB888',pixels:Buffer.from(profile.cam.gray?f.gray:f.rgb).toString('base64')},camera:profile.cam,sensors,options:{laneWidth:.45,magAssist:false}}),ms=performance.now()-t,pr=family(q.prediction),v=truth+'→'+pr;const actual=truth==='other'?s.id:truth,detail=actual+'→'+q.prediction;
 rawMatrix[detail]=(rawMatrix[detail]??0)+1;
 matrix[v]=(matrix[v]??0)+1;lat.push(ms);n++;if(pr===truth)correct++;else {
 let name=profile.name+'-'+n+'.ppm';fs.writeFileSync(path.join(dir,name),Buffer.concat([Buffer.from('P6\n'+f.w+' '+f.h+'\n255\n'),Buffer.from(f.rgb)]));errors.push({scene:s.id,file:name,truth,pred:pr,pose:p,confidence:q.confidence});
 }
 };
 for(let [key,truth] of [['left','ring_left'],['right','ring_right'],['eight','figure8'],['cross','cross']]){let s=S.make(key),sf=new C.Surface(s,profile.env),f=s.features[0];for(let k=0;k<9;k++){let d=[.48,.57,.66,.74,.82,.93,1.02,.68,.87][k],lat=[0,.018,-.018,.03,-.03,.015,-.015,.025,-.025][k],yaw=[0,0,0,2,-2,3,-3,-2,2][k]*Math.PI/180;let p={x:f.x-d*Math.cos(f.a)-lat*Math.sin(f.a),y:f.y-d*Math.sin(f.a)+lat*Math.cos(f.a),a:f.a+yaw};await add(s,sf,p,truth,k);}}
 for(let key of ['straight','curve','gap','obstacle','ramp']){let s=S.make(key),sf=new C.Surface(s,profile.env),rr=new C.RouteReplay(s.route);for(let k=0;k<7;k++){let f=rr.at(.35+k*.14),p={x:f.x,y:f.y,a:f.a+(k%3-1)*2*Math.PI/180};await add(s,sf,p,'other',99+k);}}
 let perClass={};for(let name of [...families,'other']){let tp=matrix[name+'→'+name]??0,total=Object.entries(matrix).filter(([k])=>k.startsWith(name+'→')).reduce((a,[,v])=>a+v,0),pred=Object.entries(matrix).filter(([k])=>k.endsWith('→'+name)).reduce((a,[,v])=>a+v,0);perClass[name]={tp,total,pred,recall:total?tp/total:null,precision:pred?tp/pred:null};}
 lat.sort((a,b)=>a-b);return {profile:profile.name,inputFormat:profile.cam.gray?'GRAY8':'RGB888',rawScenePredictions:rawMatrix,scope:'ring_left / ring_right / figure8 / cross / other',n,correct,accuracy:correct/n,ringOrCrossFalsePositives:families.reduce((a,f)=>a+(matrix['other→'+f]??0),0),negativeTotal:35,httpMeanMs:lat.reduce((a,b)=>a+b,0)/lat.length,httpP95Ms:lat[Math.floor(lat.length*.95)],matrix,perClass,errors};}
(async()=>{let report={health:await api('/api/health'),notice:'synthetic labelled independent frame fixtures, NOT real-world accuracy; reset before every image',profiles:[]};for(const p of [{name:'nominal-188x120-RGB',cam:{...C.DEFAULT_CAMERA},env:{...C.DEFAULT_ENV}},{name:'94x60-gray-black-edge',cam:{...C.DEFAULT_CAMERA,w:94,h:60,gray:true},env:{...C.DEFAULT_ENV,edge:true,noise:3}},{name:'shadow-noise-blur-distortion',cam:{...C.DEFAULT_CAMERA,distortion:.04},env:{...C.DEFAULT_ENV,brightness:.78,shadow:.8,noise:15,blur:1,glare:.12}}]){let q=await run(p);q.elements=await elements(p);report.profiles.push(q);
 console.log(p.name,'obstacle/zebra/gap/ramp',q.elements.correct+'/'+q.elements.n);console.log(q.profile,q.correct+'/'+q.n,'FP',q.ringOrCrossFalsePositives+'/'+q.negativeTotal);fs.writeFileSync(path.join(__dirname,'..','reports','python_recognition.json'),JSON.stringify(report,null,2));}})().catch(e=>{console.error(e);process.exitCode=1;});
