/* QJ-27 local dashboard. Simulator state stays in this private closure. */
(()=>{
'use strict';
const S=QJScenes,C=QJCore,M=QJMag,$=id=>document.getElementById(id),PI=Math.PI;
let rig,recordAngle=0,simulationId=0,resetPython=false;
let V=QJVision,pythonInfo=null,jsVersion=1,reloading=false;
const val=(id,fallback=0)=>{const z=$(id);if(!z)return fallback;let x=+z.value;if(!Number.isFinite(x))return fallback;let a=(!z.min||!Number.isFinite(+z.min))?-Infinity:+z.min,b=(!z.max||!Number.isFinite(+z.max))?Infinity:+z.max;return C.clamp(x,a,b);};
const checked=id=>!!$(id)?.checked, fmt=(n,d=2)=>Number.isFinite(n)?n.toFixed(d):'—', set=(id,t)=>{if($(id))$(id).textContent=t;};
const clientId='ui-'+Math.random().toString(36).slice(2)+'-'+Date.now().toString(36);
let custom=null,loadedTrace=null,tracePos=0,scene,surface,car,camera,env,mag,opts,config,mode='replay',replay,judge,policy,referencePolicy;
let diagnostics=[],reviewBuffer=[],reviewSelected=-1,reviewIndex=0,evidenceBytes=0,diagCounts={miss:0,false:0,control:0,eval:0,correct:0},diagKey='',diagStable=0,judgeEventIndex=0,offroadActive=false,lostActive=false,slipActive=false;
let frameId=0,run=false,busy=false,wallLast=0,wallAccumulator=0,frame=null,result=null,reading=null,sensor=null,trail=[],logs=[],captures=[],mapBacking,lastRender=0,lastAlgo=0,offscreenAt=0,readKind='',dropped=false,stats={},keys=new Set(),lastStamp=0,framePose=null;
for(let s of S.names())$('scene').add(new Option(s.title,s.key));$('scene').value='full';
const initial=new URLSearchParams(location.search);if(initial.has('scene')&&[...$('scene').options].some(x=>x.value===initial.get('scene')))$('scene').value=initial.get('scene');
if(initial.has('mode')&&['replay','vision','manual','python'].includes(initial.get('mode')))$('mode').value=initial.get('mode');
if(['magnetic','distant'].includes($('scene').value))$('magEnabled').checked=true;
const modeNames={replay:'轨迹基准 · 非视觉控制',vision:'视觉闭环 · 传感器输入',manual:'手动驾驶 · 不接实车',python:'本地算法 · 传感器输入',trace:'已记录轨迹 · 回放'};
const stageNames={lane:'循迹',pass_brick:'红砖通行',ring_approach:'接近环入口',ring_turn:'绕环',manual:'人工',replay:'基准取帧',dropped:'丢帧',python:'Python',unknown:'不确定'};
const groups=[
 ['安装误差与镜头',[
  ['pitch','俯角 °',-20,20,.1],['height','高度 mm',-60,60,1],['forward','前伸 mm',-100,100,1],['side','右偏 mm',-100,100,1],
  ['yaw','偏航 °',-30,30,.1],['roll','横滚 °',-30,30,.1],['fx','水平焦距 %',-40,40,.1],['fy','垂直焦距 %',-40,40,.1],
  ['cx','主点 x 像素',-60,60,.1],['cy','主点 y 像素',-60,60,.1],['k1','径向 k1',-.2,.2,.001],
  ['k2','径向 k2',-.1,.1,.001],['p1','切向 p1',-.02,.02,.001],['p2','切向 p2',-.02,.02,.001]]],
 ['采集与指令时序',[
  ['vibration','俯仰振幅 °',0,5,.01],['exposure','曝光时长 ms',0,50,.1],['flicker','灯光波动 %',0,50,1],
  ['delay','控制延迟 ms',0,500,1],['jitter','延迟波动 ±ms',0,200,1],['timeout','指令有效期 ms',10,2000,5]]],
 ['车体误差与传感器',[
  ['track','轮距误差 mm',-20,20,.1],['leftMotor','左轮增益 %',-30,30,.1],['rightMotor','右轮增益 %',-30,30,.1],
  ['deadZone','死区 m/s',0,.3,.005],['ticks','每圈计数，0 连续',0,20000,1],['leftScale','左里程误差 %',-15,15,.1],
  ['rightScale','右里程误差 %',-15,15,.1],['gyroNoise','角速度噪声 ±°/s',0,20,.05],['drift','零偏漂移 °/s²',-.5,.5,.005]]],
 ['故障注入',[['faultAt','开始 s',0,500,1],['duration','持续 s',0,500,.1]]]
];
function setRigFields(r){
 for(const [k,v] of Object.entries(r))$('rig-'+k).value=v;
}
function getRigFields(){
 const r={fault:$('rig-fault').value};
 for(const [,fields] of groups)for(const [k] of fields)r[k]=val('rig-'+k);
 return r;
}
for(const [name,fields] of groups){
 const group=document.createElement('details');
 const header=document.createElement('summary');header.textContent=name;
 const grid=document.createElement('div');grid.className='paramgrid';
 for(const [key,label,min,max,step] of fields){
  const line=document.createElement('label');line.textContent=label;
  const input=document.createElement('input');
  Object.assign(input,{id:'rig-'+key,type:'number',min,max,step});line.append(input);grid.append(line);
 }
 if(name==='故障注入'){
  const line=document.createElement('label');line.textContent='异常类型';
  const select=document.createElement('select');select.id='rig-fault';
  for(const [k,v] of Object.entries({none:'关闭',black:'相机全黑',white:'相机过曝',drop:'连续丢帧',gyro:'陀螺卡零'}))select.add(new Option(v,k));
  line.append(select);grid.prepend(line);
 }
 group.append(header,grid);$('rigFields').append(group);
}
$('rigProfile').onchange=()=>setRigFields(QJRig.profiles[$('rigProfile').value]);
$('rigProfile').onchange();
$('rigFields').oninput=()=>{$('rigProfile').value='custom';};
$('rigProfile').add(new Option('自定义','custom'));$('rigProfile').lastChild.disabled=true;
$('saveRig').onclick=()=>json({format:'QJ27-rig-v1',settings:getRigFields()},'QJ27-rig-'+stamp()+'.json');
$('loadRig').onclick=()=>load('rig');
let measuredLens=null;
function readSettings(){
 let [w,h]=$('resolution').value.split('x').map(Number);
 const sc={roadWidth:val('roadWidth',.45),ringRadius:val('ringRadius',.6),order:val('order',1),bricks:checked('bricks'),cones:checked('cones'),ramps:checked('ramps'),magStartOffset:val('magOffset',-.25)};
 const lens=measuredLens?.w===w&&measuredLens.h===h?measuredLens:{};
 const cam={...C.DEFAULT_CAMERA,...lens,w,h,fps:val('fps',30),height:val('camHeight',.23),forward:val('camForward',.085),pitch:val('pitch',35),hfov:val('fov',100),distortion:val('distortion',0),gray:checked('gray')};
 const e={...C.DEFAULT_ENV,seed:val('seed',27),edge:checked('blackEdge'),brightness:val('brightness',1),shadow:val('shadow',0),noise:val('noise',.7),glare:val('glare',0),blur:val('blur',0),dropout:val('dropout',0),magEnabled:checked('magEnabled')};
 const dyn={...C.DEFAULT_CAR,length:val('bodyLength'),width:val('bodyWidth'),height:val('bodyHeight'),rear:val('bodyRear'),wheelDiameter:val('wheelDiameter'),track:val('track',.155),axle:val('axle',.175),maxAccel:val('accel',2.5),imuBias:val('imuBias',0),encoderNoise:val('encoderNoise',0),mass:val('mass',.42),muStatic:val('muStatic',.9),muKinetic:Math.min(val('muKinetic',.72),val('muStatic',.9)),blueGrip:val('blueGrip',.7),rolling:val('rolling',.025),motorTau:val('motorTau',.065),gripScale:val('gripScale',1),slipPatch:val('slipPatch',0),suction:checked('suction'),downforceN:val('downforceN',2),fanTau:val('fanTau',.16)};
 const mm={...M.DEFAULT,enabled:e.magEnabled,coilCurrentA:val('coilCurrent',.65),maxRange:val('magRange',3),forward:val('magForward',.13),height:val('magHeight',.055),spacing:val('coilSpacing',.11),axisDeg:val('magAxis',0),phaseBiasDeg:val('magPhase',0),noise:val('magNoise',1.1),gain:val('magGain',1.5)*1e9,saturation:val('magSat',1700),threshold:val('magThreshold',5),dropout:val('magDrop',0)};
 const policy={speed:val('speed',1.3),ringSpeed:val('ringSpeed',.35),laneWidth:val('expectedWidth',.45),lookahead:val('lookahead',.43),order:sc.order,allowStraightGap:checked('allowGap'),maxGap:val('maxGap',.85),magAssist:checked('magAssist'),magAxisDeg:val('magCalAxis',0),magPhaseBias:val('magCalPhase',0),pidKp:val('pidKp',0),pidKi:val('pidKi',0),pidKd:val('pidKd',0)};
 return {rig:getRigFields(),sceneId:$('scene').value,sc,cam,e,dyn,mm,policy};
}
function syncRun(){set('play',run?'Ⅱ 暂停':'▶ 开始');set('runState',run?'运行中':'已暂停');$('runState').classList.toggle('active',run);}
function pause(){run=false;wallAccumulator=0;syncRun();}
function reset(override=null){
 simulationId++;recordAngle=0;resetPython=true;pause();config=override??readSettings();camera={...config.cam};env={...config.e};mag={...config.mm};opts={...config.policy};mode=override&&loadedTrace?'trace':$('mode').value;
 showAlgorithm();
 scene=config.sceneId==='custom'&&custom?custom:S.make(config.sceneId,config.sc);surface=new C.Surface(scene,env);car=new C.Vehicle(scene.start,QJRig.physicalCar(config.dyn,config.rig??QJRig.profiles.clean),surface);
 rig=new QJRig.Rig(car,surface,camera,config.rig,mag);judge=new C.Judge(scene,surface,car.car);replay=new C.RouteReplay(scene.route);policy=window.QJPolicyFactory(opts);referencePolicy=new V.Controller(opts);
 diagnostics=[];reviewBuffer=[];reviewSelected=-1;reviewIndex=0;evidenceBytes=0;diagCounts={miss:0,false:0,control:0,eval:0,correct:0};diagKey='';diagStable=0;judgeEventIndex=0;offroadActive=false;lostActive=false;slipActive=false;updateDiagnostics();drawReview();
 frameId=0;tracePos=0;trail=[{...car.p}];logs=[];captures=[];stats={};frame=null;result=null;reading=null;sensor=null;dropped=false;lastStamp=0;mapBacking=null;
 $('camera').width=camera.w;$('camera').height=camera.h;
 set('trackTitle',scene.title);set('sceneNote',scene.ruleScale??scene.notes??'独立练习赛道');set('mapSize',fmt(scene.w,1)+' × '+fmt(scene.h,1)+' m · '+fmt(scene.roadWidth,2)+'m PVC');set('modeBadge',modeNames[mode]);$('modeBadge').className='tag '+(mode==='replay'||mode==='trace'?'amber':'green');
 set('camInfo',camera.w+'×'+camera.h+' · '+camera.fps+'Hz');set('rawFormat',camera.gray?'Gray8':'RGB888');set('captureMsg','');set('recordCount','0');createBacking();preview();draw();syncRun();
}
function makeImage(canvas,rgb,w,h){let ctx=canvas.getContext('2d'),im=ctx.createImageData(w,h);for(let i=0;i<w*h;i++){im.data[i*4]=rgb[i*3];im.data[i*4+1]=rgb[i*3+1];im.data[i*4+2]=rgb[i*3+2];im.data[i*4+3]=255;}ctx.putImageData(im,0,0);}
function createBacking(){let m=document.createElement('canvas');m.width=surface.w;m.height=surface.h;makeImage(m,surface.rgb,m.width,m.height);mapBacking=m;$('map').width=m.width;$('map').height=m.height;}
function drawMap(){const cn=$('map'),ctx=cn.getContext('2d'),sc=surface.ppm,w=cn.width,h=cn.height;ctx.drawImage(mapBacking,0,0);ctx.save();ctx.scale(sc,sc);
 for(let r of scene.ramps){ctx.save();ctx.translate(r.x,r.y);ctx.rotate(r.a);let g=ctx.createLinearGradient(-r.l/2,0,r.l/2,0);g.addColorStop(0,'#b9c9d000');g.addColorStop(.25,'#99aab8aa');g.addColorStop(.65,'#acb8c5aa');g.addColorStop(1,'#abbacc00');ctx.fillStyle=g;ctx.fillRect(-r.l/2,-r.w/2,r.l,r.w);ctx.restore();}
 for(let b of scene.bricks){ctx.save();ctx.translate(b.x,b.y);ctx.rotate(b.a);ctx.fillStyle='#b96143';ctx.fillRect(-b.l/2,-b.w/2,b.l,b.w);ctx.strokeStyle='#723b2b';ctx.lineWidth=.012;ctx.strokeRect(-b.l/2,-b.w/2,b.l,b.w);ctx.restore();}
 for(let c of scene.cones){ctx.fillStyle='#2362c3';ctx.strokeStyle='#9ac8fe';ctx.lineWidth=.01;ctx.beginPath();ctx.arc(c.x,c.y,c.r,0,2*PI);ctx.fill();ctx.stroke();}
 if(mag.enabled)for(let g of scene.gates??[]){ctx.save();ctx.translate(g.x,g.y);ctx.rotate(g.a);ctx.strokeStyle='#a7e9ff';ctx.lineWidth=.018;ctx.strokeRect(-.08,-(g.width+.048)/2,.16,g.width+.048);ctx.strokeStyle='#f5d99e';ctx.beginPath();ctx.moveTo(0,-(g.width+.048)/2);ctx.lineTo(0,(g.width+.048)/2);ctx.stroke();ctx.restore();}
 if(checked('routeOn')){ctx.strokeStyle='#223c608e';ctx.lineWidth=.013;ctx.setLineDash([.045,.04]);ctx.beginPath();scene.route.forEach((p,i)=>i?ctx.lineTo(p.x,p.y):ctx.moveTo(p.x,p.y));ctx.stroke();ctx.setLineDash([]);}
 if(trail.length>1){ctx.strokeStyle='#1b676f';ctx.lineWidth=.038;ctx.lineCap='round';ctx.beginPath();trail.forEach((p,i)=>i?ctx.lineTo(p.x,p.y):ctx.moveTo(p.x,p.y));ctx.stroke();ctx.strokeStyle='#4cffd9';ctx.lineWidth=.017;ctx.stroke();}
 if(checked('labelOn')){function badge(x,y,t){ctx.font='bold .080px "Microsoft YaHei"';let tw=ctx.measureText(t).width;ctx.fillStyle='#122b4bdc';ctx.fillRect(x-tw/2-.040,y-.064,tw+.080,.13);ctx.fillStyle='#dcefff';ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText(t,x,y);}for(let r of scene.rings)badge(r.cx,r.cy,r.group==='F8'?(r.side===1?'八字 R':'八字 L'):(r.side===1?'右环':'左环'));for(let x of scene.crosses)badge(x.x+.20,x.y+.24,'十字 '+x.id);if(scene.entry)badge(scene.entry.x-.02,scene.entry.y-.30,'断口 1');if(scene.exit)badge(scene.exit.x+.27,scene.exit.y,'断口 2');if(scene.garage)badge(scene.garage.x-.13,scene.garage.y+.31,'车库');}
 const p=car.p;ctx.save();ctx.translate(p.x,p.y);ctx.rotate(p.a);ctx.fillStyle='#fce7bf24';ctx.beginPath();ctx.moveTo(camera.forward,0);let a=camera.hfov*PI/360;ctx.lineTo(camera.forward+.68*Math.cos(a),.68*Math.sin(a));ctx.arc(camera.forward,0,.68,a,-a,true);ctx.closePath();ctx.fill();
 ctx.fillStyle='#e6c263';ctx.strokeStyle='#755725';ctx.lineWidth=.012;ctx.beginPath();ctx.roundRect(-car.car.rear,-car.car.width/2,car.car.length,car.car.width,.025);ctx.fill();ctx.stroke();ctx.fillStyle='#182736';for(let side of [-1,1])ctx.fillRect(-car.car.wheelDiameter/2,side*car.car.track/2-.018,car.car.wheelDiameter,.036);ctx.beginPath();ctx.arc(car.car.axle,0,.025,0,2*PI);ctx.fill();ctx.strokeStyle='#fff2b3';ctx.lineWidth=.018;ctx.beginPath();ctx.moveTo(.035,0);ctx.lineTo(.22,0);ctx.lineTo(.185,-.025);ctx.moveTo(.22,0);ctx.lineTo(.185,.025);ctx.stroke();if(mode!=='replay'&&mode!=='trace'&&Math.abs(car.slipAngle)>.1){ctx.rotate(-car.slipAngle);ctx.strokeStyle='#f67c70';ctx.beginPath();ctx.moveTo(0,0);ctx.lineTo(.30,0);ctx.stroke();}ctx.restore();if(reviewSelected>=0&&diagnostics[reviewSelected]){let p=diagnostics[reviewSelected].pose;ctx.strokeStyle='#ff916e';ctx.lineWidth=.024;ctx.beginPath();ctx.arc(p.x,p.y,.18,0,2*PI);ctx.stroke();}ctx.restore();}
function drawIpm(q){const cn=$('ipm'),x=cn.getContext('2d'),m=q?.ipm;let W=cn.width,H=cn.height;x.fillStyle='#0c1625';x.fillRect(0,0,W,H);if(!m){x.fillStyle='#93afc8';x.font='13px Microsoft YaHei';x.textAlign='center';x.fillText('插件未返回逆透视调试数据',W/2,H/2);return;}
 let sx=W/m.ny,sy=H/m.nx;for(let j=0;j<m.nx;j++)for(let i=0;i<m.ny;i++){let k=j*m.ny+i;if(!m.valid[k])continue;let a=m.mask[k];x.fillStyle=a===1?'#dbe0df':a===2?'#bf6645':'#273c5b';x.fillRect(i*sx,H-(j+1)*sy,Math.ceil(sx),Math.ceil(sy));}
 let px=y=>(y-m.y0)/m.dy*sx+sx/2,py=f=>H-(f-m.x0)/m.dx*sy-sy/2;
 x.strokeStyle='#54748f';x.lineWidth=1;x.setLineDash([4,4]);x.beginPath();x.moveTo(px(0),0);x.lineTo(px(0),H);x.stroke();x.setLineDash([]);
 for(let [fld,color,width] of [['l','#48c8d8',1.3],['r','#ebc15e',1.3],['c','#43edca',2.2]]){x.beginPath();let b=false;for(let r of q.rows??[]){if(!r){b=false;continue;}let a=px(r[fld]),d=py(r.x);if(!b)x.moveTo(a,d);else x.lineTo(a,d);b=true;}x.strokeStyle=color;x.lineWidth=width;x.stroke();}
 if(q.target){x.fillStyle='#fd6a64';x.beginPath();x.arc(px(q.target.c),py(q.target.x),4.5,0,2*PI);x.fill();}
}
function renderFrame(){let t=performance.now();framePose={...car.p};frame=rig.render(frameId);lastRender=performance.now()-t;}
function prepareSensor(dt,commit=false){
 sensor=rig.observe(frameId,commit);reading=sensor.mag;
 if(mode==='replay'||mode==='trace')sensor.gyroRadS=car.gyro;
 return sensor;
}
function referenceAnalyze(){let t=performance.now(),q=V.analyze(frame,camera,opts);lastAlgo=performance.now()-t;return {left:0,right:0,prediction:q.classification.type,confidence:q.classification.confidence,stage:'replay',reason:'基准路径驱动车体；本算法只读当前像素用于对照',offset:q.fit.offset,heading:q.fit.heading,classification:q.classification,ipm:q.ipm,rows:q.fit.rows,target:q.target};}
function preview(){renderFrame();prepareSensor(1/camera.fps);result=referenceAnalyze();if(mode==='vision')result={...result,stage:'lane',reason:'已暂停，开始后由视觉样例控制'};if(mode==='manual')result={...result,stage:'manual',reason:'W/S前后，A/D差速转向；箭头键同义'};if(mode==='python')result={...result,stage:'python',reason:pythonInfo?.status==='ok'?'本地算法已就绪。点击单步或开始查看本地算法输出。':'请从 Python 桥接启动后运行'};}
function cloneFrame(f){return {w:f.w,h:f.h,rgb:new Uint8Array(f.rgb),gray:new Uint8Array(f.gray)};}
function cleanCommand(q){return {left:C.clamp(Number(q?.left)||0,-car.car.maxSpeed,car.car.maxSpeed),right:C.clamp(Number(q?.right)||0,-car.car.maxSpeed,car.car.maxSpeed)};}
function b64(bytes){let str='';for(let i=0;i<bytes.length;i+=16384)str+=String.fromCharCode.apply(null,bytes.subarray(i,i+16384));return btoa(str);}
async function externalStep(){if(location.protocol==='file:')throw Error('本地桥接模式需用 03_Python桥接.cmd 启动，不支持 file:// 调用。');if(resetPython){
  resetPython=false;
  const r=await fetch('/api/reset',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({sessionId:clientId})});
  if(!r.ok)throw Error((await r.json()).error);
 }
 let payload={sessionId:clientId,frame:{w:frame.w,h:frame.h,format:camera.gray?'GRAY8':'RGB888',pixels:b64(camera.gray?frame.gray:frame.rgb)},sensors:sensor,camera:{fx:0,fy:0,k2:0,p1:0,p2:0,...camera},options:opts};let r=await fetch('/api/step',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload),signal:AbortSignal.timeout(4000)});let q=await r.json();if(!r.ok)throw Error(q.error||'Python 服务错误 '+r.status);return {...q,stage:q.stage??'python'};}
function manual(){let v=(keys.has('w')||keys.has('arrowup')?1:0)-(keys.has('s')||keys.has('arrowdown')?1:0),a=(keys.has('d')||keys.has('arrowright')?1:0)-(keys.has('a')||keys.has('arrowleft')?1:0);let speed=opts.speed*v,turn=a*(v?2:1.8),q=referenceAnalyze();return {...q,left:speed+turn*car.car.track/2,right:speed-turn*car.car.track/2,stage:'manual',reason:'键盘差速驾驶；识别只显示不驱动车模'};}
function refMove(dt){let old={...car.p},next=replay.step(opts.speed,dt),da=C.norm(next.a-old.a),ds=Math.hypot(next.x-old.x,next.y-old.y),v=ds/dt,w=da/dt;car.p=next;car.vl=v+w*car.car.track/2;car.vr=v-w*car.car.track/2;car.gyro=w;car.v=v;car.omega=w;car.velA=next.a;car.left+=car.vl*dt;car.right+=car.vr*dt;car.t+=dt;car.dist+=ds;}
async function stepOnce(){
 if(busy||rig.contact)return;
 const id=simulationId;busy=true;
 try{
  if(mode==='trace'){if(tracePos>=loadedTrace.records.length){pause();return;}const r=loadedTrace.records[tracePos++];car.p={...r.pose};car.t=r.t;car.vl=r.wheels?.[0]??0;car.vr=r.wheels?.[1]??0;car.gyro=r.gyro??0;car.v=r.bodyMps??(car.vl+car.vr)/2;car.omega=car.gyro;car.velA=r.velA??r.pose.a;frameId=r.frame;renderFrame();prepareSensor(1/camera.fps);result=referenceAnalyze();judge.update(car.p,car.t,1/camera.fps,car.contact());trail.push({...car.p});draw();return;}
  frameId++;let dt=1/camera.fps,t0=performance.now();
  framePose={...car.p};dropped=rig.dropped(frameId);
  prepareSensor(dt,!dropped);
  if(!dropped)renderFrame();
  const truth=C.label(scene,framePose);let q;
  if(dropped){q={left:0,right:0,prediction:'unknown',confidence:0,stage:'dropped',reason:'本帧丢失，未把上一帧冒充新图像'};}
  else if(mode==='replay')q=referenceAnalyze();else if(mode==='manual')q=manual();
  else if(mode==='python'){let t=performance.now();q=await externalStep();lastAlgo=performance.now()-t;}
  else {let t=performance.now();q=policy.step(cloneFrame(frame),structuredClone(sensor),{...camera});lastAlgo=performance.now()-t;}
  if(id!==simulationId)return;
  result=q;
  if(mode==='replay')recordAngle+=car.gyro*dt;
  else if(!dropped)recordAngle+=sensor.gyroRadS*sensor.dt;
  if(!dropped){let k=truth+'→'+(q.prediction??'unknown');stats[k]=(stats[k]??0)+1;}
  const pose={...framePose},cmd=cleanCommand(q),row={frame:frameId,t:car.t,pose,wheels:[car.vl,car.vr],bodyMps:car.v,velA:car.velA,gyro:car.gyro,truth,prediction:q.prediction??'unknown',confidence:q.confidence??0,offset:q.offset??null,stage:q.stage??'',dropped,renderMs:lastRender,algorithmMs:lastAlgo,command:dropped?null:cmd,gyroMeasured:sensor.gyroRadS,dt:sensor.dt,fault:rig.fault(),magDetected:reading?.detected??false,magStrength:reading?.strength??0};
  if(logs.length<24000)logs.push(row);stashReview(row);let priorOff=judge.offRoad;
  if(!dropped&&checked('record')&&captures.length<Math.min(600,Math.floor(64*1024*1024/(camera.w*camera.h*4)))&&frameId%Math.max(1,val('recordEvery',5))===0){const measured=structuredClone(sensor);
   if(captures.length){
    measured.dt=car.t-captures.at(-1).row.t;
    measured.gyroRadS=recordAngle/measured.dt;
    measured.leftMps=(measured.leftM-captures.at(-1).sensor.leftM)/measured.dt;
    measured.rightMps=(measured.rightM-captures.at(-1).sensor.rightM)/measured.dt;
   }
   captures.push({frame:cloneFrame(frame),row:{...row},sensor:measured});recordAngle=0;set('recordCount',captures.length);}
  if(mode==='replay'){refMove(dt);judge.update(car.p,car.t,dt,car.contact());if(replay.done){pause();}}else{
   rig.advance(dropped?null:cmd,dt,frameId,judge);
   row.applied={...rig.applied};row.delayMs=dropped?null:rig.delayMs;row.watchdog=rig.watchdog;
   if(rig.contact){pause();result.reason+='｜检测到实体接触，仿真停止，请复位';}
   if(car.p.x<-.25||car.p.y<-.25||car.p.x>scene.w+.25||car.p.y>scene.h+.25){pause();result.reason+='｜已越出场景范围，自动暂停';}}
  processDiagnostic(row,cmd,priorOff,judge.summary(car.t));trail.push({...car.p});if(trail.length>12000)trail.shift();
  draw(truth);
  if(performance.now()-t0>900&&mode!=='python')set('captureMsg','高分辨率/高频率超出实时预算，固定仿真步长仍保持，降低帧率或分辨率。');
 }catch(e){pause();set('reason','错误：'+(e.message??e));console.error(e);}finally{busy=false;}
}
/* Failure evidence lives beside the evaluator; it is never handed to a policy. */
function recordDiagnostic(kind,message,row,severity='control'){
 if(diagnostics.length>=80)return;let prior=diagnostics.at(-1);if(prior&&prior.kind===kind&&row.t-prior.t<.6)return;
 let bytes=reviewBuffer.reduce((n,x)=>n+(x.frame?.rgb?.length??0)+(x.frame?.gray?.length??0),0);
 let frames=evidenceBytes+bytes<=48*1024*1024?reviewBuffer.slice():[],ev={id:diagnostics.length+1,kind,severity,message,frame:row.frame,t:row.t,pose:{...row.pose},frames,after:frames.length?4:0};
 evidenceBytes+=frames.reduce((n,x)=>n+(x.frame?.rgb?.length??0)+(x.frame?.gray?.length??0),0);diagnostics.push(ev);
 if(severity==='recognition_miss')diagCounts.miss++;
 else if(severity==='recognition_false')diagCounts.false++;
 else diagCounts.control++;
 if(checked('pauseOnFailure'))pause();
 updateDiagnostics();
}
function processDiagnostic(row,cmd,beforeOff,afterJudge){
 const fam=new Set(['ring_left','ring_right','figure8','cross']),isTruth=fam.has(row.truth),isPred=fam.has(row.prediction);
 let p=row.pose,nearFeature=scene.features.some(f=>fam.has(f.type)&&Math.hypot(p.x-f.x,p.y-f.y)<1.85);
 if(isTruth){diagCounts.eval++;if(row.prediction===row.truth)diagCounts.correct++;}
 let miss=isTruth&&row.prediction!==row.truth&&!row.dropped,fp=!isTruth&&isPred&&!nearFeature&&row.confidence>.42&&!row.dropped;
 const nowKey=miss?('miss:'+row.truth):fp?('false:'+row.prediction):'';
 if(nowKey&&nowKey===diagKey)diagStable++;else{diagKey=nowKey;diagStable=nowKey?1:0;}
 if(diagStable===3)recordDiagnostic(miss?'miss':'false',miss?'应识别 '+(V.names[row.truth]??row.truth)+'，当前 '+(V.names[row.prediction]??row.prediction):'评估窗口外报 '+(V.names[row.prediction]??row.prediction),row,miss?'recognition_miss':'recognition_false');
 if(mode!=='replay'&&mode!=='trace'&&afterJudge.offRoadSec>beforeOff){if(!offroadActive)recordDiagnostic('offroad','两个及以上接触轮离开PVC（诊断，不等同官方罚时）',row);offroadActive=true;}else offroadActive=false;
 let lost=mode!=='replay'&&mode!=='trace'&&judge.inTrack&&(row.dropped||row.prediction==='unknown'||(Math.abs(cmd.left)+Math.abs(cmd.right)<.01&&result?.target==null));
 if(lost){if(!lostActive)recordDiagnostic('line_loss',row.dropped?'相机丢帧；没有重复给算法旧图':'可靠道路信号/控制输出丢失',row);lostActive=true;}else lostActive=false;
 if(mode!=='replay'&&mode!=='trace'&&car.gripLimited){if(!slipActive)recordDiagnostic('slip','组合牵引需求超过静摩擦；编码器与实际车体运动可能不同',row);slipActive=true;}else slipActive=false;
 if(row.fault!=='none'&&!row.dropped&&Math.abs(cmd.left)+Math.abs(cmd.right)>.02&&rig.faultMotionFrames===1)
  recordDiagnostic('fault_motion','异常输入下控制器给出非零指令 · '+row.fault,row);
 const events={gate_contact:'车身碰到门框',cone_contact:'车身碰到锥桶',stale_stop:'目标轮速超过有效期',zebra_ignored:'未按顺序通过断口，本次跨线不计圈','cross_turn':'十字出口不是直行','gap_pvc_contact':'断口外压过PVC','cone_outer':'锥桶外侧通过','brick_contact':'车身与砖块投影重叠','gate_miss':'未正确穿过门净空','ring_aborted':'绕环未完整即离开环带','ring_missed':'通过环切点后少绕环'};
 while(judgeEventIndex<judge.events.length){let e=judge.events[judgeEventIndex++];if(events[e.type])recordDiagnostic(e.type,events[e.type]+' '+e.id,row);}
 updateDiagnosticMetrics();
}
function stashReview(row){
 let obj={frame:row.dropped?null:cloneFrame(frame),row:{...row},sensors:structuredClone(sensor)};
 reviewBuffer.push(obj);if(reviewBuffer.length>5)reviewBuffer.shift();
 for(let ev of diagnostics){if(ev.after>0){let size=(obj.frame?.rgb.length??0)+(obj.frame?.gray.length??0);if(evidenceBytes+size<=48*1024*1024){ev.frames.push(obj);evidenceBytes+=size;}ev.after--;if(reviewSelected===ev.id-1)drawReview();}}
}
function updateDiagnosticMetrics(){set('diagMiss',diagCounts.miss);set('diagFalse',diagCounts.false);set('diagControl',diagCounts.control);set('diagAccuracy',diagCounts.eval?fmt(100*diagCounts.correct/diagCounts.eval,1)+'% ('+diagCounts.correct+'/'+diagCounts.eval+')':'—');}
function updateDiagnostics(){const box=$('diagList');box.replaceChildren(...diagnostics.map((e,i)=>{let bt=document.createElement('button'),title=document.createElement('span'),sub=document.createElement('small');bt.className='diagEvent'+(reviewSelected===i?' selected':'');title.textContent=(e.severity.startsWith('recognition')?'识别':'控制 / 物理')+' · '+e.message;sub.textContent=fmt(e.t,2)+'s | F'+e.frame+' | 定位';bt.append(title,sub);bt.onclick=()=>{pause();reviewSelected=i;reviewIndex=Math.max(0,e.frames.findIndex(x=>x.row.frame===e.frame));updateDiagnostics();drawReview();drawMap();};return bt;}));if(!diagnostics.length)box.textContent='运行后自动保留失败前四帧、发生帧、后四帧（内存上限48MiB）。';updateDiagnosticMetrics();}
function drawReview(){let e=diagnostics[reviewSelected],cn=$('eventCamera');if(!e){set('eventFrameInfo','未选择事件');set('eventDetails','原始帧 / 算法预测 / 独立标签 / 左右轮指令');cn.getContext('2d').clearRect(0,0,cn.width,cn.height);return;}
 reviewIndex=C.clamp(reviewIndex,0,Math.max(0,e.frames.length-1));let item=e.frames[reviewIndex];if(!item){set('eventFrameInfo','帧预算已满');set('eventDetails',e.message+'；可导出轨迹按时间复现。');return;}
 let f=item.frame,x=item.row;if(f){cn.width=f.w;cn.height=f.h;makeImage(cn,f.rgb,f.w,f.h);}else{cn.width=camera.w;cn.height=camera.h;let ct=cn.getContext('2d');ct.fillStyle='#1a2532';ct.fillRect(0,0,cn.width,cn.height);ct.fillStyle='#bcd7e9';ct.font='12px Microsoft YaHei';ct.fillText('本帧丢失',15,25);}
 set('eventFrameInfo',reviewIndex+1+'/'+e.frames.length+' · F'+x.frame);set('eventDetails',e.message+'\n时刻 '+fmt(x.t,3)+' s；原始帧 '+(x.dropped?'无':'有效')+'\n独立标签 '+(V.names[x.truth]??x.truth)+' | 预测 '+(V.names[x.prediction]??x.prediction)+' '+fmt(x.confidence??0,2)+'\n控制 '+x.stage+' | 左/右命令 '+fmt(x.command?.left,3)+' / '+fmt(x.command?.right,3)+' m/s\n注意：这是记录帧，不是重新发控制指令。');
}
$('prevEventFrame').onclick=()=>{if(reviewSelected>=0){reviewIndex--;drawReview();}};$('nextEventFrame').onclick=()=>{if(reviewSelected>=0){reviewIndex++;drawReview();}};

function draw(truthOverride){
 drawMap();if(frame)makeImage($('camera'),frame.rgb,frame.w,frame.h);drawIpm(result);
 const ipm=result?.ipm;
 set('thresholdInfo',ipm?.threshold==null?'由相机计算':'大津 '+ipm.threshold+(ipm.shadowThreshold!=null&&ipm.shadowThreshold!==ipm.threshold?' · 暗区 '+ipm.shadowThreshold:''));
 let p=result??{},d=car.dynamics(),j=judge.summary(car.t);
 set('frameId','F'+String(frameId).padStart(6,'0')+(dropped?' · 丢帧':''));
 set('cameraLatency','渲染 '+fmt(lastRender,1)+' ms');set('algoLatency',mode==='python'?(frameId?'桥接往返 '+fmt(lastAlgo,1)+' ms':'等待本地帧'):'算法 '+fmt(lastAlgo,1)+' ms');
 set('pred',V.names[p.prediction]??p.prediction??'—');set('confidence',fmt((p.confidence??0)*100,0)+'%');$('confidenceFill').style.width=C.clamp((p.confidence??0)*100,0,100)+'%';
 set('stage',stageNames[p.stage]??p.stage??'—');set('offset',p.offset==null?'—':fmt(p.offset*100,1)+' cm');set('heading',p.heading==null?'—':fmt(p.heading*180/PI,1)+'°');set('gyro',fmt(sensor.gyroRadS*180/PI,1)+'°/s');set('wheels',fmt(car.vl,2)+' / '+fmt(car.vr,2));set('truth',V.names[truthOverride??C.label(scene,framePose??car.p)]??(truthOverride??'—'));set('reason',p.reason??'');let dyn=mode==='replay'||mode==='trace';set('bodySpeed',dyn?'基准 '+fmt((car.vl+car.vr)/2,2):fmt(d.bodyMps,2)+' m/s');set('slip',dyn?'未模拟':fmt(d.slip*100,1)+'% · '+fmt(d.slipAngle*180/PI,0)+'°');set('loadN',dyn?'—':fmt(d.normalN,2)+' / '+fmt(d.downforceN,2)+' N');set('traction',dyn?'—':fmt(d.tractionA,2)+' m/s²'+(d.limited?' 限幅':''));
 set('magState',mag.enabled?(reading?.detected?'有效':reading?.saturated?'饱和失效':'无可靠信号'):'关闭');
 set('magReadings',mag.enabled?(reading?.channels?.map(ch=>ch.name+' '+fmt(ch.amp,1)+'@'+fmt(ch.phaseDeg,0)+'°'+(ch.saturated?' SAT':'')).join(' · ')??'—'):'关闭；纯视觉/惯性可选');
 const angle=M.fieldAngle(reading,opts.magAxisDeg,opts.magPhaseBias);set('magAngle',mag.enabled?(angle===null?'幅值不足，不提供方向':'相对场线角 '+fmt(angle*180/PI,1)+'° · 强度 '+fmt(reading.strength,1)+' count；前后有二义性'):'正交相位仅给相对场线角');
 set('simTime',fmt(car.t,2)+' s');set('raceTime',j.timedSec===null?'—':fmt(j.timedSec,2)+' s');set('rms',fmt(j.rmsCm,2)+' cm');set('penalty',Object.keys(j.rings).length?j.estimatedRingPenalty+' s（暂）':'—');set('violations',j.gapIllegal+' / '+j.coneOuter);set('contacts',j.brickContacts+' / '+fmt(j.offRoadSec,2));
 let items=[];for(let r of scene.rings){let n=j.rings[r.id]??0,req=scene.laps||1;items.push({name:r.id+' '+(r.side===1?'右':'左')+'环',value:n+'/'+req,ok:n>=req});}
 if(scene.crosses.length)items.push({name:'十字直行',value:j.crossOk+' / '+(scene.id==='complex'?9:scene.laps?scene.laps*2*scene.crosses.length:scene.crosses.length),ok:j.crossOk>0,warn:j.crossFail>0});
 if(scene.zebras.length)items.push({name:'斑马线',value:j.zebra+' / '+(scene.laps?3:1),ok:j.zebra>=(scene.laps?3:1)});
 if(mag.enabled&&scene.gates?.length)items.push({name:'中门穿越',value:j.gatePass+' / 失败 '+j.gateMiss,ok:j.gatePass>0,warn:j.gateMiss>0});
 if(!items.length)items.push({name:'当前关卡',value:'实测回放',ok:car.t>0});$('eventCards').replaceChildren(...items.map(a=>{const d=document.createElement('div'),l=document.createElement('small'),v=document.createElement('b');d.className='event '+(a.warn?'warn':a.ok?'ok':'');l.textContent=a.name;v.textContent=a.value;d.append(l,v);return d;}));
 set('rigStatus',mode==='trace'||mode==='replay'?'回放模式 · 不执行轮速命令':'延迟 '+fmt(rig.delayMs,1)+' ms · 生效轮速 '+fmt(rig.applied.left)+' / '+fmt(rig.applied.right)+' m/s · 丢帧 '+rig.framesLost+' · 超时 '+rig.staleStops+' · 磁饱和 '+rig.saturation+' · 异常仍驱动 '+rig.faultMotionFrames);
 set('judgeStatus',rig.contact?'实体接触 · 请复位':j.completed?(j.stoppedAfterFinish?'双圈已停车':'双圈已跨线 · 未停车'):j.crossFail||j.gapIllegal||j.coneOuter?'规则诊断异常':car.t?'记录中':'等待运行');
 let progress=mode==='replay'?replay.s/replay.total:mode==='trace'?tracePos/loadedTrace.records.length:Math.min(1,car.dist/replay.total);$('progress').value=100*progress;set('progressText',fmt(100*progress,1)+'%');
}
function tick(now){requestAnimationFrame(tick);let delta=wallLast?Math.min(.12,(now-wallLast)/1000):0;wallLast=now;if(!run||busy)return;wallAccumulator+=delta*val('timeScale',1);let dt=1/camera.fps;if(wallAccumulator>=dt){wallAccumulator=Math.min(.3,wallAccumulator-dt);stepOnce();}}
async function startRun(){if(rig.contact)return;if(mode==='python'){if(location.protocol==='file:'){set('reason','从 03_Python桥接.cmd 启动后选 本地桥接模式。');return;}try{let r=await fetch('/api/health');if(!r.ok)throw Error();}catch(e){set('reason','Python 桥接不可用；请运行 03_Python桥接.cmd。');return;}}
 if(reloading)return;
 if(mode==='replay'&&replay.done)reset();run=true;wallAccumulator=0;syncRun();}
$('play').onclick=()=>run?pause():startRun();$('step').onclick=()=>{pause();stepOnce();};$('reset').onclick=()=>{loadedTrace=null;reset();};
for(let x of ['applyRig','applyGeometry','applyCamera','applyAlgo','applyDynamics','applyMag'])$(x).onclick=()=>{loadedTrace=null;reset();};
$('mode').onchange=()=>{loadedTrace=null;if($('mode').value==='vision'&&val('speed')>0.85)$('speed').value=.55;else if($('mode').value==='replay'&&val('speed')<.8)$('speed').value=1.3;reset();};
$('scene').onchange=()=>{loadedTrace=null;if(['magnetic','distant'].includes($('scene').value))$('magEnabled').checked=true;reset();};$('routeOn').onchange=drawMap;$('labelOn').onchange=drawMap;
$('lowGrip').onclick=()=>{$('muStatic').value='.25';$('muKinetic').value='.20';reset();};$('normalGrip').onclick=()=>{$('muStatic').value='.90';$('muKinetic').value='.72';$('gripScale').value=1;$('slipPatch').value=0;reset();};
function ab(cfg){let c=new C.Vehicle({x:0,y:0,a:0},cfg),dt=1/60;for(let i=0;i<120;i++)c.command({left:1.6,right:1.6},dt);for(let i=0;i<60;i++)c.command({left:1.75,right:1.45},dt);let p={...c.p},v=c.dynamics(),d=c.dist;for(let i=0;i<120;i++)c.command({left:0,right:0},dt);return {y:p.y,slip:v.slipSec,angle:v.slipAngle*180/PI,brake:c.dist-d,normal:v.normalN};}
$('compareDyn').onclick=()=>{let a=ab({...car.car,muStatic:.9,muKinetic:.72,suction:false}),b=ab({...car.car,muStatic:.25,muKinetic:.20,suction:false}),c=ab({...car.car,muStatic:.25,muKinetic:.20,suction:true,downforceN:3});set('dynCompare','｜高摩擦 / 低摩擦 / 低摩擦+3N 同指令：滑移时长 '+[a,b,c].map(z=>fmt(z.slip,2)).join(' / ')+' s，制动 '+[a,b,c].map(z=>fmt(z.brake,2)).join(' / ')+' m。');};
window.addEventListener('keydown',e=>{if(['INPUT','SELECT','TEXTAREA','BUTTON'].includes(document.activeElement?.tagName))return;const k=e.key.toLowerCase();if(['w','a','s','d','arrowup','arrowdown','arrowleft','arrowright'].includes(k)){keys.add(k);if(mode==='manual')e.preventDefault();}});
window.addEventListener('keyup',e=>keys.delete(e.key.toLowerCase()));window.addEventListener('blur',()=>keys.clear());
function download(blob,name){let a=document.createElement('a');a.href=URL.createObjectURL(blob);a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);}
const json=(obj,name)=>download(new Blob([JSON.stringify(obj,null,2)],{type:'application/json'}),name);
const stamp=()=>new Date().toISOString().replace(/[:.]/g,'-');
$('saveFrame').onclick=()=>{if(!dropped&&frame)$('camera').toBlob(b=>download(b,scene.id+'-raw-'+frameId+'.png'),'image/png');else set('captureMsg','当前丢帧，不能保存过期原图。');};
$('saveTrace').onclick=()=>json({format:'QJ27-trace-v1',config,customScene:config.sceneId==='custom'?scene:undefined,records:logs,rigStats:rig.stats(),judge:judge.summary(car.t),events:judge.events,diagnostics:diagnostics.map(({frames,...rest})=>({...rest,contextFrames:frames.map(x=>x.row.frame)})),confusion:stats},'QJ27-trace-'+stamp()+'.json');
function csvRows(rows){let columns=['frame','t','truth','prediction','confidence','offset','stage','dropped','dt','gyroMeasured','delayMs','fault','watchdog','renderMs','algorithmMs','magDetected','magStrength'];return columns.join(',')+'\r\n'+rows.map(r=>columns.map(k=>JSON.stringify(r[k]??'')).join(',')).join('\r\n');}
$('saveCsv').onclick=()=>download(new Blob(['\ufeff',csvRows(logs)],{type:'text/csv;charset=utf-8'}),'QJ27-eval-'+stamp()+'.csv');
const enc=new TextEncoder(),crcTable=Array.from({length:256},(_,i)=>{for(let j=0;j<8;j++)i=(i&1)?(0xedb88320^(i>>>1)):i>>>1;return i>>>0;});
function crc32(b){let a=0xffffffff;for(let i=0;i<b.length;i++)a=crcTable[(a^b[i])&255]^(a>>>8);return (a^0xffffffff)>>>0;}
function concat(a,b){let c=new Uint8Array(a.length+b.length);c.set(a);c.set(b,a.length);return c;}
function zip(entries){let parts=[],central=[],offset=0,len=0;for(let [name,bytes] of entries){let n=enc.encode(name),data=typeof bytes==='string'?enc.encode(bytes):bytes,crc=crc32(data),h=new Uint8Array(30+n.length),v=new DataView(h.buffer);v.setUint32(0,0x04034b50,true);v.setUint16(4,20,true);v.setUint16(6,0x800,true);v.setUint32(14,crc,true);v.setUint32(18,data.length,true);v.setUint32(22,data.length,true);v.setUint16(26,n.length,true);h.set(n,30);parts.push(h,data);
 let z=new Uint8Array(46+n.length),d=new DataView(z.buffer);d.setUint32(0,0x02014b50,true);d.setUint16(4,20,true);d.setUint16(6,20,true);d.setUint16(8,0x800,true);d.setUint32(16,crc,true);d.setUint32(20,data.length,true);d.setUint32(24,data.length,true);d.setUint16(28,n.length,true);d.setUint32(42,offset,true);z.set(n,46);central.push(z);len+=z.length;offset+=h.length+data.length;
 }let end=new Uint8Array(22),e=new DataView(end.buffer);e.setUint32(0,0x06054b50,true);e.setUint16(8,entries.length,true);e.setUint16(10,entries.length,true);e.setUint32(12,len,true);e.setUint32(16,offset,true);return new Blob([...parts,...central,end],{type:'application/zip'});}
$('saveDataset').onclick=()=>{if(!captures.length){set('captureMsg','先勾选采集原始帧并运行。');return;}let meta=[],files=[];captures.forEach(c=>{let f=c.frame,n='frames/F'+String(c.row.frame).padStart(6,'0')+(camera.gray?'.pgm':'.ppm'),head=enc.encode((camera.gray?'P5':'P6')+'\n'+f.w+' '+f.h+'\n255\n');files.push([n,concat(head,camera.gray?f.gray:f.rgb)]);meta.push({file:n,frame:c.row.frame,t:c.row.t,sensors:c.sensor});});files.push(['frames.json',JSON.stringify({format:'QJ27-dataset-v1',camera,config,frames:meta},null,2)],['truth.csv',csvRows(captures.map(c=>c.row))]);download(zip(files),'QJ27-frames-'+stamp()+'.zip');};
$('saveDiagnostics').onclick=()=>{let files=[],metadata=[];for(const ev of diagnostics){let rows=[];for(const q of ev.frames){let name=null;if(q.frame){const f=q.frame;name='events/E'+ev.id+'/F'+String(q.row.frame).padStart(6,'0')+(camera.gray?'.pgm':'.ppm');files.push([name,concat(enc.encode((camera.gray?'P5':'P6')+'\n'+f.w+' '+f.h+'\n255\n'),camera.gray?f.gray:f.rgb)]);}rows.push({file:name,row:q.row,sensors:q.sensors});}const {frames,...rest}=ev;metadata.push({...rest,frames:rows});}files.push(['diagnostics.json',JSON.stringify({format:'QJ27-diagnostics-v1',config,events:metadata,counts:diagCounts,confusion:stats},null,2)]);download(zip(files),'QJ27-diagnostics-'+stamp()+'.zip');};
// 导出与当前仿真参数一致的 C99 初始化值。行跨度和像素格式由采集驱动提供。
function boardHeader(config){
 const {cam,policy,dyn}=config;
 const number=value=>Number(value).toFixed(9).replace(/0+$/,'').replace(/\.$/,'.0')+'f';
 const fields=(source,keys)=>keys.map(([name,key])=>'    .'+name+' = '+number(source[key]??0)+',');
 return [
  '#ifndef QJ_SETUP_H','#define QJ_SETUP_H','#include "qj.h"','',
  '/* 仿真导出值。请按实际采集分辨率、安装位置和镜头重新标定。 */',
  '#define QJ_TRACK_M '+number(dyn.track),
  '#define QJ_CAMERA_FPS '+Number(cam.fps),'#define QJ_CAMERA_GRAY '+Number(cam.gray),'',
  'static const QjCamera qj_camera = {',
  '    .width = '+cam.w+',','    .height = '+cam.h+',',
  ...fields(cam,[['height_m','height'],['forward_m','forward'],['pitch_deg','pitch'],
    ['hfov_deg','hfov'],['k1','distortion'],['fx','fx'],['fy','fy'],['cx','cx'],
    ['cy','cy'],['k2','k2'],['p1','p1'],['p2','p2']]),
  '};','','static const QjSettings qj_settings = {',
  ...fields(policy,[['lane_width','laneWidth'],['speed','speed'],['ring_speed','ringSpeed'],
    ['lookahead','lookahead'],['max_gap','maxGap'],['mag_axis_deg','magAxisDeg'],
    ['mag_phase_deg','magPhaseBias'],['kp','pidKp'],['ki','pidKi'],['kd','pidKd']]),
  '    .order = '+policy.order+',',
  '    .allow_straight_gap = '+Number(policy.allowStraightGap)+',',
  '    .mag_assist = '+Number(policy.magAssist)+',',
  '};','#endif',''
 ].join('\n');
}
$('saveHeader').onclick=()=>download(new Blob([boardHeader(readSettings())],{type:'text/plain;charset=utf-8'}),'qj_setup.h');
$('saveCalibration').onclick=()=>json({version:'QJ27-1',note:'导出仿真设置，实车参数未校准',camera:config.cam,options:config.policy,vehicle:{track:config.dyn.track,axle:config.dyn.axle,encoderScale:null,gyroBias:null,gainsCalibrated:false}},'QJ27-calibration-'+stamp()+'.json');
$('saveScene').onclick=()=>json({format:'QJ27-scene-v1',scene},'QJ27-scene-'+scene.id+'.json');
function load(type){pause();readKind=type;$('fileInput').value='';$('fileInput').click();}
$('loadScene').onclick=()=>load('scene');$('loadTrace').onclick=()=>load('trace');
function validScene(s){return s&&s.w>=1&&s.w<=15&&s.h>=1&&s.h<=15&&s.roadWidth>=.2&&s.roadWidth<=1&&Array.isArray(s.roads)&&s.roads.length<200&&Array.isArray(s.route)&&s.route.length<50000&&s.route.length>1&&s.roads.every(r=>Array.isArray(r.points)&&r.points.length>=2&&r.points.length<50000&&r.points.every(p=>[p.x,p.y,p.a].every(Number.isFinite)))&&s.route.every(p=>[p.x,p.y,p.a].every(Number.isFinite));}
$('fileInput').onchange=async(e)=>{try{let f=e.target.files[0];if(!f||f.size>75e6)throw Error('文件太大或无内容');let data=JSON.parse(await f.text());if(readKind==='rig'){
  if(data.format!=='QJ27-rig-v1')throw Error('需要 QJ27 工况文件');
  setRigFields(data.settings);$('rigProfile').value='custom';loadedTrace=null;reset();
 }else if(readKind==='scene'){if(data.format!=='QJ27-scene-v1'||!validScene(data.scene))throw Error('场景格式无效');custom={...data.scene};for(let id of ['features','rings','crosses','bricks','cones','ramps','zebras','gates'])if(!Array.isArray(custom[id]))custom[id]=[];custom.id='custom';custom.title=String(custom.title??'自定义赛道').slice(0,70);if(!$('scene').querySelector('option[value=custom]'))$('scene').add(new Option('自定义场景','custom'));$('scene').value='custom';loadedTrace=null;reset();}
 else{if(data.format!=='QJ27-trace-v1'||!data.config||!Array.isArray(data.records)||data.records.length>24000||!data.records.every(r=>[r.pose?.x,r.pose?.y,r.pose?.a,r.t,r.frame].every(Number.isFinite)))throw Error('轨迹格式无效');if(data.config.sceneId==='custom'){if(!validScene(data.customScene))throw Error('自定义场景缺失');custom=data.customScene;}loadedTrace=data;reset(data.config);set('reason','载入轨迹，共 '+data.records.length+' 帧；回放不驱动算法。');} }catch(err){set('captureMsg','载入失败：'+err.message);}};
$('seekRing').onclick=()=>{const f=scene.features.find(x=>x.type.startsWith('ring_')||x.type==='figure8');if(!f){set('captureMsg','该场景没有圆环。');return;}pause();const p={x:f.x-.65*Math.cos(f.a),y:f.y-.65*Math.sin(f.a),a:f.a};resetPython=true;simulationId++;car.reset(p);rig=new QJRig.Rig(car,surface,camera,config.rig,mag);recordAngle=0;captures=[];judge.reset();trail=[{...p}];frameId=0;let z=0,b=1e30;for(let i=0;i<scene.route.length;i++){let q=scene.route[i],dd=(p.x-q.x)**2+(p.y-q.y)**2+(C.norm(p.a-q.a)*.05)**2;if(dd<b){b=dd;z=i;}}replay.s=replay.cum[z];preview();draw();set('reason','取帧诊断位置；若继续基准回放将从此处开始。完整完赛请先复位。');};
function applyCalibration(c){
 if(!c)return;
 const a=c.camera??{},o=c.options??{},v=c.vehicle??{};
 const fields={camHeight:a.height,camForward:a.forward,pitch:a.pitch,fov:a.hfov,fps:a.fps,distortion:a.distortion,
  expectedWidth:o.laneWidth,speed:o.speed,ringSpeed:o.ringSpeed,lookahead:o.lookahead,maxGap:o.maxGap,
  magCalAxis:o.magAxisDeg,magCalPhase:o.magPhaseBias,pidKp:o.pidKp,pidKi:o.pidKi,pidKd:o.pidKd,
  track:v.track,axle:v.axle,order:o.order};
 for(const [id,value] of Object.entries(fields))if(value!=null)$(id).value=value;
 for(const [id,value] of Object.entries({gray:a.gray,allowGap:o.allowStraightGap,magAssist:o.magAssist}))
  if(value!=null)$(id).checked=!!value;
 measuredLens=null;
 if(a.fx>0&&a.fy>0){
  const {w,h,fx,fy,cx=(w-1)/2,cy=(h-1)/2,k2=0,p1=0,p2=0}=a;
  measuredLens={w,h,fx,fy,cx,cy,k2,p1,p2};
 }
 const res=a.w+'x'+a.h;
 if(a.w>0&&a.h>0&&![...$('resolution').options].some(x=>x.value===res))
  $('resolution').add(new Option(a.w+'×'+a.h+' · 标定',res));
 if([...$('resolution').options].some(x=>x.value===res))$('resolution').value=res;
}
function reloadStatus(message,state=''){
 set('reloadStatus',message);
 $('reloadStatus').dataset.state=state;
}
function showAlgorithm(){
 const py=mode==='python',js=mode==='vision',offline=location.protocol==='file:';
 $('reloadAlgorithm').disabled=reloading||(!py&&!js)||(py&&offline);
 $('syncConfigLabel').hidden=!py;
 $('algorithmFiles').hidden=!(py||js);
 $('algorithmFiles').open=false;
 const info=py?pythonInfo:{entry:'user_policy.js',version:jsVersion,files:['simulator/vision.js','simulator/user_policy.js']};
 const native=py&&info?.policy==='simulator.native.Policy';
 $('boardActions').hidden=!native||offline||!info.board;
 set('algorithmSource',native?'C99 · algorithm/ · v'+info.version:(py?'Python':'JavaScript')+' · '+(info?.entry??'本地桥接')+(info?.version?' · v'+info.version:''));
 set('algorithmPaths',[info?.directory,...(info?.files??[])].filter(Boolean).join('\n')||'未连接本地算法');
 if(!py&&!js)reloadStatus('切换到 C99 或 JavaScript 闭环模式后可更新算法。');
 else if(py&&offline)reloadStatus('请使用 01_双击启动.cmd 打开 本地桥接模式。','error');
 else if(info?.error)reloadStatus(info.error,'error');
 else reloadStatus('在 VS Code 保存后点击更新。成功后复位并清空本轮记录。');
}
function loadScript(file){
 return new Promise((resolve,reject)=>{
  const script=document.createElement('script');
  script.src=file+'?update='+Date.now();
  let error;
  const trap=e=>{error=e.message+' · '+file+(e.lineno?' '+e.lineno:'');};
  window.addEventListener('error',trap);
  script.onload=script.onerror=e=>{
   window.removeEventListener('error',trap);
   script.remove();
   if(error||e.type==='error')reject(Error(error||'读取失败 '+file));
   else resolve();
  };
  document.head.append(script);
 });
}
async function reloadJS(){
 const previous=window.QJPolicyFactory;
 try{
  window.QJVision=undefined;
  await loadScript('vision.js');
  window.QJPolicyFactory=undefined;
  await loadScript('user_policy.js');
  const test=window.QJPolicyFactory({...opts});
  const q=test.step(cloneFrame(frame),structuredClone(sensor),{...camera});
  if(!window.QJVision?.names||typeof window.QJVision?.analyze!=='function'||typeof window.QJVision?.Controller!=='function')throw Error('vision.js 缺少接口');
  if(![q?.left,q?.right].every(Number.isFinite))throw Error('轮速输出无效');
  V=window.QJVision;
  jsVersion++;
 }catch(e){
  window.QJVision=V;
  window.QJPolicyFactory=previous;
  throw e;
 }
}
$('readBoard').onclick=()=>updateAlgorithm('read');
$('writeBoard').onclick=()=>updateAlgorithm('write');
$('reloadAlgorithm').onclick=()=>updateAlgorithm('reload');
async function updateAlgorithm(action){
 if(reloading)return;
 reloading=true;
 pause();
 document.body.inert=true;
 $('reloadAlgorithm').disabled=true;
 reloadStatus('正在读取本地文件并试运行…');
 try{
  while(busy)await new Promise(resolve=>setTimeout(resolve,16));
  if(mode==='python'){
   const request={sessionId:clientId};
   if(action==='write'){
    const {cam,policy,dyn}=readSettings();
    request.parameters={camera:cam,options:policy,vehicle:{track:dyn.track}};
   }
   const r=await fetch(action==='write'?'/api/board':'/api/reload',{method:'POST',
    headers:{'Content-Type':'application/json'},body:JSON.stringify(request)});
   const info=await r.json();
   if(r.status===404)throw Error('请关闭旧版桥接，重新运行 01_双击启动.cmd');
   if(!r.ok)throw Error(info.error||'桥接错误 '+r.status);
   pythonInfo=info;
   if(action!=='reload')applyCalibration(info.board);
   else if(checked('syncConfig'))applyCalibration(info.calibration);
  }else await reloadJS();
  loadedTrace=null;
  reset();
  const sync=mode==='python'&&checked('syncConfig')&&pythonInfo.calibration;
  const message=action==='write'?'已写入 qj_setup.h 和 calibration.json，编译回读一致，未烧录':
   action==='read'?'已从 qj_setup.h 读取板端参数':(sync?'已同步本地参数':'保留网页参数');
  reloadStatus(new Date().toLocaleTimeString('zh-CN')+' 更新成功 · '+message+' · 已复位','ok');
  set('reason','算法已更新。点击单步或开始查看新版本输出。');
 }catch(e){
  reloadStatus(e.name==='TimeoutError'?'更新超时，请检查桥接窗口并刷新确认版本':'更新失败 · '+e.message,'error');
 }finally{
  document.body.inert=false;
  reloading=false;
  $('reloadAlgorithm').disabled=false;
 }
};
async function init(){
 if(location.protocol!=='file:'){
  try{
   const r=await fetch('/api/health');
   if(!r.ok)throw Error('无法读取本地桥接');
   pythonInfo=await r.json();
   if($('mode').value==='python')applyCalibration(pythonInfo.calibration);
  }catch(e){pythonInfo={error:'请运行 01_双击启动.cmd 连接本地桥接。'};}
 }
 reset();
 if(initial.get('ring')==='1')$('seekRing').click();
 if(initial.get('autoplay')==='1')startRun();
 requestAnimationFrame(tick);
}
init();
})();
