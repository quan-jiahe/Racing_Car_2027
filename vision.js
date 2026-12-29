/* Image-only reference algorithm. This module intentionally imports no scene, map, pose or truth. */
(function(root,factory){const m=factory();if(typeof module==='object'&&module.exports)module.exports=m;else root.QJVision=m;})(globalThis,()=>{
'use strict';
const PI=Math.PI,TAU=2*PI,clamp=(x,a,b)=>Math.min(b,Math.max(a,x)),sq=x=>x*x;
const names={normal:'普通 / 无环',curve:'弯道',ring_left:'左单环',ring_right:'右单环',figure8:'双侧八字',cross:'十字',gap:'路面终止',entry:'进路',zebra:'斑马线',obstacle:'红砖',unknown:'不确定'};
function calibration(c){let f=c.w/(2*Math.tan(c.hfov*PI/360)),p=c.pitch*PI/180;return {f,cp:Math.cos(p),sp:Math.sin(p),cx:(c.w-1)/2,cy:(c.h-1)/2,forward:c.forward,height:c.height,distortion:c.distortion??0};}
function project(k,x,y){let a=x-k.forward,cz=a*k.cp+k.height*k.sp;if(cz<=.0001)return null;let u=y/cz,v=(-a*k.sp+k.height*k.cp)/cz,s=1+k.distortion*(u*u+v*v);return [k.cx+k.f*u*s,k.cy+k.f*v*s];}
function classifyPixel(frame,index,threshold,gray){let i=index*3,r=frame.rgb[i],g=frame.rgb[i+1],b=frame.rgb[i+2],lum=frame.gray?.[index]??(.299*r+.587*g+.114*b);
 if(!gray&&r>g+27&&r>b+22)return 2; // brick candidate
 if(!gray&&b>(r+g)/2+13)return 0; // blue cloth
 return lum>=threshold?1:0;
}
function thresholds(frame,gray){const hist=new Uint32Array(256);for(let i=0;i<frame.w*frame.h;i+=3)hist[frame.gray?.[i]??Math.round((frame.rgb[i*3]+frame.rgb[i*3+1]+frame.rgb[i*3+2])/3)]++;let n=hist.reduce((a,b)=>a+b,0),sum=0,p90=0;for(let i=0;i<256;i++){sum+=hist[i];if(sum>=n*.9){p90=i;break;}}return gray?Math.max(91,p90*.59):Math.max(57,p90*.46);}
function ipm(frame,camera,opts={}){const k=calibration(camera),x0=.15,dx=.035,nx=39,y0=-1.02,dy=.034,ny=61,mask=new Uint8Array(nx*ny),valid=new Uint8Array(nx*ny),rgb=new Uint8Array(nx*ny*3),thr=thresholds(frame,camera.gray);
 for(let j=0;j<nx;j++){let x=x0+j*dx;for(let i=0;i<ny;i++){let y=y0+i*dy,uv=project(k,x,y),m=j*ny+i,ii=m*3;if(!uv)continue;let px=Math.round(uv[0]),py=Math.round(uv[1]);if(px<0||px>=frame.w||py<0||py>=frame.h)continue;
  let n=py*frame.w+px;valid[m]=1;mask[m]=classifyPixel(frame,n,thr,camera.gray);rgb[ii]=frame.rgb[n*3];rgb[ii+1]=frame.rgb[n*3+1];rgb[ii+2]=frame.rgb[n*3+2];}}
 return {x0,dx,nx,y0,dy,ny,mask,valid,rgb,thr,k};
}
function scanRuns(m,j,want){const {ny,mask,valid,y0,dy}=m;let out=[],first=-1,last=-1,gap=0;
 // fill tiny gaps (black edge tape and raster aliasing); a red brick isn't silently treated as road.
 function push(){if(first!==-1){let l=y0+(first-.5)*dy,r=y0+(last+.5)*dy;if(r-l>.055)out.push({l,r,center:(l+r)/2,w:r-l,clipL:first===0||!valid[j*ny+first-1],clipR:last===ny-1||!valid[j*ny+last+1]});}first=-1;last=-1;gap=0;}
 for(let i=0;i<ny;i++){let q=j*ny+i;if(valid[q]&&mask[q]===1){if(first===-1)first=i;last=i;gap=0;}else if(first!==-1){gap++;if(!valid[q]||mask[q]===2||gap>1)push();}}
 push();return out;}
function laneFit(m,expected,prior=0){let rows=[],last=clamp(prior,-.4,.4),slope=0,near=[];
 for(let j=0;j<m.nx;j++){const x=m.x0+j*m.dx,runs=scanRuns(m,j,expected);let choice=null,best=1e9;
  for(let r of runs){let center=r.center;if(r.clipL&&!r.clipR)center=r.r-expected/2;if(r.clipR&&!r.clipL)center=r.l+expected/2;
   if(r.w>expected*1.12&&!r.clipL&&!r.clipR){center=clamp(last,r.l+expected/2,r.r-expected/2);}
   if(r.clipL&&r.clipR)center=clamp(last,r.l,r.r);let cost=Math.abs(center-last)+.20*Math.abs(Math.min(r.w,expected*2)-expected);
   if(cost<best){best=cost;choice={...r,c:center};}}
  if(!choice||best>expected*.95){rows.push(null);continue;}last=last*.18+choice.c*.82;rows.push({x,...choice,c:last});
  if(x<=.48&&choice.w>expected*.76&&choice.w<expected*1.14&&!choice.clipL&&!choice.clipR)near.push([x,last]);
 }
 let offset=prior,heading=0;
 if(near.length>=3){let x=0,y=0,xx=0,xy=0,n=near.length;for(let p of near){x+=p[0];y+=p[1];xx+=p[0]*p[0];xy+=p[0]*p[1];}slope=clamp((n*xy-x*y)/Math.max(1e-5,n*xx-x*x),-.9,.9);offset=clamp((y-slope*x)/n,-.55,.55);heading=Math.atan(slope);}
 else {let p=rows.find(Boolean);if(p)offset=clamp(p.c,-.45,.45);}
 return {rows,offset,heading};
}
function templateClass(m,fit,width){
 const ch=Math.cos(fit.heading),sh=Math.sin(fit.heading),half=width/2,pts=[];
 // Selection uses camera-projected visibility only. Generic geometric templates are independent of any world map.
 for(let j=0;j<m.nx;j+=2)for(let i=0;i<m.ny;i+=2){let k=j*m.ny+i;if(!m.valid[k]||m.mask[k]===2)continue;let f0=m.x0+j*m.dx,l0=m.y0+i*m.dy-fit.offset,f=f0*ch+l0*sh,l=-f0*sh+l0*ch;if(f<.14||f>1.35||Math.abs(l)>1.05)continue;pts.push({f,l,has:m.mask[k]===1,weight:f<.82?1:.75,base:Math.abs(l)<half});}
 if(pts.length<55)return {type:'unknown',confidence:0,error:1,d:0,r:.6};
 let W=pts.reduce((a,p)=>a+p.weight,0);
 function error(kind,d,r,side){let err=0,ri=sq(Math.max(0,r-half)),ro=sq(r+half);for(let p of pts){let pred=p.base;if(kind==='gap'){pred=pred&&p.f<d;}
  else if(kind==='cross'){pred=pred||Math.abs(p.f-d)<half;}
  else if(kind!=='normal'){let x=p.f-d,l=p.l-side*r,v=x*x+l*l,c=v>=ri&&v<=ro;
   if(kind==='figure8'){l=p.l+side*r;v=x*x+l*l;c=c||(v>=ri&&v<=ro);}
   if(kind==='curve')pred=(p.base&&p.f<d)||(c&&p.f>=d-.01);
   else pred=pred||c;}
  if(pred!==p.has)err+=p.weight;}
 return err/W;
 }
 const bestNormal={type:'normal',d:0,r:.6,side:0,error:error('normal',0,.6,0)};
 let best={...bestNormal},second={error:1.1};
 const bestBy={normal:bestNormal};
 function test(kind,d,r,side){let type=kind==='ring'?(side===1?'ring_right':'ring_left'):kind,e=error(kind,d,r,side);
  const complexity=kind==='figure8'?.018:kind==='ring'?.012:kind==='cross'?.010:kind==='curve'?.010:kind==='gap'?.006:0;
  const z={type,d,r,side,error:e+complexity};if(!bestBy[type]||z.error<bestBy[type].error)bestBy[type]=z;}
 for(let d=.18;d<=1.70;d+=.08){test('cross',d,.6,1);test('gap',d,.6,1);for(let r of [.50,.55,.60,.65,.72,.86]){test('ring',d,r,1);test('ring',d,r,-1);test('figure8',d,r,1);test('curve',d,r,1);test('curve',d,r,-1);}}
 const ranked=Object.values(bestBy).sort((a,b)=>a.error-b.error);best=ranked[0];second=ranked[1]??second;
 let improvement=bestNormal.error-best.error,margin=second.error-best.error,confidence=clamp((1-best.error*2.8)*(.38+clamp(improvement*5,0,.62))*(.75+clamp(margin*3,0,.25)),0,1);
 if(best.type!=='normal'&&(improvement<.045||best.error>.31||margin<.008)){return {...best,type:'normal',confidence:clamp(.42-best.error,.05,.55),candidate:best.type,alternatives:ranked.map(({type,error,d,r})=>({type,error,d,r}))};}
 return {...best,confidence,improvement,margin,normalError:bestNormal.error,alternatives:ranked.map(({type,error,d,r})=>({type,error,d,r}))};
}
function analyze(frame,camera,opts={},prior=0){let width=opts.laneWidth??.45,m=ipm(frame,camera,opts),fit=laneFit(m,width,prior),classification=templateClass(m,fit,width);let obs=0,nearRed=0,farRoad=0,nearRoad=0;
 for(let j=0;j<m.nx;j++)for(let i=0;i<m.ny;i++){let q=j*m.ny+i,x=m.x0+j*m.dx,y=m.y0+i*m.dy;if(m.valid[q]&&Math.abs(y-fit.offset)<width*.74){if(m.mask[q]===2){obs++;if(x<.65)nearRed++;}if(m.mask[q]===1){if(x<.52)nearRoad++;else farRoad++;}}}
 // Detect tape with alternating black stripes over the middle of the PVC; no hidden tag.
 let stripes=0;for(let j=0;j<m.nx;j++){let count=0,need=0;for(let i=0;i<m.ny;i++){let q=j*m.ny+i,y=m.y0+i*m.dy;if(!m.valid[q]||Math.abs(y-fit.offset)>width*.42)continue;need++;if(m.mask[q]===0){let r=m.rgb[q*3],g=m.rgb[q*3+1],b=m.rgb[q*3+2];if(r<70&&g<70&&b<70)count++;}}if(need>4&&count>=2&&count/need>.22&&count/need<.80)stripes++;}
 if(obs>5&&nearRed>1)classification={...classification,type:'obstacle',confidence:clamp(obs/55,.45,.95)};
 else if(stripes>=2&&classification.type==='normal')classification={...classification,type:'zebra',confidence:.6};
 if(nearRoad<4&&farRoad>25)classification={...classification,type:'entry',confidence:.65};
 else if(nearRoad<3&&farRoad<5)classification={...classification,type:'gap',confidence:.75};
 const look=opts.lookahead??.43;let target=fit.rows.filter((r)=>r&&r.x>.20&&r.x<.92).reduce((a,b)=>!a||Math.abs(b.x-look)<Math.abs(a.x-look)?b:a,null);
 // Black/blue obstacles alter the observed road band; choose an available side using red-pixel centroid, not scene positions.
 let avoidLat=0;if(obs>5&&nearRed>1){let sum=0,n=0;for(let j=0;j<m.nx;j++)if(m.x0+j*m.dx<.75)for(let i=0;i<m.ny;i++)if(m.mask[j*m.ny+i]===2){sum+=m.y0+i*m.dy;n++;}if(n)avoidLat=sum/n>fit.offset?-.105:.105;}
 return {classification,fit,ipm:m,target,observed:nearRoad+farRoad>12,avoidLat,threshold:m.thr};
}
class Controller{
 constructor(opts={}){this.opts={laneWidth:.45,speed:.7,ringSpeed:.48,lookahead:.43,order:1,allowStraightGap:false,maxGap:.85,...opts};this.reset();}
 reset(){this.stage='lane';this.pending=null;this.active=null;this.prior=0;this.cooldown=0;this.lastM=null;this.lastTurn=0;this.stable=0;this.lastType='';this.lost=0;this.gapStart=null;}
 step(frame,sensors,camera){
  const opts=this.opts,dt=clamp(sensors.dt??1/30,0,.2),od=(sensors.leftM+sensors.rightM)/2,ds=this.lastM===null?0:Math.max(0,od-this.lastM);this.lastM=od;
  let q=analyze(frame,camera,opts,this.prior),p=q.classification,velocity=Math.max(.15,opts.speed),omega=0,why='';
  if(this.cooldown>0)this.cooldown=Math.max(0,this.cooldown-ds);
  if(p.type===this.lastType)this.stable++;else{this.stable=1;this.lastType=p.type;}
  if(this.stage==='lane'&&this.cooldown===0&&['ring_left','ring_right','figure8'].includes(p.type)&&this.stable>=2&&p.confidence>.48&&p.d<.68&&p.d>.22){
   let dirs=p.type==='figure8'?[opts.order===-1?-1:1,opts.order===-1?1:-1]:[p.type==='ring_right'?1:-1];
   this.active={dirs,remaining:p.d,r:clamp(p.r??.60,.48,.95),turn:0,idx:0,type:p.type};this.stage='ring_approach';}
  if(this.stage==='ring_approach'){
   this.active.remaining-=ds;if(p.type===this.active.type&&p.confidence>.48&&p.d<.75&&Math.abs(p.d-this.active.remaining)<.12&&this.active.remaining>.23)this.active.remaining=.86*this.active.remaining+.14*p.d;
   if(this.active.remaining<=.035){this.stage='ring_turn';this.active.turn=0;}
   velocity=Math.min(velocity,opts.ringSpeed);
   why='视觉识别后按实测里程接近切点';
  }
  if(this.stage==='ring_turn'){
   let a=this.active,side=a.dirs[a.idx];a.turn+=Math.max(0,side*(sensors.gyroRadS??0)*dt);
   velocity=Math.min(opts.ringSpeed,velocity);omega=side*velocity/a.r;
   // Modest visible correction only outside ambiguous overlap. The rotation phase uses relative IMU integration.
   if(a.turn>.65&&a.turn<TAU-.65&&q.target&&q.target.w<opts.laneWidth*1.32&&q.target.w>opts.laneWidth*.65)omega+=clamp(q.fit.offset*2.5,-.30,.30);
   if(a.turn>=TAU-.035){a.idx++;if(a.idx>=a.dirs.length){this.stage='lane';this.active=null;this.cooldown=.65;this.prior=0;}
    else a.turn=0;}
   why='图像定环型和半径，编码器 / 相对陀螺完成环行';
  }else{
   if(q.target&&q.observed){this.lost=0;this.gapStart=null;const t=q.target;let y=t.c+q.avoidLat,x=t.x;this.prior=clamp(q.fit.offset*.45,-.25,.25);
    if(this.stage==='ring_approach'&&this.active){y=q.fit.offset+Math.tan(q.fit.heading)*x;this.prior=q.fit.offset*.25;}
    if(p.type==='cross'){y=q.fit.offset+Math.tan(q.fit.heading)*x;}
    if(p.type==='entry')velocity=Math.min(velocity,.35);
    omega=clamp(2*velocity*y/(x*x+y*y),-5,5);
   }else{
    this.lost+=ds;if(this.gapStart===null)this.gapStart=od;
    if(opts.allowStraightGap&&od-this.gapStart<opts.maxGap){velocity=Math.min(velocity,.25);omega=0;why='按用户设定的短直断口里程低速前进';}
    else {velocity=0;omega=0;why='无可靠道路，等待断口导航 / 手动控制';}
   }
  }
  if(opts.magAssist&&this.stage==='lane'&&sensors.mag?.detected&&(!q.target||p.type==='entry'||p.type==='gap')){let f=sensors.mag.channels[0],r=sensors.mag.channels[1],phase=-(opts.magPhaseBias??0)*PI/180,rr=r.re*Math.cos(phase)-r.im*Math.sin(phase),ii=r.re*Math.sin(phase)+r.im*Math.cos(phase),corr=f.re*rr+f.im*ii,a=Math.atan2((corr>=0?1:-1)*r.amp,Math.max(.001,f.amp))+(opts.magAxisDeg??0)*PI/180;velocity=Math.min(opts.speed,.32);omega=clamp(1.85*a,-1.3,1.3);if(q.target&&q.observed&&sensors.mag.strength>350){let va=2*velocity*q.target.c/(q.target.x*q.target.x+q.target.c*q.target.c);omega=clamp(.36*omega+.64*va,-1.3,1.3);}why='150kHz幅比 / 相位辅助；假定粗对准门正向';}
  let b=sensors.track??.155,left=velocity+omega*b/2,right=velocity-omega*b/2;
  const result={left,right,prediction:p.type,confidence:p.confidence??0,stage:this.stage,reason:why||'可见白/蓝边界与局部中线',target:q.target,offset:q.fit.offset,heading:q.fit.heading,classification:p,ipm:q.ipm,rows:q.fit.rows,turn:this.active?.turn??null};
  return result;
 }
}
return {Controller,analyze,ipm,names,project,calibration};
});
