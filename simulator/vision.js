/* Image-only reference algorithm. This module intentionally imports no scene, map, pose or truth. */
(function(root,factory){const m=factory();if(typeof module==='object'&&module.exports)module.exports=m;else root.QJVision=m;})(globalThis,()=>{
'use strict';
const PI=Math.PI,TAU=2*PI,clamp=(x,a,b)=>Math.min(b,Math.max(a,x)),sq=x=>x*x;
const names={normal:'普通 / 无环',curve:'弯道',ring_left:'左单环',ring_right:'右单环',figure8:'双侧八字',cross:'十字',gap:'路面终止',entry:'进路',zebra:'斑马线',obstacle:'红砖',unknown:'不确定'};
function calibration(c){
 const f=c.w/(2*Math.tan(c.hfov*PI/360)),p=c.pitch*PI/180;
 const measured=c.fx>0&&c.fy>0;
 return {f,cp:Math.cos(p),sp:Math.sin(p),fx:measured?c.fx:f,fy:measured?c.fy:f,
  cx:(measured?c.cx:null)??(c.w-1)/2,cy:(measured?c.cy:null)??(c.h-1)/2,
  forward:c.forward,height:c.height,distortion:c.distortion??0,k2:c.k2??0,p1:c.p1??0,p2:c.p2??0};
}
function project(k,x,y){
 const a=x-k.forward,cz=a*k.cp+k.height*k.sp;
 if(cz<=.0001)return null;
 const u=y/cz,v=(-a*k.sp+k.height*k.cp)/cz,r2=u*u+v*v,s=1+r2*(k.distortion+r2*k.k2);
 const dx=2*k.p1*u*v+k.p2*(r2+2*u*u),dy=k.p1*(r2+2*v*v)+2*k.p2*u*v;
 return [k.cx+k.fx*(u*s+dx),k.cy+k.fy*(v*s+dy)];
}
function luminance(frame,i,gray){
 if(gray)return frame.gray[i];
 const k=3*i;
 return (9798*frame.rgb[k]+19235*frame.rgb[k+1]+3735*frame.rgb[k+2]+16384)>>15;
}
function classifyPixel(frame,index,threshold,gray,shadow){
 if(!gray){
  const i=index*3,r=frame.rgb[i],g=frame.rgb[i+1],b=frame.rgb[i+2];
  if(r>g+27&&r>b+22)return 2;
  if(2*b>r+g+26)return 0;
  if(Math.max(r,g,b)-Math.min(r,g,b)<=10)threshold=shadow;
 }
 return luminance(frame,index,gray)>threshold?1:0;
}
function thresholds(frame,gray){
 const hist=new Uint32Array(256);
 for(let i=0;i<frame.w*frame.h;i++)hist[luminance(frame,i,gray)]++;
 const thr=splitHistogram(hist,255);
 return {thr,shadowThreshold:gray?thr:splitHistogram(hist,thr)};
}
function otsu(frame,gray){return thresholds(frame,gray).thr;}
function splitHistogram(hist,last){
 let sum=0,n=0;
 for(let i=0;i<=last;i++){sum+=i*hist[i];n+=hist[i];}
 let count=0,partial=0,best=-1,threshold=0;
 for(let t=0;t<=last;t++){
  if(!hist[t])continue;
  count+=hist[t];partial+=t*hist[t];
  if(count===n)return best<0?t:threshold;
  const d=sum*count-partial*n,score=d*d/(count*(n-count));
  if(score>best){best=score;threshold=t;}
 }
 return threshold;
}
function ipm(frame,camera,opts={}){const k=calibration(camera),x0=.15,dx=.035,nx=39,y0=-1.02,dy=.034,ny=61,mask=new Uint8Array(nx*ny),valid=new Uint8Array(nx*ny),rgb=new Uint8Array(nx*ny*3),{thr,shadowThreshold}=thresholds(frame,camera.gray);
 for(let j=0;j<nx;j++){let x=x0+j*dx;for(let i=0;i<ny;i++){let y=y0+i*dy,uv=project(k,x,y),m=j*ny+i,ii=m*3;if(!uv)continue;let px=Math.round(uv[0]),py=Math.round(uv[1]);if(px<0||px>=frame.w||py<0||py>=frame.h)continue;
  let n=py*frame.w+px;valid[m]=1;mask[m]=classifyPixel(frame,n,thr,camera.gray,shadowThreshold);rgb[ii]=frame.rgb[n*3];rgb[ii+1]=frame.rgb[n*3+1];rgb[ii+2]=frame.rgb[n*3+2];}}
 return {x0,dx,nx,y0,dy,ny,mask,valid,rgb,thr,threshold:thr,shadowThreshold,k};
}
// Moore boundary tracing. Start at either exposed side, including holes.
// A directed first step (not just the start pixel) closes a contour.
function boundaries8(m){
 const {nx,ny,mask,valid,y0,dy}=m,stride=ny+2;
 const road=new Uint8Array((nx+2)*stride),edge=new Uint8Array(road.length);
 const dirs=[1,stride+1,stride,stride-1,-1,-stride-1,-stride,1-stride];
 for(let j=0;j<nx;j++)for(let i=0;i<ny;i++){
  const k=j*ny+i;
  if(valid[k]&&(mask[k]===1||(i>0&&i+1<ny&&mask[k]===0&&mask[k-1]===1&&mask[k+1]===1)))
   road[(j+1)*stride+i+1]=1;
 }
 function follow(start,back){
  let p=start,second=-1;
  for(;;){
   let d=back,steps=0;
   while(steps<8&&!road[p+dirs[d]]){
    if(d===4)edge[p]|=1;
    if(d===0)edge[p]|=2;
    d=(d+1)&7;steps++;
   }
   if(steps===8)return;
   const next=p+dirs[d];
   if(p===start&&next===second)return;
   if(second<0)second=next;
   back=((d&6)+6)&7;p=next;
  }
 }
 const rows=[];
 for(let j=0;j<nx;j++){
  const bands=[];let first=-1;
  for(let i=0;i<ny;i++){
   const p=(j+1)*stride+i+1;
   if(!road[p])continue;
   if(!road[p-1]&&!(edge[p]&1))follow(p,4);
   if(!road[p+1]&&!(edge[p]&2))follow(p,0);
   if(edge[p]&1)first=i;
   if((edge[p]&2)&&i>first){
    const l=y0+(first-.5)*dy,r=y0+(i+.5)*dy;
    bands.push({l,r,center:(l+r)/2,w:r-l,clipL:first===0||!valid[j*ny+first-1],
     clipR:i===ny-1||!valid[j*ny+i+1]});
   }
  }
  rows.push(bands);
 }
 return rows;
}
function laneFit(m,expected,prior=0){const contours=boundaries8(m);let rows=[],last=clamp(prior,-.4,.4),slope=0,near=[];
 for(let j=0;j<m.nx;j++){const x=m.x0+j*m.dx,runs=contours[j];let choice=null,best=1e9;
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
 return {classification,fit,ipm:m,target,observed:nearRoad+farRoad>12,threshold:m.thr};
}

// 与 C 版相同，沿原图像素细化白路边缘，避免 34 mm 网格造成较大横偏。
function edgeY(frame,m,x,col,step){
 const point=i=>project(m.k,x,m.y0+i*m.dy).map(Math.round);
 const [x0,y0]=point(col),[x1,y1]=point(col+step);
 const count=Math.abs(x1-x0);
 let fraction=.5;
 for(let i=1;i<=count;i++){
  const y=y0+Math.sign(y1-y0)*Math.round(Math.abs(y1-y0)*i/count);
  const pixel=y*frame.w+x0+Math.sign(x1-x0)*i;
  if(classifyPixel(frame,pixel,m.thr,false,m.shadowThreshold)===1){
   fraction=(i-.5)/count;
   break;
  }
 }
 return m.y0+(col+step*fraction)*m.dy;
}

function brickTarget(state,frame,q,traveled){
 const m=q.ipm, width=state.opts.laneWidth, preview=.29;
 if(!state.brickLeft&&!state.brickRight&&!m.mask.includes(2))return null;
 let leftRows=0,rightRows=0,centerSum=0,weightSum=0,target=null;
 for(const [j,band] of q.fit.rows.entries()){
  if(!band||band.x>.96)continue;
  const leftCol=Math.floor((band.l-m.y0)/m.dy),rightCol=Math.ceil((band.r-m.y0)/m.dy);
  const valid=i=>i>=0&&i<m.ny&&m.valid[j*m.ny+i];
  function red(i,step){
   for(let n=0;n<2&&valid(i);n++,i+=step){
    const type=m.mask[j*m.ny+i];
    if(type===2)return true;
    if(type!==0)break;
   }
   return false;
  }
  const left=red(leftCol,-1),right=red(rightCol,1);
  leftRows+=Number(left);
  rightRows+=Number(right);
  const distance=Math.abs(band.x-preview);
  if(distance>.15)continue;
  if(!target||distance<Math.abs(target.x-preview))target=band;
  const useLeft=!left&&valid(leftCol),useRight=!right&&valid(rightCol);
  if(!useLeft&&!useRight)continue;
  if(useLeft&&useRight&&Math.abs(band.w-width)>.06)continue;
  const l=useLeft?edgeY(frame,m,band.x,leftCol,1):0;
  const r=useRight?edgeY(frame,m,band.x,rightCol,-1):0;
  const center=useLeft&&useRight?(l+r)/2:useLeft?l+width/2:r-width/2;
  const weight=1-distance/.16;
  centerSum+=center*weight;
  weightSum+=weight;
 }
 state.brickLeft=leftRows>=2?.36:Math.max(0,state.brickLeft-traveled);
 state.brickRight=rightRows>=2?.36:Math.max(0,state.brickRight-traveled);
 if(!target||!q.observed||!weightSum||(!state.brickLeft&&!state.brickRight))return null;
 const shift=(Number(state.brickLeft>0)-Number(state.brickRight>0))*.018;
 return {...target,c:centerSum/weightSum+shift};
}
// 两个内沿的圆心中点给出公共切点。拟合和阈值与 qj_eight.c 一致。
function fitInner(m,cx,cy,inner){
 let n=0,sx=0,sy=0,sz=0,xx=0,xy=0,yy=0,xz=0,yz=0;
 const lo=sq(inner-.16),hi=sq(inner+.16);
 function sample(x,y){
  const z=x*x+y*y;
  if(z<lo||z>hi)return;
  sx+=x;sy+=y;sz+=z;xx+=x*x;xy+=x*y;yy+=y*y;xz+=x*z;yz+=y*z;n++;
 }
 for(let j=0;j<m.nx;j++){
  const x=m.x0+j*m.dx-cx,dx=x<0?-1:1;
  if(Math.abs(x)>inner+.18)continue;
  for(let i=0;i<m.ny;i++){
   const k=j*m.ny+i;
   if(!m.valid[k]||m.mask[k]!==0)continue;
   const y=m.y0+i*m.dy-cy,dy=y<0?-1:1;
   if(j+dx>=0&&j+dx<m.nx&&m.mask[k+dx*m.ny]===1)sample(x+dx*m.dx/2,y);
   if(i+dy>=0&&i+dy<m.ny&&m.mask[k+dy]===1)sample(x,y+dy*m.dy/2);
  }
 }
 if(n<12)return null;
 xx-=sx*sx/n;xy-=sx*sy/n;yy-=sy*sy/n;xz-=sx*sz/n;yz-=sy*sz/n;
 const det=xx*yy-xy*xy;
 if(det<.0002*n*n)return null;
 const a=(xz*yy-yz*xy)/(2*det),b=(yz*xx-xz*xy)/(2*det);
 return {x:cx+a,y:cy+b,r:Math.sqrt((sz-2*(a*sx+b*sy))/n+a*a+b*b)};
}
function locateEight(m,a,half){
 const dx=a.r*Math.sin(a.h),dy=a.r*Math.cos(a.h);
 const l=fitInner(m,a.tx+dx,a.ty-dy,a.r-half),r=fitInner(m,a.tx-dx,a.ty+dy,a.r-half);
 if(!l||!r)return null;
 const tx=(l.x+r.x)/2,ty=(l.y+r.y)/2,radius=Math.hypot(l.x-r.x,r.y-l.y)/2;
 if(Math.abs(radius-a.r)>.13||Math.abs(l.r+half-radius)>.08||Math.abs(r.r+half-radius)>.08||
    Math.abs(tx-a.tx)>.2||Math.abs(ty-a.ty)>.2||r.y<=l.y)return null;
 return {tx,ty,h:Math.atan2(l.x-r.x,r.y-l.y),r:radius};
}
function refineRadius(a,q,half,c,t){
 const side=a.dirs[a.idx],m=q.ipm,cx=a.tx-side*a.r*t,cy=a.ty+side*a.r*c,outer=a.r+half;
 let sum=0,weight=0,count=0;
 for(const [j,band] of q.fit.rows.entries()){
  if(!band||band.x>.48)continue;
  const edge=side>0?band.l:band.r;
  const col=Math.round((edge-m.y0)/m.dy-side/2);
  if(col<0||col>=m.ny||!m.valid[j*m.ny+col]||m.mask[j*m.ny+col]!==0)continue;
  const x=band.x-cx;
  if(Math.abs(x)>.85*outer)continue;
  const span=Math.sqrt(sq(outer)-sq(x)),error=edge-(cy-side*span);
  if(Math.abs(error)>.22)continue;
  const slope=side*(c-outer/span)+x*t/span;
  sum+=slope*error;weight+=slope*slope;count++;
 }
 if(count>=3&&weight>1){
  a.r=clamp(a.r+.06*clamp(sum/weight,-.06,.06),.48,.95);
 }
}
function alignReturn(a,m,half){
 const side=a.dirs[a.idx],sr=side*a.r,dx=sr*Math.sin(a.h),dy=sr*Math.cos(a.h);
 const cx=a.tx-dx,cy=a.ty+dy,other=fitInner(m,a.tx+dx,a.ty-dy,a.r-half);
 if(!other||Math.abs(other.r+half-a.r)>.11)return;
 const x=side*(other.x-cx),y=side*(cy-other.y);
 if(Math.abs(Math.hypot(x,y)-2*a.r)>.20)return;
 const diff=Math.atan2(x,y)-a.h,error=Math.atan2(Math.sin(diff),Math.cos(diff));
 if(Math.abs(error)>.35)return;
 a.h+=.12*error;
 a.tx=cx+sr*Math.sin(a.h);
 a.ty=cy-sr*Math.cos(a.h);
}
function followEight(ctl,q,speed,ds,yaw){
 const a=ctl.active,half=ctl.opts.laneWidth/2,lead=clamp(speed*.14,.025,.085);
 const x=a.tx,y=a.ty;
 a.tx=Math.cos(yaw)*x+Math.sin(yaw)*y-ds*Math.cos(yaw/2);
 a.ty=Math.cos(yaw)*y-Math.sin(yaw)*x+ds*Math.sin(yaw/2);
 a.h-=yaw;
 if(ctl.stage==='ring_approach'&&a.tx>.38){
  const fit=locateEight(q.ipm,a,half);
  if(fit){
   const gain=a.seen?.2:1;
   for(const k of ['tx','ty','h','r'])a[k]+=gain*(fit[k]-a[k]);
   a.seen=true;
  }
 }
 if(ctl.stage==='ring_turn'&&a.turn>4.6&&a.turn<5.8)alignReturn(a,q.ipm,half);
 const c=Math.cos(a.h),t=Math.sin(a.h),lateral=a.ty*c-a.tx*t;
 a.remaining=a.tx*c+a.ty*t;
 const look=ctl.stage==='ring_approach'?clamp(a.remaining*.6,.34,.62):.34;
 if(ctl.stage==='ring_approach'){
  if(a.remaining>lead)return clamp(2*speed/look*(t+lateral/look),-1.2,1.2);
  ctl.stage='ring_turn';a.turn=0;
 }else{
  a.turn+=a.dirs[a.idx]*yaw;
  if(a.turn>5.2&&c>.86&&Math.abs(lateral)<.14&&a.remaining<=lead&&a.remaining>-.2){
   a.turn=0;
   if(++a.idx===2){
    ctl.stage='lane';ctl.active=null;ctl.cooldown=.65;ctl.prior=0;
    return 0;
   }
  }
 }
 if(a.turn>.70&&a.turn<3.75)refineRadius(a,q,half,c,t);
 const side=a.dirs[a.idx],cx=a.tx-side*a.r*t,cy=a.ty+side*a.r*c;
 const d=Math.hypot(cx,cy),error=side*(d-a.r),headingSin=-side*cx/d;
 return clamp(speed*(side/a.r+2/look*(headingSin+error/look)),-2,2);
}
class Controller{
 constructor(opts={}){this.opts={laneWidth:.45,speed:.7,ringSpeed:.48,lookahead:.43,order:1,allowStraightGap:false,maxGap:.85,...opts};this.reset();}
 reset(){this.brickLeft=0;this.brickRight=0;this.brickTrim=0;this.stage='lane';this.pending=null;this.active=null;this.prior=0;this.cooldown=0;this.lastM=null;this.lastTurn=0;this.stable=0;this.lastType='';this.lost=0;this.gapStart=null;}
 step(frame,sensors,camera){
  const opts=this.opts,dt=clamp(sensors.dt??1/30,0,.2),od=(sensors.leftM+sensors.rightM)/2,ds=this.lastM===null?0:Math.max(0,od-this.lastM);this.lastM=od;
  let q=analyze(frame,camera,opts,this.prior),p=q.classification,velocity=Math.max(.15,opts.speed),omega=0,why='';
  const passing=this.stage==='lane'&&brickTarget(this,frame,q,ds);
  if(passing){
   q.target=passing;
   velocity=Math.min(velocity,.34);
   why='红砖通行 · 补线后跟踪可通行区域';
  }else this.brickTrim=0;
  if(this.cooldown>0)this.cooldown=Math.max(0,this.cooldown-ds);
  if(passing)this.stable=0;
  else if(p.type===this.lastType)this.stable++;else{this.stable=1;this.lastType=p.type;}
  const wasLane=this.stage==='lane';
  if(wasLane&&this.cooldown===0&&['ring_left','ring_right','figure8'].includes(p.type)&&this.stable>=2&&p.confidence>.48&&p.d>.22&&
     (p.d<.68||(p.type==='figure8'&&p.d<1.16&&p.confidence>.60))){
   let dirs=p.type==='figure8'?[opts.order===-1?-1:1,opts.order===-1?1:-1]:[p.type==='ring_right'?1:-1];
   this.active={dirs,remaining:p.d,r:clamp(p.r??.60,.48,.95),turn:0,idx:0,type:p.type,tx:p.d,ty:0,h:0};this.stage='ring_approach';}
  const eight=this.active?.type==='figure8';
  if(!eight&&this.stage==='ring_approach'){
   this.active.remaining-=ds;if(p.type===this.active.type&&p.confidence>.48&&p.d<.75&&Math.abs(p.d-this.active.remaining)<.12&&this.active.remaining>.23)this.active.remaining=.86*this.active.remaining+.14*p.d;
   if(this.active.remaining<=.035){this.stage='ring_turn';this.active.turn=0;}
   velocity=Math.min(velocity,opts.ringSpeed);
   why='视觉识别后按实测里程接近切点';
  }
  if(eight){
   velocity=Math.min(velocity,opts.ringSpeed);
   omega=followEight(this,q,velocity,wasLane?0:ds,wasLane?0:(sensors.gyroRadS??0)*dt);
   const a=this.active;
   if(a){
    const progress=this.stage==='ring_approach'?'距切点 '+(a.remaining*100).toFixed(1)+' cm':'已转 '+Math.round(a.turn*180/PI)+'°';
    why='八字 · '+(a.dirs[a.idx]>0?'右':'左')+'环 · 半径 '+(a.r*100).toFixed(1)+' cm · '+progress;
   }else why='八字 · 出环';
   if(this.stage==='ring_approach'&&(!q.target||!q.observed)){
    velocity=omega=0;
    why='无可靠路面，停车';
   }
  }else if(this.stage==='ring_turn'){
   let a=this.active,side=a.dirs[a.idx];a.turn+=Math.max(0,side*(sensors.gyroRadS??0)*dt);
   velocity=Math.min(opts.ringSpeed,velocity);omega=side*velocity/a.r;
   // Modest visible correction only outside ambiguous overlap. The rotation phase uses relative IMU integration.
   if(a.turn>.65&&a.turn<TAU-.65&&q.target&&q.target.w<opts.laneWidth*1.32&&q.target.w>opts.laneWidth*.65)omega+=clamp(q.fit.offset*2.5,-.30,.30);
   if(a.turn>=TAU-.035){a.idx++;if(a.idx>=a.dirs.length){this.stage='lane';this.active=null;this.cooldown=.65;this.prior=0;}
    else a.turn=0;}
   why='图像定环型和半径，编码器 / 相对陀螺完成环行';
  }else{
   if(q.target&&q.observed){this.lost=0;this.gapStart=null;const t=q.target;let y=t.c,x=t.x;this.prior=clamp(q.fit.offset*.45,-.25,.25);
    if(this.stage==='ring_approach'&&this.active){y=q.fit.offset+Math.tan(q.fit.heading)*x;this.prior=q.fit.offset*.25;}
    if(!passing&&p.type==='cross'){y=q.fit.offset+Math.tan(q.fit.heading)*x;}
    if(p.type==='entry')velocity=Math.min(velocity,.35);
    omega=clamp(2*velocity*y/(x*x+y*y),-5,5);
    if(passing){
     const gyro=sensors.gyroRadS??0;
     if(ds>0&&Math.abs(omega)<.13&&Math.abs(gyro)<.15)
      this.brickTrim=clamp(this.brickTrim+1.8*dt*(omega-gyro),-.10,.10);
     omega+=this.brickTrim;
    }
   }else{
    this.lost+=ds;if(this.gapStart===null)this.gapStart=od;
    if(opts.allowStraightGap&&od-this.gapStart<opts.maxGap){velocity=Math.min(velocity,.25);omega=0;why='按用户设定的短直断口里程低速前进';}
    else {velocity=0;omega=0;why='无可靠道路，等待断口导航 / 手动控制';}
   }
  }
  if(!passing&&opts.magAssist&&this.stage==='lane'&&sensors.mag?.detected&&(!q.target||p.type==='entry'||p.type==='gap')){let f=sensors.mag.channels[0],r=sensors.mag.channels[1],phase=-(opts.magPhaseBias??0)*PI/180,rr=r.re*Math.cos(phase)-r.im*Math.sin(phase),ii=r.re*Math.sin(phase)+r.im*Math.cos(phase),corr=f.re*rr+f.im*ii,a=Math.atan2((corr>=0?1:-1)*r.amp,Math.max(.001,f.amp))+(opts.magAxisDeg??0)*PI/180;velocity=Math.min(opts.speed,.32);omega=clamp(1.85*a,-1.3,1.3);if(q.target&&q.observed&&sensors.mag.strength>350){let va=2*velocity*q.target.c/(q.target.x*q.target.x+q.target.c*q.target.c);omega=clamp(.36*omega+.64*va,-1.3,1.3);}why='150kHz幅比 / 相位辅助；假定粗对准门正向';}
  let b=sensors.track??.155,left=velocity+omega*b/2,right=velocity-omega*b/2;
  const result={left,right,prediction:p.type,confidence:p.confidence??0,stage:passing?'pass_brick':this.stage,reason:why||'可见白/蓝边界与局部中线',target:q.target,offset:q.fit.offset,heading:q.fit.heading,classification:p,ipm:q.ipm,rows:q.fit.rows,turn:this.active?.turn??null};
  if(eight&&this.active){
   const a=this.active;
   Object.assign(result,{eightSide:a.dirs[a.idx],eightRadius:a.r,eightRemaining:a.remaining});
  }
  return result;
 }
}
return {Controller,analyze,ipm,names,project,calibration,otsu,boundaries8};
});
