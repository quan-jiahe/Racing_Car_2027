/* 150 kHz middle gate: quasi-static finite rectangular loop, synthetic receiver ADC.
   Supply current is NOT coil current. All gain/noise/current values are tunable examples. */
(function(root,factory){let m=factory();if(typeof module==='object'&&module.exports)module.exports=m;else root.QJMag=m;})(globalThis,()=>{
'use strict';
const PI=Math.PI,clamp=(x,a,b)=>Math.min(b,Math.max(a,x));
const DEFAULT={enabled:false,frequency:150000,turns:5,coilCurrentA:.65,maxRange:3.0,gain:1.5e9,noise:1.1,bias:0,phaseBiasDeg:0,saturation:1700,threshold:5,adcHz:600000,samples:48,forward:.13,height:.055,spacing:.11,axisDeg:0,dropout:0};
function rnd(x){x|=0;x^=x>>>16;x=Math.imul(x,0x7feb352d);x^=x>>>15;x=Math.imul(x,0x846ca68b);return ((x^(x>>>16))>>>0)/4294967295;}
function segment(p,a,b){let u=b.map((v,i)=>v-a[i]),L=Math.hypot(...u);u=u.map(v=>v/L);let r=p.map((v,i)=>v-a[i]),q=r.reduce((s,v,i)=>s+v*u[i],0),rr=r.map((v,i)=>v-q*u[i]),rho=Math.max(.000144,rr.reduce((s,v)=>s+v*v,0)),t=q-L,I=(q/Math.sqrt(rho+q*q)-t/Math.sqrt(rho+t*t))/rho;
 return [u[1]*rr[2]-u[2]*rr[1],u[2]*rr[0]-u[0]*rr[2],u[0]*rr[1]-u[1]*rr[0]].map(v=>v*I);}
function field(g,p,opt={}){const c=Math.cos(g.a),s=Math.sin(g.a),dx=p.x-g.x,dy=p.y-g.y,x=c*dx+s*dy,y=-s*dx+c*dy,z=p.z??.055,w=g.width??.36,h=g.height??.36,low=.012;
 if(g.enabled===false)return [0,0,0];
 const points=[[0,-w/2,low],[0,w/2,low],[0,w/2,h+low],[0,-w/2,h+low],[0,-w/2,low]],B=[0,0,0],k=1e-7*opt.turns*opt.coilCurrentA;
 // No geometric detection radius. maxRange is a gain calibration at the reference noise floor.
 for(let i=0;i<4;i++){let v=segment([x,y,z],points[i],points[i+1]);for(let a=0;a<3;a++)B[a]+=v[a]*k;}
 return [B[0]*c-B[1]*s,B[0]*s+B[1]*c,B[2]];}
function dft(adc,fs,f){let mean=adc.reduce((a,b)=>a+b,0)/adc.length,re=0,im=0;for(let i=0;i<adc.length;i++){let p=2*PI*f*i/fs,v=adc[i]-mean;re+=v*Math.cos(p);im-=v*Math.sin(p);}re*=2/adc.length;im*=2/adc.length;return {amp:Math.hypot(re,im),phaseDeg:Math.atan2(im,re)*180/PI,re,im};}
function receiver(scene,p,opt={},frame=0,seed=27){opt={...DEFAULT,...opt};let c=Math.cos(p.a),s=Math.sin(p.a),cfg=opt.channels??[{name:'F',forward:opt.forward,side:0,angle:opt.axisDeg},{name:'R',forward:opt.forward,side:0,angle:opt.axisDeg+90},{name:'L',forward:opt.forward,side:-opt.spacing/2,angle:opt.axisDeg},{name:'R2',forward:opt.forward,side:opt.spacing/2,angle:opt.axisDeg}];
 const active=opt.enabled&&rnd(seed+frame*59359)>opt.dropout,gates=(scene.gates??[]),sourcePhase=rnd(seed+frame*17021)*2*PI;
 const channels=cfg.map((k,j)=>{let f=k.forward??opt.forward,y=k.side??0,pos={x:p.x+f*c-y*s,y:p.y+f*s+y*c,z:k.height??opt.height},ang=p.a+(k.angle??0)*PI/180,tilt=(k.tilt??0)*PI/180,ls=Array.from({length:Math.max(8,Math.min(96,opt.samples))},()=>0),signal=0;
 if(active){for(const g of gates){let B=field(g,pos,opt),proj=(B[0]*Math.cos(ang)+B[1]*Math.sin(ang))*Math.cos(tilt)+B[2]*Math.sin(tilt);signal+=proj*opt.gain*(opt.maxRange/3)**3*(k.gain??1);}}
 let saturated=false;
 for(let n=0;n<ls.length;n++){
  const raw=signal*Math.cos(2*PI*opt.frequency*n/opt.adcHz+sourcePhase+((j===1?opt.phaseBiasDeg:0)+(k.phaseDeg??0))*PI/180)
   +(rnd(seed+frame*1231+j*789221+n*37)-.5)*opt.noise*4;
  const v=2048+(k.bias??opt.bias)+clamp(raw,-opt.saturation,opt.saturation);
  if(Math.abs(raw)>=opt.saturation||v<=0||v>=4095)saturated=true;
  ls[n]=clamp(Math.round(v),0,4095);
 }
 const value=dft(ls,opt.adcHz,opt.frequency);return {name:k.name??('C'+j),...value,saturated,adc:ls};});
 const total=Math.hypot(...channels.slice(0,2).map(x=>x.amp)),saturated=channels.slice(0,2).some(c=>c.saturated);
 const detected=active&&!saturated&&total>=opt.threshold;return {frequencyHz:opt.frequency,detected,saturated,strength:total,threshold:opt.threshold,channels,adcHz:opt.adcHz};
}
// Signed field-line angle, not the hidden geometric bearing. Orthogonal phase gives a line, not front/back.
function fieldAngle(reading,axisDeg=0,phaseBiasDeg=0){if(!reading?.detected||reading.channels.length<2)return null;let f=reading.channels[0],r=reading.channels[1],p=-phaseBiasDeg*PI/180,re=r.re*Math.cos(p)-r.im*Math.sin(p),im=r.re*Math.sin(p)+r.im*Math.cos(p),corr=f.re*re+f.im*im,sgn=corr>=0?1:-1,a=Math.atan2(sgn*r.amp,Math.max(.001,f.amp))+axisDeg*PI/180;return clamp(a,-PI/2,PI/2);}
return {DEFAULT,field,receiver,dft,fieldAngle};
});
