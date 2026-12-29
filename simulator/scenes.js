/* QJ-27 scenario geometry; metres, radians, x right/y down, yaw clockwise. */
(function(root,factory){const m=factory();if(typeof module==='object'&&module.exports)module.exports=m;else root.QJScenes=m;})(globalThis,()=>{
'use strict';
const PI=Math.PI,TAU=2*PI,STEP=.012;
const deg=a=>a*PI/180, norm=a=>Math.atan2(Math.sin(a),Math.cos(a));
const pose=(x,y,a)=>({x,y,a});
class Builder{
 constructor(x,y,a){this.p=pose(x,y,a);this.roads=[];this.features=[];this.events=[];this.route=[{...this.p}];this.part=[{...this.p}];this.rings=[];this.crosses=[];this.bricks=[];this.cones=[];this.ramps=[];this.zebras=[];this.length=0;}
 push(p,road=true){this.length+=Math.hypot(p.x-this.p.x,p.y-this.p.y);this.p=p;this.route.push({...p});if(road)this.part.push({...p});}
 line(d){let p={...this.p},n=Math.max(1,Math.ceil(d/STEP));for(let i=1;i<=n;i++)this.push(pose(p.x+Math.cos(p.a)*d*i/n,p.y+Math.sin(p.a)*d*i/n,p.a));return this;}
 turn(angle,r){let p={...this.p},d=deg(angle),s=Math.sign(d),n=Math.max(1,Math.ceil(Math.abs(d)*r/STEP));for(let i=1;i<=n;i++){const a=p.a+d*i/n;this.push(pose(p.x+r*(Math.sin(a)-Math.sin(p.a))/s,p.y+r*(Math.cos(p.a)-Math.cos(a))/s,a));}return this;}
 point(x,y,a){this.p=pose(x,y,a);this.route.push({...this.p});this.part=[{...this.p}];return this;}
 finishRoad(){if(this.part.length>1)this.roads.push({points:this.part,kind:'lane'});this.part=[{...this.p}];return this;}
 ring(side,r=0.6,id='R1',group=id){const p={...this.p},cx=p.x-side*r*Math.sin(p.a),cy=p.y+side*r*Math.cos(p.a);const points=[{...p}],n=Math.ceil(TAU*r/STEP);
 for(let i=1;i<=n;i++){const a=p.a+side*TAU*i/n;const q=pose(p.x+r*(Math.sin(a)-Math.sin(p.a))/side,p.y+r*(Math.cos(p.a)-Math.cos(a))/side,a);
  points.push(q);this.length+=Math.hypot(q.x-this.p.x,q.y-this.p.y);this.p=q;this.route.push({...q});}
 this.p={...p};this.route[this.route.length-1]={...p};this.roads.push({points,kind:'ring',id});
 this.rings.push({id,group,side,r,cx,cy,x:p.x,y:p.y,a:p.a});return this;}
 ring8(r=.6,order=1,id='F8'){const p={...this.p};this.features.push({type:'figure8',x:p.x,y:p.y,a:p.a,r,id});this.ring(order,r,id+(order===1?'R':'L'),id);this.ring(-order,r,id+(order===1?'L':'R'),id);return this;}
 ringSingle(side,r=.6,id='R1'){const p={...this.p};this.features.push({type:side===1?'ring_right':'ring_left',x:p.x,y:p.y,a:p.a,r,id});this.ring(side,r,id);return this;}
 zebra(x,y,a,id='Z'){this.zebras.push({x,y,a,id});this.features.push({type:'zebra',x,y,a,id});return this;}
 cross(x,y,angles,id='X'){this.crosses.push({x,y,angles,id});angles.forEach(a=>this.features.push({type:'cross',x,y,a,id}));return this;}
 brick(x,y,a=0,id='B'){this.bricks.push({x,y,a,l:.24,w:.115,h:.053,id});return this;}
 cone(x,y,id='C'){this.cones.push({x,y,r:.055,h:.175,id});return this;}
 ramp(x,y,a=0,l=.80,w=.45,h=.055,id='P'){this.ramps.push({x,y,a,l,w,h,id});return this;}
 export(id,title,w,h,opt={}){this.finishRoad();return {id,title,w,h,roadWidth:.45,roads:this.roads,route:this.route,rings:this.rings,crosses:this.crosses,bricks:this.bricks,cones:this.cones,ramps:this.ramps,zebras:this.zebras,gates:[],features:this.features,start:{...this.route[0]},...opt};}
}
// Add robot-trajectory path over blue gap without adding road to the material.
function appendTravel(ar,b){for(const p of b.route.slice(1))ar.push({...p});}
function makeFull(cfg={}){
 const R=cfg.ringRadius??.60, order=cfg.order===-1?-1:1;
 let b=new Builder(6.45,3.65,PI);
 b.line(1.9).turn(90,.55).line(1.10).ring8(R,order,'F8').line(1.05).turn(-90,.55)
 .line(2.25).turn(-90,.60).line(1.4).ringSingle(-1,R,'L1').line(1.65).turn(-90,.60)
 .line(4.15).turn(-90,.50).line(2.85);
 b.zebra(6.17,3.65,PI,'Z1').cross(5.85,3.65,[PI,-PI/2],'X1');
 // Standard bricks, centre offset 17cm (nearest face ~11cm), gaps 20cm.
 b.brick(2.05,4.48,0,'B1').brick(2.49,4.82,0,'B2').brick(2.93,4.48,0,'B3').brick(3.37,4.82,0,'B4');
 b.ramp(2.32,.40,PI,.80,.45,.055,'P1');
 b.cone(.27,1.0,'C1').cone(.542,4.708,'C2').cone(5.937,4.737,'C3');
 b.features.push({type:'ramp',x:2.72,y:.40,a:PI,id:'P1'},{type:'obstacle',x:2.05,y:4.65,a:0,id:'B1'});
 const s=b.export('full','全赛道 · 双圈挑战',7,5,{ruleScale:'预赛约7×5m；本图独立合成、非官方赛图',entry:pose(6.45,3.65,PI),exit:pose(5.85,1.30,-PI/2),garage:pose(6.88,3.65,PI),laps:2,notes:'八字+左环、十字两次、红砖、坡道、蓝锥、车库与两断口'});
 // Give replay a geometric legal route, independent of visual policy. First/second lap take identical loop choices.
 let a=new Builder(6.88,3.65,PI);a.line(.43);
 let ret=new Builder(s.exit.x,s.exit.y,s.exit.a);
 ret.line(.45).turn(90,.35).line(.35).turn(90,.30).line(2.55).turn(90,.30).line(.10);
 let route=[...a.route];appendTravel(route,{route:s.route});
 appendTravel(route,ret);
 appendTravel(route,{route:s.route});
 // Third zebra crossing follows final exit and re-entry; stop after zebra, not another round.
 appendTravel(route,ret);
 let finish=new Builder(s.entry.x,s.entry.y,s.entry.a);finish.line(.28+.17);appendTravel(route,finish);
 s.route=route;s.gates=[{id:'M1',x:s.entry.x,y:s.entry.y,a:s.entry.a,width:.36,height:.36,enabled:true}];s.start={...s.garage};s.returnPath=ret.route;s.trackRoute=b.route;s.features.push({type:'gap',x:s.exit.x,y:s.exit.y,a:s.exit.a,id:'D2'},{type:'entry',x:s.entry.x,y:s.entry.y,a:s.entry.a,id:'D1'});return s;
}
function straight(){let b=new Builder(.55,1.45,0);b.line(3.2);b.zebra(3.28,1.45,0,'Z');return b.export('straight','直道 · 起始标定',4.3,2.9,{notes:'负样本；斑马线在末端。',laps:0});}
function sCurve(){let b=new Builder(.45,1.4,0);b.line(.6).turn(-60,.65).turn(120,.65).turn(-60,.65).line(1.3);return b.export('curve','S 弯 · 连续曲率',5.0,3.0,{notes:'无环、无十字；最小R0.65m。',laps:0});}
function circle(side,cfg={}){let b=new Builder(.45,1.75,0);b.line(1.45).ringSingle(side,cfg.ringRadius??.6,side===1?'R1':'L1').line(1.55);return b.export(side===1?'right':'left',side===1?'单环 · 右侧':'单环 · 左侧',4.1,3.5,{laps:0,notes:'切线接圆环；需完整绕行。'});}
function eight(cfg={}){let b=new Builder(.45,1.8,0);b.line(1.55).ring8(cfg.ringRadius??.60,cfg.order===-1?-1:1,'F8').line(1.65);return b.export('eight','八字 · 先后任选',4.25,3.6,{laps:0,notes:'同位置双侧切线圆环；不是普通十字八字。'});}
function cross(){let b=new Builder(.5,1.5,0);b.line(3.0);b.cross(2,1.5,[0,PI/2],'X1');let s=b.export('cross','十字 · 禁止转弯',4.0,3.0,{laps:0,notes:'垂直相交；视觉混淆负样本。'});s.roads.push({points:[pose(2,.35,PI/2),pose(2,2.65,PI/2)],kind:'lane'});return s;}
function gap(){let b=new Builder(.55,1.45,0);b.line(1.3);let end={...b.p};b.finishRoad();b.features.push({type:'gap',x:end.x,y:end.y,a:0,id:'D2'});let route=b.route.slice();let travel=new Builder(end.x,end.y,0);travel.line(.75);appendTravel(route,travel);let c=new Builder(travel.p.x,travel.p.y,0);c.line(1.2);c.finishRoad();b.roads.push(...c.roads);appendTravel(route,c);b.route=route;return b.export('gap','断口 · 丢线 / 再入',4.3,2.9,{laps:0,notes:'断口外路径不铺PVC；本样例非赛事规定固定断口距离。',entry:{...c.route[0]},exit:end,gates:[{id:'M1',x:c.route[0].x,y:c.route[0].y,a:0,width:.36,height:.36,enabled:true}]});}
function obstacle(){let b=new Builder(.45,1.55,0);b.line(3.3);for(let i=0;i<5;i++)b.brick(1.05+i*.44,1.55+(i%2===0?.17:-.17),0,'B'+(i+1));b.features.push({type:'obstacle',x:1.05,y:1.55,a:0,id:'B1'});return b.export('obstacle','红砖 · 交替避障',4.3,3.1,{laps:0,notes:'标准红砖24×11.5×5.3cm，中心偏置17cm，相邻空隙20cm。'});}
function ramp(){let b=new Builder(.45,1.45,0);b.line(3.1);b.ramp(2.0,1.45,0,.8,.45,.055,'P');b.features.push({type:'ramp',x:1.6,y:1.45,a:0,id:'P'});return b.export('ramp','坡道 · 相机俯仰变化',4.2,2.9,{laps:0,notes:'直道圆滑梯形坡，仿真高度5.5cm可修改。'});}
function magnetic(cfg={}){let b=new Builder(2.70,1.55,0);b.line(1.40);let p=pose(.70,1.55+(cfg.magStartOffset??-.25),0),s=b.export('magnetic','电磁门 · 偏置入场',4.60,3.10,{entry:pose(2.70,1.55,0),exit:pose(4.10,1.55,0),gates:[{id:'M1',x:2.70,y:1.55,a:0,width:.36,height:.36,enabled:true}],notes:'中门360×360mm；相对电磁量测与视觉引导，非真实门场标定。',laps:0});let travel=[];let x1=2.70;for(let i=0;i<=180;i++){let t=i/180,x=p.x+(x1-p.x)*t,y=p.y+(1.55-p.y)*(3*t*t-2*t*t*t),dy=(1.55-p.y)*6*t*(1-t);travel.push(pose(x,y,Math.atan2(dy,x1-p.x)));}s.route=[...travel,...s.route.slice(1)];s.start=p;return s;}
function makeComplex(cfg={}){
 const R=cfg.ringRadius??.60,ord=cfg.order===-1?-1:1;
 let b=new Builder(9.63,4.25,PI);
 b.line(4.28).turn(90,.65).line(1.50).ring8(R,ord,'F8').line(1.07).turn(-90,.60)
 .line(2.85).turn(-90,.65).line(1.20).ringSingle(-1,R,'L1').line(1.00)
 .turn(-60,.60).turn(120,.60).turn(-60,.60).line(.80).turn(-90,.60)
 .line(1.55).ringSingle(-1,R,'L2').line(4.35).turn(-90,.50)
 .line(.86).ringSingle(1,.50,'R3');b.line(b.p.y-3.20).turn(90,.55).line(.40).turn(90,.55).line(1.70);
 // Known endpoint values computed from the analytic primitives; preserve continuity.
 const e={...b.p},bottom=6.76; // generated y is 6.608..., visual layout within centimetres
 b.cross(7.60,4.25,[PI,-PI/2],'X1').cross(9.10,4.25,[PI,PI/2],'X2').zebra(8.40,4.25,PI,'Z1');
 b.brick(4.10,bottom-.17,0,'B1').brick(4.54,bottom+.17,0,'B2').brick(4.98,bottom-.17,0,'B3').brick(5.42,bottom+.17,0,'B4').brick(5.86,bottom-.17,0,'B5');
 b.ramp(2.55,.43,PI,.90,.45,.065,'P1');b.cone(.27,1.08,'C1').cone(.542,6.816,'C2').cone(7.687,6.845,'C3');
 b.features.push({type:'ramp',x:3.00,y:.43,a:PI,id:'P1'},{type:'obstacle',x:4.10,y:bottom,a:0,id:'B1'});
 const s=b.export('complex','复杂组合 · 决赛尺度',10.3,7.20,{ruleScale:'合成挑战约10.3×7.2m，非公布赛场 · 3单环+八字、2十字、S弯和交替红砖',entry:pose(9.63,4.25,PI),exit:e,garage:pose(10.05,4.25,PI),laps:2,notes:'宽45cm，R0.55m–0.65m；可改几何用于压力样例。'});
 let a=new Builder(s.garage.x,s.garage.y,s.garage.a);a.line(.42);
 let ret=new Builder(e.x,e.y,e.a);ret.line(.42).turn(-90,.30).line(.25).turn(-90,.30);
 const dy=ret.p.y-4.55;if(dy<=0)throw Error('complex return geometry');ret.line(dy).turn(-90,.30);
 const dx=ret.p.x-s.entry.x;if(dx>0)ret.line(dx);
 const route=[...a.route];appendTravel(route,{route:s.route});appendTravel(route,ret);appendTravel(route,{route:s.route});appendTravel(route,ret);
 const end=new Builder(s.entry.x,s.entry.y,s.entry.a);end.line(1.41);appendTravel(route,end);
 s.route=route;s.start={...s.garage};s.returnPath=ret.route;s.gates=[{id:'M1',x:s.entry.x,y:s.entry.y,a:s.entry.a,width:.36,height:.36,enabled:true}];
 s.features.push({type:'gap',x:e.x,y:e.y,a:e.a,id:'D2'},{type:'entry',x:s.entry.x,y:s.entry.y,a:s.entry.a,id:'D1'});return s;
}
// Return to a visible entrance from outside the nominal magnetic range.
function distant(cfg={}){
 const b=new Builder(4.65,2.10,0);
 b.line(.82).ringSingle(-1,.55,'D1L').line(1.45);
 const s=b.export('distant','远距入门 · 干扰白路与左环',7.6,4.2,{
  entry:pose(4.65,2.10,0),exit:{...b.p},laps:0,
  notes:'距门 4 m，蓝布中间有孤立白路。几何参考绕行，算法需自主判断。'});
 s.gates=[{id:'M1',...s.entry,width:.36,height:.36,enabled:true}];
 s.roads.push({kind:'lane',points:[pose(2.4,1.65,PI/2),pose(2.4,2.55,PI/2)]});
 const a=new Builder(.65,2.10,0);a.line(.3).turn(90,.45).turn(-90,.45).line(1.6).turn(-90,.45).turn(90,.45).line(.3);
 s.start=a.route[0];s.route=[...a.route,...s.route.slice(1)];
 return s;
}
const factories={distant,full:makeFull,complex:makeComplex,straight,curve:sCurve,left:c=>circle(-1,c),right:c=>circle(1,c),eight,cross,gap,obstacle,ramp,magnetic};
function make(id,cfg={}){if(!factories[id])throw Error('Unknown scene '+id);let s=factories[id](cfg);if(cfg.roadWidth!=null)s.roadWidth=cfg.roadWidth;if(cfg.bricks===false)s.bricks=[];if(cfg.cones===false)s.cones=[];if(cfg.ramps===false)s.ramps=[];return s;}
function names(){return Object.keys(factories).map(key=>({key,title:make(key).title}));}
return {make,names,Builder,pose,norm,deg,TAU};
});
