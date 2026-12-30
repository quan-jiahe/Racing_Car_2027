/* 八字专项评估。场景坐标仅用于测试结束和误差统计，不传给控制器。 */
'use strict';
const C=require('./core');
function local(r,p){
 const x=p.x-r.x,y=p.y-r.y,c=Math.cos(r.a),s=Math.sin(r.a);
 return {u:x*c+y*s,v:y*c-x*s,heading:C.norm(p.a-r.a)};
}
function exited(r,p){
 const {u,v,heading}=local(r,p);
 return u>.75&&Math.abs(v)<.21&&Math.abs(heading)<.48;
}
function evaluate(scene,rows,events,report){
 const rings=scene.rings.filter(r=>r.group==='F8'),first=rings[0];
 const expected=rings.map(r=>r.id);
 const actual=events.filter(e=>e.type==='ring_complete'&&expected.includes(e.id)).map(e=>e.id);
 const missed=events.some(e=>e.type==='ring_missed'&&e.id==='F8');
 const turns=rows.filter(row=>row.stage==='ring_turn'&&row.eightSide);
 const change=turns.find(row=>row.eightSide===-first.side);
 const marker=row=>{
  if(!row)return null;
  const {u,v,heading}=local(first,row.pose);
  return {timeSec:row.t,forwardCm:100*u,lateralCm:100*v,headingDeg:heading*180/Math.PI,
          radiusCm:100*row.eightRadius};
 };
 const issues=[];
 if(actual.join()!==expected.join())issues.push('order_or_count');
 if(missed)issues.push('ring_missed');
 if(turns[0]?.eightSide!==first.side||!change)issues.push('switch_missing');
 if(report.offRoadSec>0)issues.push('offroad');
 if(report.staleStops>0)issues.push('stale_stop');
 if(report.stop!==(scene.id==='eight'?'end':'eight_exit'))issues.push(report.stop);
 if(!exited(first,report.pose)||rows.at(-1).stage!=='lane')issues.push('exit_missing');
 return {scenario:report.scenario,success:issues.length===0,issues,expected,actual,missed,
         offRoadSec:report.offRoadSec,stop:report.stop,entry:marker(turns[0]),change:marker(change),
         diagnostics:events.filter(e=>e.type==='ring_aborted'&&expected.includes(e.id))};
}
module.exports={exited,evaluate};
