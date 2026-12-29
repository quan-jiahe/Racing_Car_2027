"""Vehicle-neutral state machine and differential command generation."""
from __future__ import annotations
import math
from .pid import PID
def clamp(x,a,b):return max(a,min(b,x))
TAU=2*math.pi
class Controller:
 def __init__(self,settings=None):
  self.settings={'laneWidth':.45,'speed':.55,'ringSpeed':.35,'lookahead':.43,'order':1,'allowStraightGap':False,'maxGap':.85,'magAssist':True,'magAxisDeg':0,'magPhaseBias':0,'pidKp':0.,'pidKi':0.,'pidKd':0.,**(settings or {})};self.reset()
 def reset(self):
  self.stage='lane';self.active=None;self.prior=0.;self.cooldown=0.;self.last_m=None;self.stable=0;self.last_type='';self.gap_start=None;self.pid=PID(self.settings.get('pidKp',0),self.settings.get('pidKi',0),self.settings.get('pidKd',0))
 def command(self,q,s,camera,options):
  opts={**self.settings,**options};self.pid.kp=opts.get('pidKp',0.);self.pid.ki=opts.get('pidKi',0.);self.pid.kd=opts.get('pidKd',0.);dt=clamp(s.get('dt',1/30),0,.2);od=(s['leftM']+s['rightM'])/2;ds=0 if self.last_m is None else max(0.,od-self.last_m);self.last_m=od
  p=q['classification'];kind=p['type'];velocity=max(.15,opts['speed']);omega=0.;reason=''
  self.cooldown=max(0.,self.cooldown-ds)
  if kind==self.last_type:self.stable+=1
  else:self.stable=1;self.last_type=kind
  if self.stage=='lane' and self.cooldown==0 and kind in ('ring_left','ring_right','figure8') and self.stable>=2 and p.get('confidence',0)>.48 and .22<p.get('d',9)<.68:
   order=-1 if opts['order']==-1 else 1;dirs=[order,-order] if kind=='figure8' else [1 if kind=='ring_right' else -1]
   self.active={'dirs':dirs,'remaining':p['d'],'r':clamp(p.get('r',.60),.48,.95),'turn':0.,'idx':0,'type':kind};self.stage='ring_approach'
  if self.stage=='ring_approach':
   a=self.active;a['remaining']-=ds
   if kind==a['type'] and p.get('confidence',0)>.48 and p.get('d',9)<.75 and abs(p['d']-a['remaining'])<.12 and a['remaining']>.23:a['remaining']=.86*a['remaining']+.14*p['d']
   if a['remaining']<=.035:self.stage='ring_turn';a['turn']=0.
   velocity=min(velocity,opts['ringSpeed']);reason='Image-based ring approach; relative odometry.'
  if self.stage=='ring_turn':
   a=self.active;side=a['dirs'][a['idx']];a['turn']+=max(0.,side*s.get('gyroRadS',0)*dt);velocity=min(opts['ringSpeed'],velocity);omega=side*velocity/a['r']
   if .65<a['turn']<TAU-.65 and q['target'] and opts['laneWidth']*.65<q['target']['w']<opts['laneWidth']*1.32:omega+=clamp(q['offset']*2.5,-.30,.30)
   if a['turn']>=TAU-.035:
    a['idx']+=1
    if a['idx']>=len(a['dirs']):self.stage='lane';self.active=None;self.cooldown=.65;self.prior=0.;self.pid.reset()
    else:a['turn']=0.
   reason='Ring geometry from image; relative gyro integration, not a map.'
  elif q['target'] and q['observed']:
   self.gap_start=None;t=q['target'];y=t['c']+q['avoidLat'];x=t['x'];self.prior=clamp(q['offset']*.45,-.25,.25)
   if self.stage=='ring_approach' and self.active:y=q['offset']+math.tan(q['heading'])*x;self.prior=q['offset']*.25
   if kind=='cross':y=q['offset']+math.tan(q['heading'])*x
   if kind=='entry':velocity=min(velocity,.35)
   omega=clamp(2*velocity*y/(x*x+y*y)+self.pid.update(y,dt),-5.,5.)
  else:
   if self.gap_start is None:self.gap_start=od
   if opts['allowStraightGap'] and od-self.gap_start<opts['maxGap']:velocity=min(velocity,.25);omega=0.;reason='Configured short straight gap; relative odometry only.'
   else:velocity=omega=0.;reason='No reliable road; await gap navigation.'
  m=s.get('mag') or {}
  if opts.get('magAssist') and self.stage=='lane' and m.get('detected') and (not q['target'] or kind in ('entry','gap')) and len(m.get('channels',[]))>=2:
   f,r=m['channels'][:2];phase=math.radians(-opts.get('magPhaseBias',0));rr=r['re']*math.cos(phase)-r['im']*math.sin(phase);ii=r['re']*math.sin(phase)+r['im']*math.cos(phase);corr=f['re']*rr+f['im']*ii
   angle=math.atan2((1 if corr>=0 else -1)*r['amp'],max(.001,f['amp']))+math.radians(opts.get('magAxisDeg',0))
   velocity=min(opts['speed'],.32);omega=clamp(1.85*angle,-1.3,1.3)
   if q['target'] and q['observed'] and m['strength']>350:
    t=q['target'];va=2*velocity*t['c']/(t['x']**2+t['c']**2);omega=clamp(.36*omega+.64*va,-1.3,1.3)
   reason='150 kHz amplitude/relative phase, assumes approximate forward alignment.'
  b=s.get('track',.155)
  return {'left':velocity+omega*b/2,'right':velocity-omega*b/2,'prediction':kind,'confidence':p.get('confidence',0.),'stage':self.stage,'reason':reason or 'OpenCV boundary and centerline closed loop','offset':q['offset'],'heading':q['heading'],'target':q['target'],'rows':q['rows'],'ipm':q['ipm'],'classification':p}
