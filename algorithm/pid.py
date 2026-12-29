"""Reusable PID with integral clamp, output limit, and reset."""
class PID:
 def __init__(self,kp=0.,ki=0.,kd=0.,limit=.5,integral_limit=.3):self.kp=kp;self.ki=ki;self.kd=kd;self.limit=abs(limit);self.imax=abs(integral_limit);self.reset()
 def reset(self):self.i=0.;self.last=None
 def update(self,e,dt):
  if dt<=0:return 0.
  self.i=max(-self.imax,min(self.imax,self.i+e*dt));d=0. if self.last is None else (e-self.last)/dt;self.last=e
  return max(-self.limit,min(self.limit,self.kp*e+self.ki*self.i+self.kd*d))
