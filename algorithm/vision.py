"""Shared OpenCV perception. No simulator imports, position, track ID, or labels."""
from __future__ import annotations
import math
import numpy as np
import cv2

X0,DX,NX,Y0,DY,NY=.15,.035,39,-1.02,.034,61
X,Y=np.meshgrid(X0+np.arange(NX)*DX,Y0+np.arange(NY)*DY,indexing='ij')
FAMILY=('ring_left','ring_right','figure8','cross')
DIST=np.arange(.18,1.701,.08); RAD=np.array([.50,.55,.60,.65,.72,.86])
D,R=np.meshgrid(DIST,RAD,indexing='ij'); D,R=D.ravel(),R.ravel()

def unpack(frame):
 a=np.frombuffer(frame['pixels'],np.uint8)
 h,w=frame['h'],frame['w']
 if frame['format']=='GRAY8':
  gray=a.reshape(h,w); rgb=cv2.cvtColor(gray,cv2.COLOR_GRAY2RGB)
 else:
  rgb=a.reshape(h,w,3); gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
 return rgb,gray

class Perception:
 def __init__(self):self.key=None;self.maps=None
 def project_maps(self,c):
  key=tuple(c.get(k,0) for k in ('w','h','height','forward','pitch','hfov','distortion'))
  if key==self.key:return self.maps
  f=c['w']/(2*math.tan(math.radians(c['hfov'])/2));p=math.radians(c['pitch']);cp,sp=math.cos(p),math.sin(p)
  xx=X-c['forward'];z=xx*cp+c['height']*sp;safe=np.maximum(z,1e-6);u=Y/safe;v=(-xx*sp+c['height']*cp)/safe
  k=1+c.get('distortion',0)*(u*u+v*v)
  mx=np.rint((c['w']-1)/2+f*u*k).astype('float32')
  my=np.rint((c['h']-1)/2+f*v*k).astype('float32')
  valid=(z>1e-4)&(mx>=0)&(mx<c['w'])&(my>=0)&(my<c['h'])
  self.key=key;self.maps=mx,my,valid;return self.maps
 def ipm(self,frame,camera):
  rgb,gray=unpack(frame);mx,my,valid=self.project_maps(camera)
  rr=cv2.remap(rgb,mx,my,cv2.INTER_NEAREST,borderMode=cv2.BORDER_CONSTANT)
  lum=cv2.remap(gray,mx,my,cv2.INTER_NEAREST,borderMode=cv2.BORDER_CONSTANT)
  p90=float(np.percentile(gray[::2,::2],90));is_gray=frame['format']=='GRAY8'
  thr=max(91,p90*.59) if is_gray else max(57,p90*.46)
  mask=(lum>=thr).astype(np.uint8);rv,gv,bv=rr.astype(np.int16).transpose(2,0,1)
  if not is_gray:
   mask[bv>(rv+gv)/2+13]=0
   mask[(rv>gv+27)&(rv>bv+22)]=2
  mask[~valid]=0
  return mask,valid,rr,thr
 @staticmethod
 def runs(mask,valid,j):
  ret=[];first=last=-1;gap=0
  def push():
   nonlocal first,last,gap
   if first>=0:
    l=Y0+(first-.5)*DY;r=Y0+(last+.5)*DY
    if r-l>.055:ret.append({'l':l,'r':r,'center':(l+r)/2,'w':r-l,'clipL':first==0 or not valid[j,first-1],'clipR':last==NY-1 or not valid[j,last+1]})
   first=last=-1;gap=0
  for i in range(NY):
   if valid[j,i] and mask[j,i]==1:
    if first<0:first=i
    last=i;gap=0
   elif first>=0:
    gap+=1
    if not valid[j,i] or mask[j,i]==2 or gap>1:push()
  push();return ret
 @staticmethod
 def lane_fit(mask,valid,width,prior):
  rows=[];last=float(np.clip(prior,-.4,.4));near=[]
  for j in range(NX):
   x=X0+j*DX;best=None;bestcost=1e9
   for r in Perception.runs(mask,valid,j):
    center=r['center']
    if r['clipL'] and not r['clipR']:center=r['r']-width/2
    if r['clipR'] and not r['clipL']:center=r['l']+width/2
    if r['w']>width*1.12 and not r['clipL'] and not r['clipR']:center=float(np.clip(last,r['l']+width/2,r['r']-width/2))
    if r['clipL'] and r['clipR']:center=float(np.clip(last,r['l'],r['r']))
    cost=abs(center-last)+.2*abs(min(r['w'],width*2)-width)
    if cost<bestcost:bestcost=cost;best={**r,'c':center}
   if best is None or bestcost>width*.95:rows.append(None);continue
   last=last*.18+best['c']*.82;row={**best,'c':last,'x':x};rows.append(row)
   if x<=.48 and width*.76<best['w']<width*1.14 and not best['clipL'] and not best['clipR']:near.append((x,last))
  offset=prior;angle=0.
  if len(near)>=3:
   xx,yy=np.array(near).T;n=len(near);slope=float(np.clip((n*(xx*yy).sum()-xx.sum()*yy.sum())/max(1e-5,n*(xx*xx).sum()-xx.sum()**2),-.9,.9))
   offset=float(np.clip((yy.sum()-slope*xx.sum())/n,-.55,.55));angle=math.atan(slope)
  else:
   q=next((z for z in rows if z),None)
   if q:offset=float(np.clip(q['c'],-.45,.45))
  return rows,offset,angle
 @staticmethod
 def classify(mask,valid,offset,heading,width):
  x=X[::2,::2];y=Y[::2,::2]-offset;ch,sh=math.cos(heading),math.sin(heading)
  f=x*ch+y*sh;l=-x*sh+y*ch;sel=valid[::2,::2]&(mask[::2,::2]!=2)&(f>=.14)&(f<=1.35)&(np.abs(l)<=1.05)
  f,l,has=f[sel],l[sel],mask[::2,::2][sel]==1
  if len(f)<55:return {'type':'unknown','confidence':0.,'error':1.,'d':0.,'r':.6}
  wt=np.where(f<.82,1.,.75);ws=wt.sum();half=width/2;base=np.abs(l)<half
  def err(z):return ((z!=has)*wt).sum(axis=-1)/ws
  normal=float(err(base));best=[{'type':'normal','side':0,'d':0.,'r':.6,'error':normal}]
  def add(kind,errors,ds,rs,side,penalty):
   i=int(np.argmin(errors));r=float(rs[i]) if np.ndim(rs) else float(rs)
   best.append({'type':kind,'side':side,'d':float(ds[i]),'r':r,'error':float(errors[i])+penalty})
  zf=f[None,:]-DIST[:,None]
  add('cross',err(base| (np.abs(zf)<half)),DIST,.6,0,.010)
  add('gap',err(base & (zf<0)),DIST,.6,0,.006)
  zf=f[None,:]-D[:,None];lo=np.maximum(0,R-half)[:,None]**2;hi=(R+half)[:,None]**2
  radial={}
  for side in (-1,1):
   rr=zf*zf+(l[None,:]-side*R[:,None])**2
   radial[side]=(rr>=lo)&(rr<=hi)
   add('ring_left' if side==-1 else 'ring_right',err(base|radial[side]),D,R,side,.012)
   arc=(base&(zf<0))|(radial[side]&(zf>=-.01))
   add('curve',err(arc),D,R,side,.010)
  add('figure8',err(base|radial[-1]|radial[1]),D,R,1,.018)
  by={}
  for b in best:
   if b['type'] not in by or by[b['type']]['error']>b['error']:by[b['type']]=b
  ranked=sorted(by.values(),key=lambda x:x['error']);b=ranked[0];improve=normal-b['error'];margin=ranked[1]['error']-b['error']
  confidence=float(np.clip((1-b['error']*2.8)*(.38+np.clip(improve*5,0,.62))*(.75+np.clip(margin*3,0,.25)),0,1))
  if b['type']!='normal' and (improve<.045 or b['error']>.31 or margin<.008):return {**b,'type':'normal','confidence':float(np.clip(.42-b['error'],.05,.55)),'candidate':b['type']}
  return {**b,'confidence':confidence,'improvement':improve,'margin':margin}
 def analyze(self,frame,camera,opts,prior=0.):
  width=opts.get('laneWidth',.45);mask,valid,rgb,thr=self.ipm(frame,camera);rows,offset,heading=self.lane_fit(mask,valid,width,prior);cls=self.classify(mask,valid,offset,heading,width)
  band=valid&(np.abs(Y-offset)<width*.74);red=band&(mask==2);near_red=int((red&(X<.65)).sum());obs=int(red.sum());near_road=int((band&(mask==1)&(X<.52)).sum());far_road=int((band&(mask==1)&(X>=.52)).sum());avoid=0.
  mid=valid&(np.abs(Y-offset)<width*.42);dark=mid&(mask==0)&(rgb.max(axis=2)<70);need=mid.sum(axis=1);count=dark.sum(axis=1);stripe=int(((need>4)&(count>=2)&(count/np.maximum(1,need)>.22)&(count/np.maximum(1,need)<.8)).sum())
  if obs>5 and near_red>1:
   cls={**cls,'type':'obstacle','confidence':float(np.clip(obs/55,.45,.95))};q=Y[(mask==2)&(X<.75)]
   if q.size:avoid=-.105 if float(q.mean())>offset else .105
  elif stripe>=2 and cls['type']=='normal':cls={**cls,'type':'zebra','confidence':.6}
  if near_road<4 and far_road>25:cls={**cls,'type':'entry','confidence':.65}
  elif near_road<3 and far_road<5:cls={**cls,'type':'gap','confidence':.75}
  candidate=[r for r in rows if r and .20<r['x']<.92];target=min(candidate,key=lambda r:abs(r['x']-opts.get('lookahead',.43))) if candidate else None
  ipm={'x0':X0,'dx':DX,'nx':NX,'y0':Y0,'dy':DY,'ny':NY,'mask':mask.ravel().tolist(),'valid':valid.astype(np.uint8).ravel().tolist(),'threshold':thr}
  return {'classification':cls,'rows':rows,'target':target,'offset':offset,'heading':heading,'ipm':ipm,'observed':near_road+far_road>12,'avoidLat':avoid}
