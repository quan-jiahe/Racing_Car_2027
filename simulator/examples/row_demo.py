"""Editable educational Python policy; baseline stripe/road following only.
Optional OpenCV: pip install numpy opencv-python
Your existing algorithm should replace Policy.step(). No scene/pose/labels are provided.
"""
import math
try:
 import numpy as np
 import cv2
except ImportError:
 np=None;cv2=None
def to_cv(frame):
 if np is None:raise ImportError('Install numpy and opencv-python for this helper')
 a=np.frombuffer(frame['pixels'],dtype=np.uint8)
 if frame['format']=='GRAY8':return a.reshape(frame['h'],frame['w'])
 rgb=a.reshape(frame['h'],frame['w'],3)
 return cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
class Policy:
 def __init__(self):self.reset()
 def reset(self):self.last=0.
 def step(self,frame,sensors,camera,options):
  w,h=frame['w'],frame['h'];data=frame['pixels'];rgb=frame['format']=='RGB888';sums=[]
  for row in (int(.58*h),int(.68*h),int(.78*h),int(.87*h)):
   pos=[]
   for x in range(w):
    if rgb:
     i=3*(row*w+x);r,g,b=data[i:i+3]
     white=(r+g+b)/3>102 and b<(r+g)/2+15 and r<g+25
    else:white=data[row*w+x]>115
    if white:pos.append(x)
   if len(pos)>max(3,w*.10):sums.append(sum(pos)/len(pos))
  if not sums:return {'left':0.,'right':0.,'prediction':'unknown','confidence':0.,'stage':'python','reason':'No visible lane; example stops'}
  err=(sum(sums)/len(sums)-(w-1)/2)/max(1,w/2);self.last=.45*self.last+.55*err
  v=min(float(options.get('speed',.45)),.55);b=float(sensors.get('track',.155));om=max(-2.5,min(2.5,2.5*self.last))
  return {'left':v+om*b/2,'right':v-om*b/2,'prediction':'normal','confidence':len(sums)/4,'stage':'python','reason':'Editable Python row-centroid example, not a ring controller'}
