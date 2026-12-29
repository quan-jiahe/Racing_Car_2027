"""Single algorithm entry shared by simulation bridge and real-sensor adapters."""
import json
from pathlib import Path
from .vision import Perception
from .controller import Controller
class Policy:
 def __init__(self,config=None):
  if config is None:
   p=Path(__file__).with_name('calibration.json');config=json.loads(p.read_text(encoding='utf-8')) if p.exists() else {}
  self.config=config;self.vision=Perception();self.controller=Controller(config.get('options',{}))
 def reset(self):self.controller.reset()
 def step(self,frame,sensors,camera,options):
  cal={**self.config.get('camera',{}),**camera};opts={**self.config.get('options',{}),**options}
  if frame['w']!=cal.get('w') or frame['h']!=cal.get('h'):raise ValueError('image dimensions differ from camera calibration')
  q=self.vision.analyze(frame,cal,opts,self.controller.prior)
  return self.controller.command(q,sensors,cal,opts)
