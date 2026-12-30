#!/usr/bin/env python3
"""Local QJ27 frame/telemetry bridge. No third-party dependencies required.
Run: python bridge.py --open
Policy receives only captured pixels, relative sensors, camera calibration, settings.
"""
import argparse, base64, importlib.util, json, math, pathlib, threading, webbrowser, sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit
from .policy_runtime import PolicyRuntime
from . import board_sync
SIM=pathlib.Path(__file__).resolve().parent
ROOT=SIM.parent
# Locally installed CPython 3.10 wheels; do not mix with another Python ABI.
if sys.version_info[:2]==(3,10) and (ROOT/'_python_deps').is_dir():sys.path.insert(0,str(ROOT/'_python_deps'))
# Blender's Windows interpreter stores the stable ABI DLL at the Blender root.
# Add only the matching installed runtime directory; never copy/modify Blender.
_DLL_HANDLES=[]
if sys.platform=='win32':
 import os
 for parent in pathlib.Path(sys.executable).resolve().parents:
  if (parent/'python3.dll').is_file():
   _DLL_HANDLES.append(os.add_dll_directory(str(parent)));break
 if (ROOT/'_python_deps'/'cv2').is_dir():_DLL_HANDLES.append(os.add_dll_directory(str(ROOT/'_python_deps'/'cv2')))
STATIC={'/rig.js':'rig.js','/':'index.html','/index.html':'index.html','/style.css':'style.css','/scenes.js':'scenes.js','/core.js':'core.js','/vision.js':'vision.js','/magnet.js':'magnet.js','/user_policy.js':'user_policy.js','/app.js':'app.js'}
TYPES={'.html':'text/html; charset=utf-8','.js':'text/javascript; charset=utf-8','.css':'text/css; charset=utf-8'}
MAX_JSON=3_000_000
def load_policy(path,config=None):
 path=pathlib.Path(path).resolve()
 spec=importlib.util.spec_from_file_location('qj_local_policy',path)
 if spec is None or spec.loader is None: raise ValueError('Policy path invalid')
 m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
 return m.Policy(config=config) if config is not None else m.Policy()
def decode_frame(f):
 w,h=int(f['w']),int(f['h']);fmt=f['format']
 if not (1<=w<=1280 and 1<=h<=960 and fmt in ('RGB888','GRAY8')):raise ValueError('unsupported image')
 data=base64.b64decode(f['pixels'],validate=True)
 if len(data)!=w*h*(3 if fmt=='RGB888' else 1):raise ValueError('wrong pixel length')
 return {'w':w,'h':h,'format':fmt,'pixels':data}
def sanitize_sensors(s):
 keys=('t','dt','gyroRadS','leftM','rightM','leftMps','rightMps','track')
 q={k:float(s.get(k,0)) for k in keys}
 if not all(math.isfinite(v) for v in q.values()):raise ValueError('nonfinite sensor')
 m=s.get('mag')
 if isinstance(m,dict):
  q['mag']={'frequencyHz':float(m.get('frequencyHz',150000)),'detected':bool(m.get('detected',False)),'strength':float(m.get('strength',0)),'threshold':float(m.get('threshold',0)),'adcHz':float(m.get('adcHz',120000)),'channels':[]}
  for c in m.get('channels',[])[:12]:
   q['mag']['channels'].append({'name':str(c.get('name',''))[:12],'amp':float(c.get('amp',0)),'phaseDeg':float(c.get('phaseDeg',0)),'re':float(c.get('re',0)),'im':float(c.get('im',0)),'saturated':bool(c.get('saturated',False)),'adc':[int(k) for k in c.get('adc',[])[:128]]})
 return q
def safe_result(result):
 q={'left':float(result.get('left',0)),'right':float(result.get('right',0)),'prediction':str(result.get('prediction','unknown'))[:64],'confidence':float(result.get('confidence',0)),'stage':str(result.get('stage','python'))[:64],'reason':str(result.get('reason','local Python'))[:500]}
 if not all(math.isfinite(q[k]) for k in ('left','right','confidence')):raise ValueError('nonfinite policy output')
 for k in ('offset','heading','eightSide','eightRadius','eightRemaining','turn'):
  if result.get(k) is not None:
   v=float(result[k])
   if math.isfinite(v):q[k]=v
 # Optional debug values from the plugin, never generated from simulation truth.
 ip=result.get('ipm')
 if isinstance(ip,dict):
  nx,ny=int(ip.get('nx',0)),int(ip.get('ny',0));n=nx*ny
  if 0<n<=10000 and len(ip.get('mask',[]))==n and len(ip.get('valid',[]))==n:
   q['ipm']={k:float(ip[k]) for k in ('x0','dx','y0','dy')};q['ipm'].update({'nx':nx,'ny':ny,'mask':[int(v) for v in ip['mask']],'valid':[int(v) for v in ip['valid']]})
   for key in ('threshold','shadowThreshold'):
    if key in ip:q['ipm'][key]=int(ip[key])
 def row(z):
  if not isinstance(z,dict):return None
  vv={k:float(z[k]) for k in ('x','l','r','c','w') if k in z}
  return vv if all(math.isfinite(v) for v in vv.values()) else None
 if isinstance(result.get('rows'),list):q['rows']=[row(z) for z in result['rows'][:200]]
 if result.get('target') is not None:q['target']=row(result['target'])
 return q
def step(policy,payload):
 f=decode_frame(payload['frame']);s=sanitize_sensors(payload['sensors'])
 c={k:payload['camera'][k] for k in ('w','h','height','forward','pitch','hfov','fps','distortion','gray','fx','fy','cx','cy','k2','p1','p2') if k in payload['camera']}
 options={k:payload.get('options',{}).get(k) for k in ('laneWidth','lookahead','speed','ringSpeed','order','allowStraightGap','maxGap','magAssist','magAxisDeg','magPhaseBias','pidKp','pidKi','pidKd') if k in payload.get('options',{})}
 return safe_result(policy.step(f,s,c,options))
def check_policy(policy,cal):
 # Test a synthetic frame without calling an actuator or sharing a live session.
 c={'w':188,'h':120,'height':.23,'forward':.085,'pitch':35,'hfov':100,'fps':30,'distortion':0,'gray':False,**cal.get('camera',{})}
 w,h=c['w'],c['h']
 if not (type(w) is int and type(h) is int and 1<=w<=1280 and 1<=h<=960 and c['fps']>0 and 0<c['hfov']<180 and c['height']>0):
  raise ValueError('相机标定的分辨率、帧率、视角或高度无效')
 dt=1/c['fps']
 s=sanitize_sensors({'dt':dt,'track':cal.get('vehicle',{}).get('track',.155),'mag':{}})
 frame=dict(w=w,h=h,format='GRAY8' if c['gray'] else 'RGB888',pixels=bytes(w*h*(1 if c['gray'] else 3)))
 if hasattr(policy,'reset'):policy.reset()
 opts={'laneWidth':.45,'speed':.55,'ringSpeed':.35,'lookahead':.43,'order':1,'allowStraightGap':False,
       'maxGap':.85,'magAssist':False,'magAxisDeg':0,'magPhaseBias':0,'pidKp':0,'pidKi':0,'pidKd':0,
       **cal.get('options',{})}
 if not all(isinstance(opts[k],(float,int)) and math.isfinite(opts[k]) for k in ('laneWidth','speed','ringSpeed','lookahead','order','maxGap','magAxisDeg','magPhaseBias','pidKp','pidKi','pidKd')):
  raise ValueError('控制参数需要有限数值')
 out=policy.step(frame,s,c,opts)
 if not isinstance(out,dict) or 'left' not in out or 'right' not in out:raise ValueError('Policy.step 需要返回 left 和 right')
 json.dumps(safe_result(out),allow_nan=False)

def make_handler(policy,port,factory=None,runtime=None):
 lock=threading.Lock();sessions={'default':policy}
 class Handler(BaseHTTPRequestHandler):
  protocol_version='HTTP/1.1'
  disable_nagle_algorithm=True
  def send_data(self,status,body,ctype='application/json; charset=utf-8'):
   self.send_response(status);self.send_header('Content-Type',ctype);self.send_header('Content-Length',str(len(body)));self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff');self.end_headers();self.wfile.write(body)
  def as_json(self,status,obj):self.send_data(status,json.dumps(obj,ensure_ascii=False,allow_nan=False).encode('utf-8'))
  def do_GET(self):
   url=urlsplit(self.path).path
   if url=='/api/health':
    if runtime:return self.as_json(200,runtime.info)
    return self.as_json(200,{'status':'ok','input':'pixels + relative sensors only','policy':type(policy).__module__+'.'+type(policy).__name__,'calibration':getattr(policy,'config',None)})
   if url not in STATIC:return self.as_json(404,{'error':'not found'})
   path=SIM/STATIC[url];self.send_data(200,path.read_bytes(),TYPES[path.suffix])
  def do_POST(self):
   if self.headers.get('Origin') not in (None,f'http://127.0.0.1:{port}',f'http://localhost:{port}'):return self.as_json(403,{'error':'localhost origin only'})
   url=urlsplit(self.path).path
   try:
    n=int(self.headers.get('Content-Length','0'))
    if not 0<n<=MAX_JSON:raise ValueError('payload too large')
    payload=json.loads(self.rfile.read(n))
    with lock:
     sid=str(payload.get('sessionId','default'))[:64]
     if not sid or not all(c.isalnum() or c in '-_' for c in sid):raise ValueError('invalid sessionId')
     if url in ('/api/reload','/api/board'):
      if self.headers.get('Host') not in (f'127.0.0.1:{port}',f'localhost:{port}') or self.headers.get_content_type()!='application/json':
       return self.as_json(403,{'error':'localhost JSON only'})
      if not runtime:raise ValueError('本地工程未连接')
      if url=='/api/board':
       active=board_sync.save(runtime,payload['parameters'],check_policy)
      else:
       if set(payload)-{'sessionId'}:raise ValueError('只能更新启动时指定的本地算法')
       active=runtime.reload(check_policy)
      # Leave concurrent batch trajectories bound to their original controllers.
      if sid not in sessions and len(sessions)>=32:sessions.pop(next(k for k in sessions if k!='default'))
      sessions[sid]=active
      if sid!='default':sessions['default']=None
      return self.as_json(200,runtime.info)
     if runtime and not runtime.factory:raise ValueError(runtime.info['error'])
     if sessions.get(sid) is None:
      create=runtime.factory if runtime else factory
      if create is None:raise ValueError('session unavailable')
      if sid not in sessions and len(sessions)>=32:sessions.pop(next(k for k in sessions if k!='default'))
      sessions[sid]=create()
     active=sessions[sid]
     if url=='/api/reset':
      if hasattr(active,'reset'):active.reset()
      return self.as_json(200,{'ok':True})
     if url=='/api/step':return self.as_json(200,step(active,payload))
    return self.as_json(404,{'error':'not found'})
   except Exception as e:return self.as_json(400,{'error':str(e)[:350]})
  def log_message(self,fmt,*args):
   if not self.path.startswith('/api/step'):super().log_message(fmt,*args)
 return Handler
def main():
 p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=8778);p.add_argument('--policy',default=str(SIM/'entry.py'));p.add_argument('--config',default=None);p.add_argument('--open',action='store_true');args=p.parse_args()
 runtime=PolicyRuntime(args.policy,args.config)
 try:policy=runtime.reload()
 except ValueError as e:
  policy=None
  runtime.info=dict(status='error',version=0,entry=runtime.entry.name,directory=str(runtime.entry.parent),error=str(e))
  print('Policy load failed:',e,flush=True)
 server=ThreadingHTTPServer(('127.0.0.1',args.port),make_handler(policy,args.port,runtime=runtime))
 url=f'http://127.0.0.1:{args.port}/?mode=python';print('QJ27 local Python bridge: '+url,flush=True)
 if args.open:webbrowser.open(url)
 try:server.serve_forever()
 except KeyboardInterrupt:pass
 finally:server.server_close()
if __name__=='__main__':main()
