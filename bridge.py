#!/usr/bin/env python3
"""Local QJ27 frame/telemetry bridge. No third-party dependencies required.
Run: python bridge.py --open --policy user_python_policy.py
Policy receives only captured pixels, relative sensors, camera calibration, settings.
"""
import argparse, base64, json, math, pathlib, threading, webbrowser, sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit
ROOT=pathlib.Path(__file__).resolve().parent
from algorithm.runtime import load_policy
STATIC={'/':'index.html','/index.html':'index.html','/style.css':'style.css','/scenes.js':'scenes.js','/core.js':'core.js','/vision.js':'vision.js','/magnet.js':'magnet.js','/user_policy.js':'user_policy.js','/app.js':'app.js'}
TYPES={'.html':'text/html; charset=utf-8','.js':'text/javascript; charset=utf-8','.css':'text/css; charset=utf-8'}
MAX_JSON=3_000_000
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
 for k in ('offset','heading'):
  if result.get(k) is not None:
   v=float(result[k])
   if math.isfinite(v):q[k]=v
 # Optional debug values from the plugin, never generated from simulation truth.
 ip=result.get('ipm')
 if isinstance(ip,dict):
  nx,ny=int(ip.get('nx',0)),int(ip.get('ny',0));n=nx*ny
  if 0<n<=10000 and len(ip.get('mask',[]))==n and len(ip.get('valid',[]))==n:
   q['ipm']={k:float(ip[k]) for k in ('x0','dx','y0','dy')};q['ipm'].update({'nx':nx,'ny':ny,'mask':[int(v) for v in ip['mask']],'valid':[int(v) for v in ip['valid']]})
 def row(z):
  if not isinstance(z,dict):return None
  vv={k:float(z[k]) for k in ('x','l','r','c','w') if k in z}
  return vv if all(math.isfinite(v) for v in vv.values()) else None
 if isinstance(result.get('rows'),list):q['rows']=[row(z) for z in result['rows'][:200]]
 if result.get('target') is not None:q['target']=row(result['target'])
 return q
def step(policy,payload):
 f=decode_frame(payload['frame']);s=sanitize_sensors(payload['sensors'])
 c={k:payload['camera'][k] for k in ('w','h','height','forward','pitch','hfov','fps','distortion','gray') if k in payload['camera']}
 options={k:payload.get('options',{}).get(k) for k in ('laneWidth','lookahead','speed','ringSpeed','order','allowStraightGap','maxGap','magAssist','magAxisDeg','magPhaseBias','pidKp','pidKi','pidKd') if k in payload.get('options',{})}
 return safe_result(policy.step(f,s,c,options))
def make_handler(policy,port,factory=None):
 lock=threading.Lock();sessions={'default':policy}
 class Handler(BaseHTTPRequestHandler):
  protocol_version='HTTP/1.1'
  disable_nagle_algorithm=True
  def send_data(self,status,body,ctype='application/json; charset=utf-8'):
   self.send_response(status);self.send_header('Content-Type',ctype);self.send_header('Content-Length',str(len(body)));self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff');self.end_headers();self.wfile.write(body)
  def as_json(self,status,obj):self.send_data(status,json.dumps(obj,ensure_ascii=False,allow_nan=False).encode('utf-8'))
  def do_GET(self):
   url=urlsplit(self.path).path
   if url=='/api/health':return self.as_json(200,{'status':'ok','input':'pixels + relative sensors only','policy':type(policy).__module__+'.'+type(policy).__name__,'calibration':getattr(policy,'config',None)})
   if url not in STATIC:return self.as_json(404,{'error':'not found'})
   path=ROOT/STATIC[url];self.send_data(200,path.read_bytes(),TYPES[path.suffix])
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
     if sid not in sessions:
      if factory is None:raise ValueError('session unavailable')
      if len(sessions)>=32:sessions.pop(next(k for k in sessions if k!='default'))
      sessions[sid]=factory()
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
 p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=8778);p.add_argument('--policy',default=str(ROOT/'user_python_policy.py'));p.add_argument('--config',default=None);p.add_argument('--open',action='store_true');args=p.parse_args()
 cfg=json.loads(pathlib.Path(args.config).read_text(encoding='utf-8')) if args.config else None
 policy=load_policy(args.policy,cfg);server=ThreadingHTTPServer(('127.0.0.1',args.port),make_handler(policy,args.port,lambda:load_policy(args.policy,cfg)))
 url=f'http://127.0.0.1:{args.port}/?mode=python';print('QJ27 local Python bridge: '+url,flush=True)
 if args.open:webbrowser.open(url)
 try:server.serve_forever()
 except KeyboardInterrupt:pass
 finally:server.server_close()
if __name__=='__main__':main()
