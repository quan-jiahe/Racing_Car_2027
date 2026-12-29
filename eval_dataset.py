"""Run a local Python policy against previously recorded QJ27 raw PGM/PPM frames.
Usage: python eval_dataset.py QJ27-frames.zip --policy user_python_policy.py
Truth is read by this evaluator after the policy has returned, never passed into it.
"""
import argparse,base64,csv,io,json,time,zipfile
from collections import Counter
from pathlib import Path
from bridge import load_policy,step
def main():
 p=argparse.ArgumentParser();p.add_argument('zip');p.add_argument('--policy',default=str(Path(__file__).with_name('user_python_policy.py')));a=p.parse_args()
 policy=load_policy(a.policy);matrix=Counter();records=[]
 with zipfile.ZipFile(a.zip) as z:
  data=json.loads(z.read('frames.json'));truth={int(r['frame']):r['truth'] for r in csv.DictReader(io.StringIO(z.read('truth.csv').decode('utf-8-sig')))};camera=data['camera']
  previous=None
  for f in data['frames']:
   raw=z.read(f['file']);parts=raw.split(b'\n',3);w,h=map(int,parts[1].split());fmt='RGB888' if parts[0]==b'P6' else 'GRAY8'
   payload={'frame':{'w':w,'h':h,'format':fmt,'pixels':base64.b64encode(parts[3]).decode()},'camera':camera,'sensors':f['sensors'],'options':data.get('config',{}).get('policy',{})}
   sensors=payload['sensors']
   if previous is not None:
    dt=f['t']-previous['t']
    if dt<=0:raise ValueError('Frame timestamps must increase')
    sensors['dt']=dt
    for side in ('left','right'):
     sensors[side+'Mps']=(sensors[side+'M']-previous['sensors'][side+'M'])/dt
   previous=f
   t=time.perf_counter();out=step(policy,payload);ms=(time.perf_counter()-t)*1000
   gt=truth.get(f['frame'],'unknown');pr=out['prediction'];matrix[(gt,pr)]+=1;records.append((f['frame'],gt,pr,ms))
 n=len(records);ok=sum(x[1]==x[2] for x in records)
 print(json.dumps({'frames':n,'accuracy':ok/n if n else None,'mean_ms':sum(x[3] for x in records)/n if n else None,'confusion':{f'{a}->{b}':v for (a,b),v in matrix.items()}},ensure_ascii=False,indent=2))
if __name__=='__main__':main()
