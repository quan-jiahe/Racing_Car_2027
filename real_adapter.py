"""Real-sensor integration contract. Default is dry-run camera preview only.
This never writes serial/GPIO/motors. Replace the telemetry / actuator adapters
once the real MCU, protocol, camera and safety checks have been calibrated.
"""
import argparse,time,json,math
from pathlib import Path
from algorithm.runtime import load_policy
class SensorAdapter:
 def read(self,dt):
  # Replace: actual monotonic encoder wheel positions/metres, wheel m/s, gyro rad/s,
  # plus measured 150 kHz channels. Do not substitute simulator coordinates.
  raise NotImplementedError("Real encoder/IMU protocol not connected")
class ActuatorAdapter:
 def command(self,left_mps,right_mps):
  raise NotImplementedError("Real motor protocol not connected; no actuation")
 def stop(self):pass
def process_frame(policy,rgb,sensors,calibration):
 frame={'w':rgb.shape[1],'h':rgb.shape[0],'format':'RGB888','pixels':rgb.tobytes()}
 return policy.step(frame,sensors,calibration['camera'],calibration['options'])
def main():
 p=argparse.ArgumentParser();p.add_argument('--camera',type=int,default=0);p.add_argument('--config',default=str(Path(__file__).parent/'algorithm'/'calibration.json'));p.add_argument('--frames',type=int,default=100);a=p.parse_args()
 import cv2
 config=json.loads(Path(a.config).read_text(encoding='utf-8'));policy=load_policy(Path(__file__).parent/'user_python_policy.py',config)
 cap=cv2.VideoCapture(a.camera);cap.set(cv2.CAP_PROP_FRAME_WIDTH,config['camera']['w']);cap.set(cv2.CAP_PROP_FRAME_HEIGHT,config['camera']['h']);cap.set(cv2.CAP_PROP_FPS,config['camera']['fps'])
 if not cap.isOpened():raise RuntimeError('Camera unavailable')
 print('DRY-RUN ONLY: NO MOTOR OUTPUT. Telemetry stubbed; ring lifecycle is not validated.')
 try:
  t=time.monotonic()
  for i in range(a.frames):
   ok,bgr=cap.read();now=time.monotonic();dt=now-t;t=now
   if not ok:print('no fresh frame');continue
   rgb=cv2.cvtColor(cv2.resize(bgr,(config['camera']['w'],config['camera']['h'])),cv2.COLOR_BGR2RGB)
   # In dry-run this is explicitly NOT real telemetry. Never send these suggested commands to motors.
   s={'t':now,'dt':dt,'gyroRadS':0.,'leftM':0.,'rightM':0.,'leftMps':0.,'rightMps':0.,'track':config['vehicle']['track']}
   v=process_frame(policy,rgb,s,config);print(i,v['prediction'],round(v['confidence'],2),v['stage'],'suggested only:',round(v['left'],3),round(v['right'],3))
 finally:cap.release()
if __name__=='__main__':main()
