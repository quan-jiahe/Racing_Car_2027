"""使用同一批合成像素核对 C 与离线 JS 的分割、中线拟合、分类和轮速输出。"""

import base64
import json
import subprocess
from pathlib import Path
from .native import Policy

FIXTURES = """
const C=require('./core'), V=require('./vision'), S=require('./scenes');
const controller=new V.Controller(require('./calibration.json').options);
for(const scene of ['straight','left','right','cross','eight','gap','obstacle','curve']) {
 for(const mode of ['color','gray','shadow','lens']){
  let s=S.make(scene), env={...C.DEFAULT_ENV}, cam={...C.DEFAULT_CAMERA};
  if(mode==='lens')Object.assign(cam,{fx:81.5,fy:79.3,cx:92.7,cy:60.3,distortion:-.04,k2:.01,p1:.002,p2:-.001});
  if(mode==='gray')Object.assign(cam,{gray:true,w:94,h:60});
  if(mode==='shadow')Object.assign(env,{brightness:.78,shadow:.8,noise:15,blur:1,glare:.12});
  const surface=new C.Surface(s,env), route=new C.RouteReplay(s.route);
  for(let i=0;i<4;i++){
   const feature=s.features[0],d=.48+i*.09;
   const p=['left','right','cross','eight'].includes(scene)
    ? {x:feature.x-d*Math.cos(feature.a),y:feature.y-d*Math.sin(feature.a)+.01*i,a:feature.a}
    : route.at(.37+.15*i);
   controller.reset();
   const f=C.render(surface,p,cam,env,i);
   const result=controller.step(f,{dt:1/30,track:.155,leftM:0,rightM:0,gyroRadS:0},cam);
   const b64=bytes=>Buffer.from(bytes).toString('base64');
   console.log(JSON.stringify({scene,mode,i,cam,pixels:b64(cam.gray?f.gray:f.rgb),
    mask:b64(result.ipm.mask),threshold:result.ipm.thr,shadow:result.ipm.shadowThreshold,
    prediction:result.prediction,offset:result.offset,heading:result.heading,
    left:result.left,right:result.right}));
  }
 }
}
"""


def check():
    native = Policy()
    lines = subprocess.check_output(
        ["node", "-e", FIXTURES], cwd=Path(__file__).parent
    ).splitlines()
    max_error = 0
    for line in lines:
        case = json.loads(line)
        name = case["scene"], case["mode"], case["i"]
        camera = case["cam"]
        frame = dict(
            w=camera["w"],
            h=camera["h"],
            pixels=base64.b64decode(case["pixels"]),
            format="GRAY8" if camera["gray"] else "RGB888",
        )
        sensors = dict(dt=1 / 30, track=0.155, leftM=0, rightM=0, gyroRadS=0)
        native.reset()
        result = native.step(frame, sensors, camera, {})
        for key, js in (("threshold", "threshold"), ("shadowThreshold", "shadow")):
            assert result["ipm"][key] == case[js], (name, key)
        assert bytes(result["ipm"]["mask"]) == base64.b64decode(case["mask"]), name
        assert result["prediction"] == case["prediction"], (name, result["prediction"], case["prediction"])
        for key in ("left", "right", "offset", "heading"):
            error = abs(result[key] - case[key])
            max_error = max(max_error, error)
            assert error < 0.0001, (name, key, result[key], case[key])
    print(len(lines), "frames passed. Max C/JS absolute error:", max_error)


if __name__ == "__main__":
    check()
