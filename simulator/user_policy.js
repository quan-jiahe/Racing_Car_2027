/* Replace only this factory with your own controller.
   Inputs to step(): frame {w,h,rgb Uint8Array RGB,gray Uint8Array}, sensors {t,dt,gyroRadS,leftM,rightM,leftMps,rightMps,track},
   camera {w,h,height,forward,pitch,hfov,fps,distortion,gray}. No real position / map / labels.
   Return {left,right,prediction,confidence,stage,reason} where wheels are m/s.
   Optional debug: ipm,rows,target,offset,heading. */
window.QJPolicyFactory = (options) => new window.QJVision.Controller(options);
