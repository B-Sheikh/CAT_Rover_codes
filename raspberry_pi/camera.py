"""Optional red/green landmark monitoring; never substitutes for LiDAR."""
import math
import threading
import time


def detect(frame, fx):
    import cv2
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    masks = {
        'red': cv2.inRange(hsv,(0,90,60),(10,255,255)) | cv2.inRange(hsv,(170,90,60),(179,255,255)),
        'green': cv2.inRange(hsv,(35,70,50),(85,255,255)),
    }
    found = {}
    for color,mask in masks.items():
        contours,_ = cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        candidates=[]
        for contour in contours:
            area,perimeter=cv2.contourArea(contour),cv2.arcLength(contour,True)
            if area<100 or perimeter==0 or 4*math.pi*area/perimeter**2<0.65:
                continue
            (cx,cy),radius=cv2.minEnclosingCircle(contour)
            # Positive left, matching robot +y and positive counterclockwise yaw.
            candidates.append((area,math.atan2(frame.shape[1]/2-cx,fx),radius))
        if candidates:
            area,bearing,radius=max(candidates)
            found[color]={'bearing_rad':bearing,'radius_px':radius,'area_px':area}
    return found


class Camera:
    def __init__(self,cfg):
        self.cfg=cfg;self.latest=None;self.error=None
        self.done=threading.Event()
        self.thread=threading.Thread(target=self._run,daemon=True);self.thread.start()

    def _run(self):
        device=None
        try:
            import cv2
            if self.cfg['camera']=='picamera':
                from picamera2 import Picamera2
                device=Picamera2()
                device.configure(device.create_video_configuration(main={'size':(640,480),'format':'RGB888'}))
                device.start()
            else:
                device=cv2.VideoCapture(self.cfg['camera_device'])
                if not device.isOpened():
                    raise RuntimeError('Cannot open camera')
                device.set(cv2.CAP_PROP_FRAME_WIDTH,640);device.set(cv2.CAP_PROP_FRAME_HEIGHT,480)
            while not self.done.is_set():
                started=time.monotonic()
                if self.cfg['camera']=='picamera':
                    frame=device.capture_array() # RGB888 is B,G,R in Picamera2 memory.
                else:
                    ok,frame=device.read()
                    if not ok:raise RuntimeError('Camera frame unavailable')
                self.latest=(started,detect(frame,self.cfg['camera_fx_px']))
                self.done.wait(0.10)
        except Exception as exc:
            self.error=exc
        finally:
            if device is not None:
                if self.cfg['camera']=='picamera':device.stop();device.close()
                else:device.release()

    def close(self):
        self.done.set();self.thread.join(timeout=1.0)
