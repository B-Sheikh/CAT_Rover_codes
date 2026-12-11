"""Try common UVC MJPEG modes and report the actual returned modes/FPS."""
import argparse,json,time
import cv2


def probe(device=0):
    tried=[]
    for w,h in ((1280,720),(1920,1080),(1024,768),(640,480)):
        cap=cv2.VideoCapture(device,cv2.CAP_V4L2)
        if not cap.isOpened():raise RuntimeError('Cannot open webcam')
        cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH,w);cap.set(cv2.CAP_PROP_FRAME_HEIGHT,h);cap.set(cv2.CAP_PROP_FPS,30)
        started=time.monotonic();ok,frame=cap.read();elapsed=time.monotonic()-started
        tried.append({'requested':[w,h,30,'MJPG'],'actual':[int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                     cap.get(cv2.CAP_PROP_FPS)],'fourcc':int(cap.get(cv2.CAP_PROP_FOURCC)),'frame_ok':ok,
                     'first_frame_s':elapsed,'shape':list(frame.shape) if ok else None})
        cap.release()
    return tried


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--device',type=int,default=0);a=p.parse_args()
    print(json.dumps(probe(a.device),indent=2))
