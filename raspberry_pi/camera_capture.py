"""Newest-frame MJPEG UVC capture with calibration and latency checks."""
import glob
import json
import math
import os
import subprocess
import threading
import time
from pathlib import Path


def load_calibration(path, resolution):
    data=json.loads(Path(path).read_text())
    if tuple(data.get('resolution',()))!=tuple(resolution):
        raise ValueError('Camera calibration resolution does not match capture resolution')
    matrix=data.get('camera_matrix');distortion=data.get('distortion')
    try:
        if (not isinstance(matrix,list) or len(matrix)!=3
                or any(not isinstance(row,list) or len(row)!=3 for row in matrix)):
            raise ValueError
        values=[v for row in matrix for v in row]
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in values):raise ValueError
        if matrix[0][0]<=0 or matrix[1][1]<=0 or matrix[2]!=[0,0,1]:raise ValueError
        if (not isinstance(distortion,list) or len(distortion)<4
                or any(type(v) not in (int,float) or not math.isfinite(v) for v in distortion)):
            raise ValueError
    except (TypeError,ValueError):
        raise ValueError('Camera calibration matrix/distortion values are malformed') from None
    return data


def v4l2_modes(device):
    return subprocess.run(['v4l2-ctl','--device',str(device),'--list-formats-ext'],
                          check=True,capture_output=True,text=True).stdout


class NewestCamera:
    def __init__(self, *, device=0, width=1280, height=720, fps=30,
                 calibration_path=None, autofocus=False, exposure=None,
                 latency_s=0., require_calibration=True):
        self.device=device;self.resolution=(width,height);self.fps=fps
        self.calibration=(load_calibration(calibration_path,self.resolution)
                          if calibration_path else None)
        if require_calibration and self.calibration is None:
            raise ValueError('AprilTag capture requires a camera calibration file')
        self.autofocus=autofocus;self.exposure=exposure;self.latency_s=latency_s
        self.latest=None;self.latest_jpeg=None;self.preview_encoded_at=0.
        self.preview_capture_at=None
        self.error=None;self.metrics={'frames':0,'reconnects':0,'last_age_s':None}
        self.lock=threading.Lock();self.done=threading.Event()
        self.thread=threading.Thread(target=self._run,daemon=True);self.thread.start()

    def _present(self):
        """The configured camera, or the only one there after replugging gave it a new number."""
        if not isinstance(self.device,str) or os.path.exists(self.device):return self.device
        others=sorted(glob.glob('/dev/v4l/by-id/*index0'))
        return others[0] if len(others)==1 else self.device

    def _run(self):
        capture=None
        while not self.done.is_set():
            try:
                import cv2
                capture=cv2.VideoCapture(self._present(),cv2.CAP_V4L2)
                if not capture.isOpened(): raise RuntimeError('Cannot open UVC camera')
                capture.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG'))
                capture.set(cv2.CAP_PROP_FRAME_WIDTH,self.resolution[0]);capture.set(cv2.CAP_PROP_FRAME_HEIGHT,self.resolution[1])
                capture.set(cv2.CAP_PROP_FPS,self.fps)
                capture.set(cv2.CAP_PROP_BUFFERSIZE,1)
                capture.set(cv2.CAP_PROP_AUTOFOCUS,1 if self.autofocus else 0)
                if self.exposure is not None:
                    capture.set(cv2.CAP_PROP_AUTO_EXPOSURE,.25)
                    capture.set(cv2.CAP_PROP_EXPOSURE,float(self.exposure))
                actual=(int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)),int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)))
                if actual!=self.resolution: raise RuntimeError(f'Camera mode {actual} != calibrated {self.resolution}')
                if not self.autofocus and capture.get(cv2.CAP_PROP_AUTOFOCUS)>0.5:
                    raise RuntimeError('Camera did not hold autofocus off')
                if self.exposure is not None:
                    actual_exposure=capture.get(cv2.CAP_PROP_EXPOSURE)
                    if abs(actual_exposure-float(self.exposure))>max(.5,.1*abs(float(self.exposure))):
                        raise RuntimeError('Camera did not retain the requested manual exposure')
                while not self.done.is_set():
                    read_started=time.monotonic();ok,frame=capture.read();arrived=time.monotonic()
                    if not ok: raise RuntimeError('Camera frame read failed')
                    if frame.shape[1::-1]!=self.resolution: raise RuntimeError('Camera changed resolution')
                    preview=None
                    if arrived-self.preview_encoded_at>=.1:
                        if frame.shape[1]>640:
                            preview=cv2.resize(frame,(640,max(1,round(frame.shape[0]*640/frame.shape[1]))),
                                               interpolation=cv2.INTER_AREA)
                        else:preview=frame
                        encoded_ok,encoded=cv2.imencode('.jpg',preview,[cv2.IMWRITE_JPEG_QUALITY,70])
                        if not encoded_ok:raise RuntimeError('Camera JPEG encoding failed')
                        preview=encoded.tobytes();self.preview_encoded_at=arrived
                    capture_time=arrived-self.latency_s
                    with self.lock:
                        self.latest=(capture_time,frame)
                        if preview is not None:
                            self.latest_jpeg=preview
                            self.preview_capture_at=capture_time
                        self.metrics['frames']+=1
                        self.metrics['last_age_s']=arrived-capture_time
                    self.error=None
                    self.done.wait(max(0.,1./self.fps-(arrived-read_started)))
            except Exception as exc:
                self.error=str(exc);self.metrics['reconnects']+=1
                if capture is not None:capture.release();capture=None
                self.done.wait(.5)
            finally:
                if capture is not None:capture.release();capture=None

    def get(self):
        with self.lock:return self.latest

    def get_jpeg(self):
        with self.lock:
            if (self.latest_jpeg is None or self.preview_capture_at is None
                    or time.monotonic()-self.preview_capture_at>1.0):
                return None
            return self.latest_jpeg

    def close(self):
        self.done.set();self.thread.join(timeout=2.)

