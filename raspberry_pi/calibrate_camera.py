"""Calibrate UVC intrinsics from checkerboard images at capture resolution."""
import argparse,json
from pathlib import Path
import cv2
import numpy as np


def calibrate(files, *, corners=(9,6), square_m=.025):
    obj=np.zeros((corners[0]*corners[1],3),np.float32)
    obj[:,:2]=np.mgrid[0:corners[0],0:corners[1]].T.reshape(-1,2)*square_m
    objects=[];images=[];size=None
    for file in files:
        image=cv2.imread(str(file));
        if image is None:continue
        current=(image.shape[1],image.shape[0])
        if size is None:size=current
        if current!=size:raise ValueError('Calibration images must all use one resolution')
        found,points=cv2.findChessboardCorners(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY),corners)
        if found:
            points=cv2.cornerSubPix(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY),points,(11,11),(-1,-1),
                 (cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_MAX_ITER,30,.001))
            objects.append(obj);images.append(points)
    if len(images)<15:raise ValueError(f'Need at least 15 checkerboard views; found {len(images)}')
    rms,matrix,dist,_,_=cv2.calibrateCamera(objects,images,size,None,None)
    return {'resolution':size,'camera_matrix':matrix.tolist(),'distortion':dist.ravel().tolist(),
            'rms_reprojection_px':float(rms),'views':len(images),'square_m':square_m}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('images',nargs='+');p.add_argument('--output',required=True)
    p.add_argument('--square-m',type=float,default=.025);a=p.parse_args()
    out=calibrate(a.images,square_m=a.square_m);Path(a.output).write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))

if __name__=='__main__':main()
