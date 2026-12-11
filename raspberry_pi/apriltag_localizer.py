"""AprilTag pose estimation; calibration and camera extrinsics are mandatory."""
import math
import numpy as np
from arena_frame import rulebook_to_internal


def _rpy(roll,pitch,yaw):
    cr,sr=math.cos(roll),math.sin(roll);cp,sp=math.cos(pitch),math.sin(pitch);cy,sy=math.cos(yaw),math.sin(yaw)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                     [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])


def transform(xyz,rpy):
    m=np.eye(4);m[:3,:3]=_rpy(*rpy);m[:3,3]=xyz;return m


class AprilTagLocalizer:
    def __init__(self, calibration, tag_size_m, tags, camera_mount, camera_extrinsics, *, max_range_m):
        if tag_size_m<=0 or not tags: raise ValueError('Tag size and surveyed tag map are required')
        if max_range_m is None or max_range_m<=0:raise ValueError('Tag acceptance range must come from the measured tag range test')
        if camera_mount not in ('fixed_rear','pan_servo'):raise ValueError('Unknown camera mount')
        self.calibration=calibration;self.tag_size=tag_size_m;self.tags={int(t['id']):t for t in tags}
        self.mount=camera_mount;self.extrinsics=camera_extrinsics
        self.max_range=max_range_m

    def detect(self, frame, capture_time, servo_position=None):
        import cv2
        if self.mount=='pan_servo' and servo_position not in ('rear','front'):
            raise ValueError('Pan camera pose is unknown; refusing tag correction')
        if tuple(frame.shape[1::-1])!=tuple(self.calibration['resolution']):
            raise ValueError('Tag image resolution does not match calibration')
        if self.mount=='pan_servo' and servo_position not in self.extrinsics:
            raise ValueError('Missing calibrated extrinsics for current pan position')
        d=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        params=cv2.aruco.DetectorParameters();det=cv2.aruco.ArucoDetector(d,params)
        corners,ids,_=det.detectMarkers(cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY))
        if ids is None:return []
        k=np.asarray(self.calibration['camera_matrix'],dtype=float)
        dist=np.asarray(self.calibration['distortion'],dtype=float)
        half=self.tag_size/2
        obj=np.array([[-half,half,0],[half,half,0],[half,-half,0],[-half,-half,0]],dtype=np.float32)
        extr=self.extrinsics[servo_position] if self.mount=='pan_servo' else self.extrinsics
        T_robot_camera=transform((extr['x_m'],extr['y_m'],extr['z_m']),
                                 (extr['roll_rad'],extr['pitch_rad'],extr['yaw_rad']))
        observations=[]
        for corner,tag_id in zip(corners,ids.ravel()):
            tag=self.tags.get(int(tag_id))
            if not tag:continue
            ok,rvec,tvec=cv2.solvePnP(obj,corner.reshape(4,2),k,dist,flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok or float(tvec[2])<=0:continue
            R,_=cv2.Rodrigues(rvec);T_camera_tag=np.eye(4);T_camera_tag[:3,:3]=R;T_camera_tag[:3,3]=tvec.ravel()
            tx,ty=rulebook_to_internal(tag['x_rulebook'],tag['y_rulebook'],self.calibration.get('arena_height_m',5.0))
            T_world_tag=transform((tx,ty,tag['z_m']),(tag['roll_rad'],tag['pitch_rad'],tag['yaw_internal_rad']))
            T_world_robot=T_world_tag@np.linalg.inv(T_camera_tag)@np.linalg.inv(T_robot_camera)
            yaw=math.atan2(T_world_robot[1,0],T_world_robot[0,0])
            distance=float(np.linalg.norm(tvec))
            if distance>self.max_range:continue
            # Pixel corner spread and range provide a conservative initial noise estimate;
            # acceptance range must be replaced by the measured range test.
            sigma=max(.02,distance*0.015)
            observations.append({'stamp':capture_time,'id':int(tag_id),'pose':(float(T_world_robot[0,3]),float(T_world_robot[1,3]),yaw),
                                 'std':(sigma,sigma,max(.015,sigma/self.tag_size*.08)),'distance_m':distance})
        return observations
