"""AprilTag pose estimation; calibration and camera extrinsics are mandatory."""
from collections import Counter
import math
import numpy as np
from arena_frame import rulebook_to_internal


def _rpy(roll,pitch,yaw):
    cr,sr=math.cos(roll),math.sin(roll);cp,sp=math.cos(pitch),math.sin(pitch);cy,sy=math.cos(yaw),math.sin(yaw)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                     [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])


def transform(xyz,rpy):
    m=np.eye(4);m[:3,:3]=_rpy(*rpy);m[:3,3]=xyz;return m


class AprilTagDecoder:
    """Decode surveyed 36h11 patterns by their embedded ID."""
    def __init__(self, tag_ids):
        import cv2
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        params = cv2.aruco.DetectorParameters()
        # Pose uses the four corners of the black square. Refine those corners
        # at subpixel accuracy when the printed tag is small or off-axis.
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(dictionary, params)
        self.tag_ids = set(tag_ids)

    def detect(self, frame):
        import cv2
        gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return {}
        decoded = ids.ravel().tolist()
        counts = Counter(decoded)
        # Two copies of the same surveyed ID make its physical location ambiguous.
        return {tag_id: corner for tag_id, corner in zip(decoded, corners)
                if tag_id in self.tag_ids and counts[tag_id] == 1}


class AprilTagLocalizer:
    def __init__(self, calibration, tag_size_m, tags, camera_mount, camera_extrinsics, *, max_range_m):
        if tag_size_m<=0 or not tags: raise ValueError('Tag size and surveyed tag map are required')
        if max_range_m is None or max_range_m<=0:raise ValueError('Tag acceptance range must come from the measured tag range test')
        if camera_mount not in ('fixed_rear','pan_servo'):raise ValueError('Unknown camera mount')
        self.calibration=calibration;self.tag_size=tag_size_m;self.tags={int(t['id']):t for t in tags}
        self.decoder = AprilTagDecoder(self.tags)
        self.mount=camera_mount;self.extrinsics=camera_extrinsics
        self.max_range=max_range_m
        self.exchanged=False        # the two tags were put up on each other's side

    def detect(self, frame, capture_time, servo_position=None):
        import cv2
        if self.mount=='pan_servo' and servo_position not in ('rear','front'):
            raise ValueError('Pan camera pose is unknown; refusing tag correction')
        if tuple(frame.shape[1::-1])!=tuple(self.calibration['resolution']):
            raise ValueError('Tag image resolution does not match calibration')
        if self.mount=='pan_servo' and servo_position not in self.extrinsics:
            raise ValueError('Missing calibrated extrinsics for current pan position')
        detections = self.decoder.detect(frame)
        if not detections:
            return []
        k=np.asarray(self.calibration['camera_matrix'],dtype=float)
        dist=np.asarray(self.calibration['distortion'],dtype=float)
        half=self.tag_size/2
        obj=np.array([[-half,half,0],[half,half,0],[half,-half,0],[-half,-half,0]],dtype=np.float32)
        extr=self.extrinsics[servo_position] if self.mount=='pan_servo' else self.extrinsics
        T_robot_camera=transform((extr['x_m'],extr['y_m'],extr['z_m']),
                                 (extr['roll_rad'],extr['pitch_rad'],extr['yaw_rad']))
        observations=[]
        for tag_id, corner in detections.items():
            if self.exchanged and {0,1} <= set(self.tags):tag_id={0:1,1:0}.get(tag_id,tag_id)
            tag = self.tags[tag_id]
            ok,rvec,tvec=cv2.solvePnP(obj,corner.reshape(4,2),k,dist,flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok or not np.isfinite(rvec).all() or not np.isfinite(tvec).all() or tvec[2, 0] <= 0:
                continue
            R,_=cv2.Rodrigues(rvec);T_camera_tag=np.eye(4);T_camera_tag[:3,:3]=R;T_camera_tag[:3,3]=tvec.ravel()
            tx,ty=rulebook_to_internal(tag['x_rulebook'],tag['y_rulebook'],self.calibration.get('arena_height_m',5.0))
            T_world_tag=transform((tx,ty,tag['z_m']),(tag['roll_rad'],tag['pitch_rad'],tag['yaw_internal_rad']))
            T_world_robot=T_world_tag@np.linalg.inv(T_camera_tag)@np.linalg.inv(T_robot_camera)
            yaw=math.atan2(T_world_robot[1,0],T_world_robot[0,0])
            distance=float(np.linalg.norm(tvec))
            if distance>self.max_range:continue
            # Half a pixel of corner error barely changes a tag's centre or size, but
            # it tilts a small, nearly square image a lot. Turning about the tag then
            # also swings the implied rover position sideways by distance*angle.
            side=float(np.mean(np.linalg.norm(corner.reshape(4,2)-np.roll(corner.reshape(4,2),1,axis=0),axis=1)))
            oblique=math.sqrt(max(0.,1.-min(1.,abs(float(R[2,2])))**2))
            yaw_sigma=max(.015,min(math.sqrt(1./side),.5/side/max(oblique,1e-3)))
            sigma=max(.02,distance*0.015,.5*distance*yaw_sigma)
            seen=T_robot_camera@np.append(tvec.ravel(),1.)
            observations.append({'stamp':capture_time,'id':int(tag_id),'pose':(float(T_world_robot[0,3]),float(T_world_robot[1,3]),yaw),
                                 'std':(sigma,sigma,yaw_sigma),'distance_m':distance,'side_px':side,
                                 'landmark':(tx,ty),'seen':(float(seen[0]),float(seen[1])),
                                 'landmark_std':(math.hypot(.02,.02*distance),.012)})
        return observations
