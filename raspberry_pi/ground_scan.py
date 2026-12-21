"""Pitch-compensated single-plane LiDAR rock/crater return classification."""
from dataclasses import dataclass
import math
from statistics import median


@dataclass(frozen=True)
class ClassifiedReturn:
    x_m: float
    y_m: float
    z_relative_m: float
    kind: str


def classify_returns(points, *, mount_height_m, nose_down_rad, roll_rad=0.,
                     ground_offset_m=0., rock_height_m=.10, crater_depth_m=.07):
    """Classify valid planar points; missing points remain unknown to callers.

    Estimate the scan's nominal ground height using a robust lower-middle fit,
    then retain only returns that persist beyond the configured thresholds.
    Geometry is approximate until LiDAR motion and mount angles are measured.
    """
    if mount_height_m<=0 or not 0<nose_down_rad<math.pi/2:
        raise ValueError('Pitched LiDAR needs measured positive height and nose-down pitch')
    geometric=[]
    for x,y in points:
        z=mount_height_m-x*math.tan(nose_down_rad)-y*math.tan(roll_rad)
        geometric.append((x,y,z))
    if not geometric:return []
    # Fit the dominant narrow band near the predicted flat-ground intersection;
    # rock tops and crater bottoms are rejected before fitting.
    inliers=[z for _,_,z in geometric if abs(z-ground_offset_m)<=.08]
    if len(inliers)<max(3,int(.10*len(geometric))):
        return [ClassifiedReturn(x,y,z-ground_offset_m,'unknown') for x,y,z in geometric]
    ground=median(inliers)
    result=[]
    for x,y,z in geometric:
        rel=z-ground
        kind='rock' if rel>=rock_height_m else ('crater' if rel<=-crater_depth_m else 'ground')
        result.append(ClassifiedReturn(x,y,rel,kind))
    return result


def crater_traversal_allowed(lidar_mode):
    if lidar_mode not in ('level','pitched'):raise ValueError('lidar_mode must be level or pitched')
    return lidar_mode=='pitched'
