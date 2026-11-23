"""Generate a self-contained Gazebo Harmonic world; no downloaded models."""
from pathlib import Path
import json
import math
import xml.etree.ElementTree as E

def add(parent,tag,text=None,**attrs):
    e=E.SubElement(parent,tag,attrs)
    if text is not None:e.text=str(text)
    return e

def box(link,size,color='0.6 0.6 0.6 1'):
    for tag in ('collision','visual'):
        element=add(link,tag,name=tag)
        add(add(add(element,'geometry'),'box'),'size',size)
        if tag=='visual':add(add(element,'material'),'diffuse',color)

def inertial(link,mass,ix,iy,iz):
    i=add(link,'inertial');add(i,'mass',mass);tensor=add(i,'inertia')
    for n,v in [('ixx',ix),('iyy',iy),('izz',iz),('ixy',0),('ixz',0),('iyz',0)]:add(tensor,n,v)

def generate():
    root=E.Element('sdf',version='1.9');world=add(root,'world',name='cat_course')
    physics=add(world,'physics',name='physics',type='ignored')
    add(physics,'max_step_size',.002);add(physics,'real_time_factor',1)
    for filename,name in [('gz-sim-physics-system','Physics'),('gz-sim-user-commands-system','UserCommands'),
                          ('gz-sim-scene-broadcaster-system','SceneBroadcaster')]:
        add(world,'plugin',filename=filename,name='gz::sim::systems::'+name)
    sensor=add(world,'plugin',filename='gz-sim-sensors-system',name='gz::sim::systems::Sensors')
    add(sensor,'render_engine','ogre2')
    add(world,'plugin',filename='cat_watchdog',name='cat::CommandWatchdog')
    light=add(world,'light',name='sun',type='directional');add(light,'pose','0 0 10 0 0 0')
    add(light,'diffuse','0.8 0.8 0.8 1');add(light,'direction','-0.5 0.2 -1')
    ground=add(world,'model',name='ground');add(ground,'static','true')
    link=add(ground,'link',name='ground');add(link,'pose','0 0 -0.05 0 0 0');box(link,'12 12 0.1')
    for name,pose,size in [('west','-2.1 0.5 0.5 0 0 0','0.2 5.4 1'),
                          ('east','3.1 0.5 0.5 0 0 0','0.2 5.4 1'),
                          ('south','0.5 -2.1 0.5 0 0 0','5.4 0.2 1'),
                          ('north','0.5 3.1 0.5 0 0 0','5.4 0.2 1'),
                          ('obstacle','1 0 0.35 0 0 0','0.4 0.4 0.7')]:
        m=add(world,'model',name=name);add(m,'static','true');l=add(m,'link',name='body')
        add(l,'pose',pose);box(l,size,'0.7 0.3 0.15 1')
    for name,x,y in [('excavation',2,0),('drop_1',2,2),('drop_2',0,2)]:
        m=add(world,'model',name=name);add(m,'static','true');l=add(m,'link',name='marker')
        add(l,'pose',f'{x} {y} 0.002 0 0 0')
        v=add(l,'visual',name='marker');add(add(add(v,'geometry'),'cylinder'),'radius',.18)
        add(v.find('geometry/cylinder'),'length',.003);add(add(v,'material'),'diffuse','0.1 0.8 0.3 1')
    rover=add(world,'model',name='cat_rover');body=add(rover,'link',name='body')
    add(body,'pose','0 0 0.13 0 0 0');inertial(body,8,.08,.18,.24)
    box(body,'0.50 0.32 0.08','0.95 0.65 0.05 1')
    for name,x,y in [('fl',.18,.20),('rl',-.18,.20),('fr',.18,-.20),('rr',-.18,-.20)]:
        wheel=add(rover,'link',name=name+'_wheel');add(wheel,'pose',f'{x} {y} 0.061 0 0 0')
        inertial(wheel,.2,.00022,.00036,.00022)
        for tag in ('collision','visual'):
            obj=add(wheel,tag,name=tag);add(obj,'pose',f'0 0 0 {math.pi/2} 0 0')
            cylinder=add(add(obj,'geometry'),'cylinder');add(cylinder,'radius',.06);add(cylinder,'length',.045)
            if tag=='visual':add(add(obj,'material'),'diffuse','0.1 0.1 0.1 1')
            else:
                ode=add(add(add(obj,'surface'),'friction'),'ode');add(ode,'mu',.8);add(ode,'mu2',.8)
        j=add(rover,'joint',name=name+'_joint',type='revolute');add(j,'parent','body');add(j,'child',name+'_wheel')
        axis=add(j,'axis');add(axis,'xyz','0 1 0');limit=add(axis,'limit')
        add(limit,'lower',-1e16);add(limit,'upper',1e16);add(limit,'effort',10);add(limit,'velocity',20)
    scan=add(body,'sensor',name='rplidar',type='gpu_lidar');add(scan,'pose','0 0 0.09 0 0 0')
    add(scan,'always_on','true');add(scan,'update_rate',10);add(scan,'topic','/cat/scan');add(scan,'visualize','true')
    lidar=add(scan,'lidar');horizontal=add(add(lidar,'scan'),'horizontal')
    for tag,value in [('samples',360),('resolution',1),('min_angle',-math.pi),('max_angle',math.pi-2*math.pi/360)]:add(horizontal,tag,value)
    ranges=add(lidar,'range');add(ranges,'min',.12);add(ranges,'max',6);add(ranges,'resolution',.01)
    noise=add(lidar,'noise',type='gaussian');add(noise,'mean',0);add(noise,'stddev',.005)
    camera=add(body,'sensor',name='camera',type='camera');add(camera,'pose','.20 0 .09 0 0 0')
    add(camera,'topic','/cat/camera');add(camera,'update_rate',10);add(camera,'always_on','true')
    optics=add(camera,'camera');add(optics,'horizontal_fov',1.1);img=add(optics,'image')
    add(img,'width',640);add(img,'height',480);add(img,'format','R8G8B8')
    clip=add(optics,'clip');add(clip,'near',.05);add(clip,'far',20)
    drive=add(rover,'plugin',filename='gz-sim-diff-drive-system',name='gz::sim::systems::DiffDrive')
    for name in ('fl','rl'):add(drive,'left_joint',name+'_joint')
    for name in ('fr','rr'):add(drive,'right_joint',name+'_joint')
    for name,value in [('wheel_separation',.4),('wheel_radius',.06),('topic','/cat/cmd_vel'),
                       ('odom_topic','/cat/ground_truth_not_used'),('odom_publish_frequency',20),
                       ('max_linear_velocity',.3),('min_linear_velocity',-.3),
                       ('max_angular_velocity',1.5),('min_angular_velocity',-1.5),
                       ('max_linear_acceleration',.3),('min_linear_acceleration',-.3)]:add(drive,name,value)
    joints=add(rover,'plugin',filename='gz-sim-joint-state-publisher-system',name='gz::sim::systems::JointStatePublisher')
    add(joints,'topic','/cat/joints')
    for name in ('fl','rl','fr','rr'):add(joints,'joint_name',name+'_joint')
    E.indent(root)
    directory=Path(__file__).resolve().parent
    E.ElementTree(root).write(directory/'course.sdf',encoding='utf-8',xml_declaration=True)
    cfg=json.loads((directory.parent/'raspberry_pi/config.example.json').read_text())
    cfg.update(hardware_confirmed=True,controller_port='SIMULATION_ONLY',lidar_port='SIMULATION_ONLY',
        lidar_angle_sign=1,operator_confirm_stations=True,mission_timeout_s=600,no_progress_timeout_s=60,
        camera='none',require_red_at_goal=False)
    (directory/'config.gazebo.json').write_text(json.dumps(cfg,indent=2)+'\n')

if __name__=='__main__':generate()
