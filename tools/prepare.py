from pathlib import Path
import copy, math, sys, xml.etree.ElementTree as E
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
P=Path(__file__).resolve().parents[1]
source=Path(sys.argv[1]).resolve(); root=E.parse(source).getroot()
def vec(s): return np.array([float(v) for v in s.split()])
def transform(o):
    m=np.eye(4)
    if o is not None:
        m[:3,3]=vec(o.get('xyz','0 0 0')); m[:3,:3]=Rotation.from_euler('xyz',vec(o.get('rpy','0 0 0'))).as_matrix()
    return m
def fmt(a): return ' '.join(f'{x:.8g}' for x in a)
def pose(m): return fmt(np.r_[m[:3,3],Rotation.from_matrix(m[:3,:3]).as_euler('xyz')])
def sub(e,t,v=None,**a):
    q=E.SubElement(e,t,a)
    if v is not None:q.text=str(v)
    return q
links={x.get('name'):x for x in root.findall('link')}; joints=root.findall('joint'); children={j.find('child').get('link') for j in joints}; bases=set(links)-children
assert len(bases)==1,bases
T={bases.pop():np.eye(4)}
# Mild knee bend and neutral arm stance; all joints fixed for planar navigation.
angles={'left_hip_pitch_joint':-.12,'right_hip_pitch_joint':-.12,'left_knee_joint':.24,'right_knee_joint':.24,'left_ankle_pitch_joint':-.12,'right_ankle_pitch_joint':-.12,'left_shoulder_roll_joint':.12,'right_shoulder_roll_joint':-.12,'left_elbow_joint':.12,'right_elbow_joint':.12}
while len(T)<len(links):
    count=len(T)
    for j in joints:
        a,b=j.find('parent').get('link'),j.find('child').get('link')
        if a not in T or b in T:continue
        r=np.eye(4); ax=j.find('axis'); q=angles.get(j.get('name'),0)
        if ax is not None and q:r[:3,:3]=Rotation.from_rotvec(vec(ax.get('xyz'))*q).as_matrix()
        T[b]=T[a]@transform(j.find('origin'))@r
    if count==len(T):raise RuntimeError('URDF tree incomplete')
# Get the real mesh minimum height using binary or ASCII STL vertices.
def stl_vertices(path):
    import struct
    d=path.read_bytes()
    if len(d)>=84 and 84+50*struct.unpack_from('<I',d,80)[0]==len(d):
        n=struct.unpack_from('<I',d,80)[0]; dt=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')]); return np.frombuffer(d,dtype=dt,count=n,offset=84)['vertices'].reshape(-1,3)
    return np.array([[float(k) for k in l.split()[1:4]] for l in d.decode().splitlines() if l.strip().startswith('vertex ')])
visuals=[]; minz=1e9; maxz=-1e9
materials={m.get('name'):m.find('color').get('rgba') for m in root.findall('material') if m.find('color') is not None}
for name,l in links.items():
    for v in l.findall('visual'):
        mesh=v.find('geometry/mesh')
        if mesh is None:continue
        f=mesh.get('filename'); path=source.parent/f if not f.startswith('package://') else source.parent/f.split('/',3)[-1]
        path=path.resolve(); assert path.is_file(),path
        m=T[name]@transform(v.find('origin')); scale=vec(mesh.get('scale','1 1 1'))
        if path.suffix.lower()=='.stl':
            z=(stl_vertices(path)*scale)@m[2,:3]+m[2,3]; minz=min(minz,float(z.min())); maxz=max(maxz,float(z.max()))
        mat=v.find('material'); color='0.7 0.7 0.7 1' if mat is None else materials.get(mat.get('name'),'0.7 0.7 0.7 1')
        if mat is not None and mat.find('color') is not None:color=mat.find('color').get('rgba')
        visuals.append((name,path,m,scale,color))
assert visuals and minz<maxz
height=maxz-minz; print('G1 visual height:',height,'mesh count:',len(visuals))
# Flatten visual meshes into one rigid model, preserving the official link appearance.
sdf=E.Element('sdf',version='1.6'); model=sub(sdf,'model',name='g1_nav'); link=sub(model,'link',name='base_link'); sub(link,'gravity','false'); sub(link,'self_collide','false')
inert=sub(link,'inertial'); sub(inert,'pose','0 0 0.25 0 0 0'); sub(inert,'mass',35); inertia=sub(inert,'inertia')
for k,v in {'ixx':10000,'iyy':10000,'izz':5,'ixy':0,'ixz':0,'iyz':0}.items():sub(inertia,k,v)
c=sub(link,'collision',name='navigation_body'); sub(c,'pose','0 0 0.25 0 0 0'); sub(sub(sub(c,'geometry'),'cylinder'),'radius',.32); sub(c.find('geometry/cylinder'),'length',.48)
# URDF for RViz, with equivalent fixed geometry.
urdf=E.Element('robot',name='g1_nav'); base=sub(urdf,'link',name='base_link')
for i,(name,path,m,scale,color) in enumerate(visuals):
    m=m.copy();m[2,3]-=minz
    v=sub(link,'visual',name=f'v{i}_{name}');sub(v,'pose',pose(m));g=sub(sub(v,'geometry'),'mesh');sub(g,'uri',path.as_uri());sub(g,'scale',fmt(scale));ma=sub(v,'material');sub(ma,'ambient',color);sub(ma,'diffuse',color)
    v=sub(base,'visual');sub(v,'origin',xyz=fmt(m[:3,3]),rpy=fmt(Rotation.from_matrix(m[:3,:3]).as_euler('xyz')));sub(sub(v,'geometry'),'mesh',filename=path.as_uri(),scale=fmt(scale));sub(sub(v,'material',name=f'mat{i}'),'color',rgba=color)
# Two virtual scan planes: lower scans low exhibits; upper illustrates head lidar.
for name,z,topic,vis in [('laser_link',.78,'/scan','true'),('head_laser_link',height+.025,'/head_scan','true')]:
    sensor=sub(link,'sensor',name=name,type='ray');sub(sensor,'pose',f'0 0 {z} 0 0 0');sub(sensor,'always_on','true');sub(sensor,'visualize',vis);sub(sensor,'update_rate',10 if topic=='/scan' else 5)
    ray=sub(sensor,'ray'); h=sub(sub(ray,'scan'),'horizontal');sub(h,'samples',360 if topic=='/scan' else 180);sub(h,'resolution',1);sub(h,'min_angle',-math.pi);sub(h,'max_angle',math.pi);r=sub(ray,'range');sub(r,'min',.15);sub(r,'max',18);sub(r,'resolution',.01)
    plug=sub(sensor,'plugin',name=name+'_ros',filename='libgazebo_ros_ray_sensor.so');sub(sub(plug,'ros'),'remapping','~/out:='+topic);sub(plug,'output_type','sensor_msgs/LaserScan');sub(plug,'frame_name',name)
    sub(urdf,'link',name=name); j=sub(urdf,'joint',name=name+'_fixed',type='fixed');sub(j,'parent',link='base_link');sub(j,'child',link=name);sub(j,'origin',xyz=f'0 0 {z}',rpy='0 0 0')
plug=sub(model,'plugin',name='planar_navigation',filename='libgazebo_ros_planar_move.so');sub(sub(plug,'ros'),'remapping','cmd_vel:=/g1_sim/cmd_vel')
for k,v in {'update_rate':50,'publish_rate':30,'odometry_frame':'odom','robot_base_frame':'base_link','publish_odom':'true','publish_odom_tf':'true'}.items():sub(plug,k,v)
E.ElementTree(sdf).write(P/'g1_nav.sdf',encoding='unicode'); E.ElementTree(urdf).write(P/'g1_nav.urdf',encoding='unicode')
# Prebuilt map generated from rectangular collision geometry, NOT a SLAM result.
world=E.parse(P/'large_hall.world').getroot(); res=.05; ox,oy=-22,-17; w,h=880,680
xs=ox+(np.arange(w)+.5)*res;ys=oy+(np.arange(h)+.5)*res; X,Y=np.meshgrid(xs,ys); img=np.full((h,w),205,np.uint8);img[(abs(X)<20)&(abs(Y)<15)]=254
for m in world.findall('world/model'):
    if m.findtext('static')!='true':continue
    p=vec(m.findtext('pose','0 0 0 0 0 0')); b=m.find('link/collision/geometry/box/size')
    if b is None:continue
    sx,sy,sz=vec(b.text); c,s=math.cos(p[5]),math.sin(p[5]); dx,dy=X-p[0],Y-p[1]; img[(abs(c*dx+s*dy)<=sx/2)&(abs(-s*dx+c*dy)<=sy/2)]=0
(P/'maps').mkdir(exist_ok=True); (P/'maps/large_hall.pgm').write_bytes(f'P5\n{w} {h}\n255\n'.encode()+img[::-1].tobytes()); (P/'maps/large_hall.yaml').write_text(yaml.safe_dump(dict(image='large_hall.pgm',mode='trinary',resolution=res,origin=[ox,oy,0.0],negate=0,occupied_thresh=.65,free_thresh=.196)))
# Patch the installed Humble Nav2 defaults, preserving distro-specific plugin names.
params=yaml.safe_load(Path('/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml').read_text())
for key in ('amcl','bt_navigator','controller_server','planner_server','behavior_server','velocity_smoother','waypoint_follower','map_server'):
    if key in params:params[key]['ros__parameters']['use_sim_time']=True
amcl=params['amcl']['ros__parameters'];amcl.update(base_frame_id='base_link',odom_frame_id='odom',global_frame_id='map',scan_topic='/scan',set_initial_pose=False,laser_max_range=18.0)
for name in ('local_costmap','global_costmap'):
    q=params[name][name]['ros__parameters'];q.update(robot_base_frame='base_link',robot_radius=.38,resolution=.05,use_sim_time=True)
    for layer in ('obstacle_layer','voxel_layer'):
        if layer in q and 'scan' in q[layer]:q[layer]['scan'].update(topic='/scan',obstacle_max_range=12.,raytrace_max_range=17.)
    if 'inflation_layer' in q:q['inflation_layer'].update(inflation_radius=.65,cost_scaling_factor=3.)
ctrl=params['controller_server']['ros__parameters'];ctrl.update(controller_frequency=15.,min_x_velocity_threshold=.001,min_y_velocity_threshold=.001,min_theta_velocity_threshold=.001)
f=ctrl.get('FollowPath',{});f.update(max_vel_x=.65,min_vel_x=0.,max_vel_theta=.8,max_speed_xy=.65,acc_lim_x=.6,decel_lim_x=-.6,acc_lim_theta=1.,decel_lim_theta=-1.)
if 'velocity_smoother' in params:params['velocity_smoother']['ros__parameters'].update(max_velocity=[.65,0.,.8],min_velocity=[-.2,0.,-.8],max_accel=[.6,0.,1.],max_decel=[-.6,0.,-1.])
(P/'nav2.yaml').write_text(yaml.safe_dump(params,sort_keys=False))
print('Generated SDF, URDF, prebuilt map and Nav2 config.')
