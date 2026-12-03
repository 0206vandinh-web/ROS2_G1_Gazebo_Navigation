from pathlib import Path
import json, math, xml.etree.ElementTree as E
import yaml
from scipy.spatial.transform import Rotation
P=Path(__file__).resolve().parents[1]; W=P/'walk_patch'
m=json.loads((W/'manifest.json').read_text())
def sub(e,t,v=None,**a):
    n=E.SubElement(e,t,a)
    if v is not None:n.text=str(v)
    return n
sdf=E.parse(P/'g1_nav.sdf'); model=sdf.getroot().find('model'); base=model.find('link')
for v in list(base.findall('visual'))+list(base.findall('collision')):base.remove(v)
for p in list(model.findall('plugin')):
    if 'planar_move' in p.get('filename',''):model.remove(p)
sub(base,'kinematic','true')
for g in m:
    l=sub(model,'link',name=g['name']); sub(l,'gravity','false');sub(l,'kinematic','true');sub(l,'self_collide','false')
    p=g['pose'];sub(l,'pose',' '.join(map(str,p[:3]+Rotation.from_quat(p[3:]).as_euler('xyz').tolist())))
    inert=sub(l,'inertial');sub(inert,'mass',.1);i=sub(inert,'inertia')
    for k in ('ixx','iyy','izz'):sub(i,k,.001)
    for k in ('ixy','ixz','iyz'):sub(i,k,0)
    v=sub(l,'visual',name='mesh');sub(sub(sub(v,'geometry'),'mesh'),'uri',g['uri']);mat=sub(v,'material');color=' '.join(map(str,g['rgba']));sub(mat,'ambient',color);sub(mat,'diffuse',color)
plugin=sub(model,'plugin',name='g1_walk_mirror',filename=str(W/'build/libg1_walk_mirror.so'));sub(plugin,'mesh_links',' '.join(g['name'] for g in m))
sdf.write(P/'g1_walk.sdf',encoding='unicode')
urdf=E.parse(P/'g1_nav.urdf');root=urdf.getroot();base=root.find("link[@name='base_link']")
for v in base.findall('visual'):base.remove(v)
urdf.write(P/'g1_walk.urdf',encoding='unicode')
launch=(P/'sim.launch.py').read_text().replace('g1_nav.sdf','g1_walk.sdf').replace('g1_nav.urdf','g1_walk.urdf')
(P/'sim_walk.launch.py').write_text(launch)
rv=yaml.safe_load((P/'hall.rviz').read_text());vm=rv['Visualization Manager'];ds=vm['Displays']
for d in ds:
    if d.get('Class')=='rviz_default_plugins/RobotModel':d['Enabled']=False
    if d.get('Class')=='rviz_default_plugins/MarkerArray':d['Enabled']=True
    if d.get('Class')=='rviz_default_plugins/Path':d['Enabled']=True
    if d.get('Class')=='rviz_default_plugins/LaserScan':d['Enabled']=True
vm['Displays']=[d for d in ds if d.get('Name')!='G1 dynamic body']+[{'Class':'rviz_default_plugins/MarkerArray','Name':'G1 dynamic body','Enabled':True,'Topic':{'Value':'/g1_walk/body','Reliability Policy':'Best Effort','Durability Policy':'Volatile','Depth':1}}]
(P/'hall_walk.rviz').write_text(yaml.safe_dump(rv,sort_keys=False))
nav=yaml.safe_load((P/'nav2.yaml').read_text());a=nav['amcl']['ros__parameters'];a.update(set_initial_pose=True,always_reset_initial_pose=True,initial_pose=dict(x=0.,y=0.,z=0.,yaw=0.))
c=nav['controller_server']['ros__parameters'];c.get('FollowPath',{}).update(max_vel_x=.35,max_speed_xy=.35,max_vel_theta=.5)
if 'velocity_smoother' in nav:nav['velocity_smoother']['ros__parameters'].update(max_velocity=[.35,0.,.5],min_velocity=[-.2,0.,-.5])
(P/'nav2_walk.yaml').write_text(yaml.safe_dump(nav,sort_keys=False))
print('PASS: generated independent walking SDF, URDF, RViz and Nav2 configs')
