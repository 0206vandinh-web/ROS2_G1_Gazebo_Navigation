#!/usr/bin/env python3
"""Original MuJoCo G1 policy, driven by Gazebo simulation clock. Simulation only."""
import argparse, json, math, os, socket, struct, sys, time
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
import yaml
P=Path(__file__).resolve().parents[1]
ROOT=Path(os.environ.get('G1_GUIDE_ROOT',str(Path.home()/'A3/G1_Guide')))
sys.path.insert(0,str(ROOT))
from guide_keys import scene
from policy_net import WalkingPolicy


def load():
    boxes=[]
    for m in ET.parse(P/'large_hall.world').getroot().findall('world/model'):
        b=m.find('link/collision/geometry/box/size')
        if m.findtext('static')!='true' or b is None: continue
        x,y,z,r,p,a=map(float,m.findtext('pose','0 0 0 0 0 0').split())
        sx,sy,sz=map(float,b.text.split())
        if max(abs(r),abs(p),abs(a),abs(z-sz/2))>1e-6: raise ValueError('Unsupported box pose: '+m.get('name'))
        boxes.append((x,y,sx/2,sy/2,sz/2))
    model=scene(boxes,[],[]); data=mujoco.MjData(model)
    cfg=yaml.safe_load((ROOT/'policy/g1.yaml').read_text())
    model.opt.timestep=float(cfg['simulation_dt'])
    assert model.nq==30 and model.nv==29 and model.nu==23, (model.nq,model.nv,model.nu)
    neutral=np.asarray(cfg['default_angles'],dtype=float); assert neutral.shape==(12,)
    # Original guide_keys.py initial conditions and arm targets.
    arm=np.array([0.,0.,.08,0.,1.37,0.,0.,-.08,0.,1.37,0.])
    data.qpos[19:]=arm; mujoco.mj_forward(model,data)
    meshes=[i for i in range(model.ngeom) if model.geom_type[i]==mujoco.mjtGeom.mjGEOM_MESH and model.geom_bodyid[i]>0]
    visual=[i for i in meshes if model.geom_contype[i]==0 and model.geom_conaffinity[i]==0]
    ids=visual or [i for i in meshes if model.geom_group[i]==2] or meshes
    assert ids, 'No robot visual meshes'
    return model,data,cfg,neutral,arm,ids,len(boxes)


def pose(pos,mat):
    q=np.zeros(4); mujoco.mju_mat2Quat(q,np.asarray(mat).reshape(9))
    return [*map(float,pos),*map(float,q[[1,2,3,0]])]


def export(model,data,ids):
    out=P/'walk_patch'/'meshes'; out.mkdir(exist_ok=True)
    manifest=[]
    for i in ids:
        j=int(model.geom_dataid[i]); va=int(model.mesh_vertadr[j]); fa=int(model.mesh_faceadr[j])
        vertices=model.mesh_vert[va:va+int(model.mesh_vertnum[j])]; faces=model.mesh_face[fa:fa+int(model.mesh_facenum[j])]
        f=out/f'geom_{i}.stl'
        with f.open('wb') as s:
            s.write(b'MuJoCo compiled mesh'.ljust(80,b'\0')); s.write(struct.pack('<I',len(faces)))
            for face in faces:
                v=vertices[face]; n=np.cross(v[1]-v[0],v[2]-v[0]); norm=np.linalg.norm(n)
                if norm>1e-12:n=n/norm
                s.write(struct.pack('<12fH',*n,*v.flatten(),0))
        rgba=model.geom_rgba[i].tolist(); mid=int(model.geom_matid[i])
        if mid>=0:rgba=model.mat_rgba[mid].tolist()
        rgba[3]=1.0
        manifest.append(dict(id=i,name=f'geom_{i}',uri=f.as_uri(),rgba=rgba,pose=pose(data.geom_xpos[i],data.geom_xmat[i])))
    (P/'walk_patch'/'manifest.json').write_text(json.dumps(manifest))
    print('PASS: exported',len(ids),'MuJoCo visual meshes',flush=True)


def run(model,data,cfg,neutral,arm,ids,nboxes):
    net=WalkingPolicy(ROOT/'policy/weights.npz'); kp=np.array(cfg['kps']); kd=np.array(cfg['kds'])
    akp=np.array([100,45,42,22,28,10,45,42,22,28,10]); akd=np.array([4,2.4,2.4,1.3,1.4,.6,2.4,2.4,1.3,1.4,.6])
    action=np.zeros(12); target=neutral.copy(); swing=0.; step=0; dt=model.opt.timestep; dec=int(cfg['control_decimation'])
    obstacles={model.geom(f'box{i}').id for i in range(nboxes)}
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); sock.bind(('127.0.0.1',17531)); sock.setblocking(False)
    last=0.; epoch=None; clock=0.; cmd=np.zeros(3); fault=''; last_pub=0.
    print('READY: original 23-DOF MuJoCo physics and policy',flush=True)
    while True:
        try:
            while True:
                b,_=sock.recvfrom(4096); msg=json.loads(b); clock=float(msg['clock']); cmd=np.asarray(msg['cmd'],dtype=float); last=time.monotonic()
                if epoch is None:epoch=clock
        except BlockingIOError:pass
        if epoch is None:time.sleep(.01);continue
        if clock<epoch:raise RuntimeError('Gazebo clock reset: restart all simulation nodes')
        if time.monotonic()-last>.5:cmd=np.zeros(3)
        if not np.isfinite(cmd).all():cmd=np.zeros(3)
        cmd=np.clip(cmd,[-.4,-.32,-.8],[.5,.32,.8])
        # Limit catch-up work; never advance physics while Gazebo clock is paused.
        end=min(clock-epoch,data.time+.50)
        while not fault and data.time+dt<=end+1e-9:
            data.ctrl[:12]=(target-data.qpos[7:19])*kp-data.qvel[6:18]*kd
            data.ctrl[12:]=akp*(arm-data.qpos[19:])-akd*data.qvel[18:]
            mujoco.mj_step(model,data); step+=1
            if data.qpos[2]<.48 or not np.isfinite(data.qpos).all():fault='FALL'
            elif any(obstacles.intersection((c.geom1,c.geom2)) for c in data.contact):fault='OBSTACLE_CONTACT'
            if fault:print('FAULT:',fault,'sim=',data.time,flush=True);break
            if step%dec:continue
            w,x,y,z=data.qpos[3:7]
            stride=data.qpos[13]-data.qpos[7]; activity=min(1.,np.linalg.norm(cmd[:2])/.22)
            swing+=.27*(np.clip(1.25*stride,-.35,.35)*activity-swing)
            arm[1],arm[6]=swing,-swing; arm[4],arm[9]=1.37-.22*swing,1.37+.22*swing
            phase=2*math.pi*data.time/.8
            gravity=[2*(-z*x+w*y),-2*(z*y+w*x),1-2*(w*w+z*z)]
            obs=np.r_[data.qvel[3:6]*cfg['ang_vel_scale'],gravity,cmd*cfg['cmd_scale'],data.qpos[7:19]-neutral,data.qvel[6:18]*cfg['dof_vel_scale'],action,math.sin(phase),math.cos(phase)].astype(np.float32)
            action=net(obs); target=neutral+cfg['action_scale']*action
        if time.monotonic()-last_pub>=.04:
            last_pub=time.monotonic(); w,x,y,z=data.qpos[3:7]; yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
            root=[float(data.qpos[0]),float(data.qpos[1]),0.,0.,0.,math.sin(yaw/2),math.cos(yaw/2)]
            vx,vy=map(float,data.qvel[:2]); vel=[math.cos(yaw)*vx+math.sin(yaw)*vy,-math.sin(yaw)*vx+math.cos(yaw)*vy,float(data.qvel[5])]
            if fault:vel=[0.,0.,0.]
            if np.isfinite(data.qpos).all():
                msg=dict(stamp=epoch+data.time,root=root,poses=[pose(data.geom_xpos[i],data.geom_xmat[i]) for i in ids],vel=vel,fault=fault,lag=max(0.,clock-epoch-data.time))
                sock.sendto(json.dumps(msg).encode(),('127.0.0.1',17532))
        time.sleep(.002)

if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('--export',action='store_true');args=a.parse_args()
    m,d,c,n,arm,ids,b=load()
    if args.export:export(m,d,ids)
    else:run(m,d,c,n,arm,ids,b)
