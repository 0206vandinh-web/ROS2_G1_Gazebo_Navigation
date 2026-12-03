#!/usr/bin/env python3
"""Simulation only: command watchdog, shader-free RViz map, and Gazebo path dots."""
import math, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Twist, Point
from nav_msgs.msg import OccupancyGrid, Path
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from gazebo_msgs.srv import SpawnEntity, DeleteEntity
from tf2_ros import Buffer, TransformListener
from scipy.spatial.transform import Rotation
import xml.etree.ElementTree as ET

class Bridge(Node):
    def __init__(self):
        super().__init__('g1_sim_visual_bridge')
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.vel=self.create_publisher(Twist,'/g1_sim/cmd_vel',10)
        self.create_subscription(Twist,'/cmd_vel',self.command,10)
        self.last=0.; self.cmd=Twist()
        self.map_pub=self.create_publisher(MarkerArray,'/g1_sim/map_markers',latched)
        self.create_subscription(OccupancyGrid,'/map',self.map_callback,latched)
        self.create_subscription(Path,'/plan',self.path_callback,10)
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self)
        self.spawn=self.create_client(SpawnEntity,'/spawn_entity'); self.delete=self.create_client(DeleteEntity,'/delete_entity')
        self.plan=None; self.plan_time=0.;self.previous=None;self.busy=False;self.exists=False
        self.create_timer(.05,self.tick);self.create_timer(2.,self.draw_path)
    def command(self,msg):
        a=[msg.linear.x,msg.linear.y,msg.angular.z]
        if not all(map(math.isfinite,a)):self.cmd=Twist();self.last=0.;return
        self.cmd=Twist();self.cmd.linear.x=max(-.3,min(.65,a[0]));self.cmd.linear.y=max(-.3,min(.3,a[1]));self.cmd.angular.z=max(-.8,min(.8,a[2]));self.last=time.monotonic()
    def tick(self):self.vel.publish(self.cmd if time.monotonic()-self.last<.5 else Twist())
    def map_callback(self,msg):
        w,h=msg.info.width,msg.info.height; r=msg.info.resolution
        if not w or not h:return
        a=np.asarray(msg.data,dtype=np.int16).reshape(h,w); stride=max(1,math.ceil(.15/r)); out=MarkerArray()
        q=msg.info.origin.orientation; rot=Rotation.from_quat([q.x,q.y,q.z,q.w]); o=msg.info.origin.position
        # Block aggregate: occupied wins; unknown cells never shown as free.
        pad=np.full((math.ceil(h/stride)*stride,math.ceil(w/stride)*stride),-1,dtype=np.int16);pad[:h,:w]=a
        blocks=pad.reshape(pad.shape[0]//stride,stride,pad.shape[1]//stride,stride)
        occ=(blocks>=65).any(axis=(1,3)); free=(blocks==0).all(axis=(1,3))
        for i,(mask,col,z) in enumerate([(free,(.78,.82,.85,1.),-.035),(occ,(.13,.18,.23,1.),.015)]):
            m=Marker();m.header.frame_id=msg.header.frame_id or 'map';m.ns='grid';m.id=i;m.type=Marker.CUBE_LIST;m.action=Marker.ADD;m.pose.orientation.w=1.;m.scale.x=m.scale.y=r*stride;m.scale.z=.025;m.color=ColorRGBA(r=col[0],g=col[1],b=col[2],a=col[3]);
            iy,ix=np.where(mask)
            if len(ix):
                xyz=rot.apply(np.c_[(ix+.5)*r*stride,(iy+.5)*r*stride,np.zeros(len(ix))]);m.points=[Point(x=float(x+o.x),y=float(y+o.y),z=float(zz+o.z+z)) for x,y,zz in xyz]
            if not m.points:m.action=Marker.DELETE
            out.markers.append(m)
        self.map_pub.publish(out)
    def path_callback(self,msg):self.plan=msg;self.plan_time=time.monotonic()
    def draw_path(self):
        if self.busy or not self.spawn.service_is_ready() or not self.delete.service_is_ready():return
        if self.plan is None or time.monotonic()-self.plan_time>12 or not self.plan.poses:
            if self.exists:
                self.busy=True;req=DeleteEntity.Request();req.name='g1_planned_path';self.delete.call_async(req).add_done_callback(self.clear_done)
            return
        try:
            tf=self.tf.lookup_transform('odom',self.plan.header.frame_id or 'map',Time()).transform
        except Exception:return
        q=tf.rotation;rot=Rotation.from_quat([q.x,q.y,q.z,q.w]);t=tf.translation
        pts=[]
        for p in self.plan.poses:
            v=p.pose.position;x,y,_=rot.apply([v.x,v.y,v.z]);x+=t.x;y+=t.y
            if not pts or math.hypot(x-pts[-1][0],y-pts[-1][1])>=.30:pts.append((x,y))
        if not pts:return
        sig=tuple((round(x,1),round(y,1)) for x,y in pts)
        if sig==self.previous and self.exists:return
        self.previous=sig;self.busy=True
        root=ET.Element('sdf',version='1.6');model=ET.SubElement(root,'model',name='g1_planned_path');ET.SubElement(model,'static').text='true';link=ET.SubElement(model,'link',name='dots')
        for i,(x,y) in enumerate(pts):
            v=ET.SubElement(link,'visual',name=f'p{i}');ET.SubElement(v,'pose').text=f'{x} {y} .045 0 0 0';g=ET.SubElement(ET.SubElement(v,'geometry'),'sphere');ET.SubElement(g,'radius').text='.065' if i<len(pts)-1 else '.15';m=ET.SubElement(v,'material');ET.SubElement(m,'ambient').text='0.05 1 .2 1';ET.SubElement(m,'diffuse').text='0.05 1 .2 1';ET.SubElement(m,'emissive').text='0.02 .6 .08 1'
        req=SpawnEntity.Request();req.name='g1_planned_path';req.xml=ET.tostring(root,encoding='unicode');req.initial_pose.orientation.w=1.;req.reference_frame='world'
        def launch(_=None):
            self.exists=False;self.spawn.call_async(req).add_done_callback(self.spawn_done)
        if self.exists:
            d=DeleteEntity.Request();d.name=req.name;self.delete.call_async(d).add_done_callback(launch)
        else:launch()
    def clear_done(self,f):self.exists=False;self.busy=False;self.previous=None
    def spawn_done(self,f):
        try:self.exists=f.result().success
        except Exception:self.exists=False
        self.busy=False

def main():
    rclpy.init();n=Bridge()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        n.vel.publish(Twist());n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
