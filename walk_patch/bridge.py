#!/usr/bin/env python3
"""ROS Humble bridge. Gazebo clock is master; odom comes from MuJoCo, never cmd_vel integration."""
import json, math, socket, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Pose, PoseArray, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock as ClockMsg
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster
from builtin_interfaces.msg import Time


def pose(a):
    p=Pose();p.position.x,p.position.y,p.position.z=map(float,a[:3]);p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=map(float,a[3:]);return p

def stamp(t):
    ns=max(0,round(t*1e9));return Time(sec=ns//1000000000,nanosec=ns%1000000000)

class Bridge(Node):
    def __init__(self):
        super().__init__('g1_walk_bridge');self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);self.sock.bind(('127.0.0.1',17532));self.sock.setblocking(False)
        self.manifest=json.loads((Path(__file__).parent/'manifest.json').read_text());self.clock=None;self.cmd=[0.,0.,0.];self.cmd_time=0.;self.last_warn=0.;self.last_fault='';self.last_state=0.;self.last_stamp=-1.
        self.create_subscription(ClockMsg,'/clock',self.on_clock,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Twist,'/g1_sim/cmd_vel',self.on_cmd,10)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.poses=self.create_publisher(PoseArray,'/g1_walk/poses',qos);self.markers=self.create_publisher(MarkerArray,'/g1_walk/body',qos)
        self.odom=self.create_publisher(Odometry,'/odom',10);self.tf=TransformBroadcaster(self)
        self.create_timer(.02,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
    def on_clock(self,m):self.clock=m.clock.sec+m.clock.nanosec*1e-9
    def on_cmd(self,m):self.cmd=[m.linear.x,m.linear.y,m.angular.z];self.cmd_time=time.monotonic()
    def tick(self):
        now=time.monotonic()
        if self.clock is not None:
            cmd=self.cmd if now-self.cmd_time<.5 and not self.last_fault else [0.,0.,0.]
            self.sock.sendto(json.dumps(dict(clock=self.clock,cmd=cmd)).encode(),('127.0.0.1',17531))
        s=None
        try:
            while True:
                b,_=self.sock.recvfrom(65535);s=json.loads(b)
        except BlockingIOError:pass
        if s is None:
            if self.clock is not None and now-self.last_state>3 and now-self.last_warn>5:self.get_logger().warning('No MuJoCo state received; check engine log');self.last_warn=now
            return
        if len(s['poses'])!=len(self.manifest):return
        self.last_state=now
        if s['fault'] and s['fault']!=self.last_fault:self.get_logger().error('MuJoCo stopped: '+s['fault']);self.last_fault=s['fault']
        if s['lag']>.3 and now-self.last_warn>5:self.get_logger().warning(f"MuJoCo behind Gazebo clock: {s['lag']:.2f}s");self.last_warn=now
        if not all(math.isfinite(x) for x in s['root']+s['vel']+[v for a in s['poses'] for v in a]):return
        # Do not restamp a stopped/fallen robot with fake current time.
        st=stamp(s['stamp']);p=pose(s['root']);arr=PoseArray();arr.header.frame_id='odom';arr.header.stamp=st;arr.poses=[p]+[pose(a) for a in s['poses']];self.poses.publish(arr)
        ma=MarkerArray()
        for i,(g,pp) in enumerate(zip(self.manifest,arr.poses[1:])):
            m=Marker();m.header=arr.header;m.ns='g1_walk';m.id=i;m.type=Marker.MESH_RESOURCE;m.action=Marker.ADD;m.pose=pp;m.scale.x=m.scale.y=m.scale.z=1.;m.color.r,m.color.g,m.color.b,m.color.a=map(float,g['rgba']);m.mesh_resource=g['uri'];m.mesh_use_embedded_materials=False;ma.markers.append(m)
        self.markers.publish(ma)
        if s['stamp']<=self.last_stamp:return
        self.last_stamp=s['stamp'];o=Odometry();o.header=arr.header;o.child_frame_id='base_link';o.pose.pose=p;o.twist.twist.linear.x,o.twist.twist.linear.y,o.twist.twist.angular.z=map(float,s['vel']);self.odom.publish(o)
        t=TransformStamped();t.header=arr.header;t.child_frame_id='base_link';t.transform.translation.x=p.position.x;t.transform.translation.y=p.position.y;t.transform.translation.z=p.position.z;t.transform.rotation=p.orientation;self.tf.sendTransform(t)

def main():
    rclpy.init();n=Bridge()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.sock.close();n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
