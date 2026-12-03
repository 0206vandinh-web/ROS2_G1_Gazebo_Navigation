#!/usr/bin/env python3
"""Sequential ten waypoint patrol; aborts at first failed goal instead of silently skipping."""
import math, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Odometry

POINTS=[(6,0),(10,0),(10,8),(0,9),(-10,8),(-10,0),(-10,-7),(0,-9),(10,-7),(0,0)]

def main():
    rclpy.init();n=Node('g1_walk_patrol');client=ActionClient(n,NavigateToPose,'/navigate_to_pose');last=[0.];handle=None
    n.create_subscription(Odometry,'/odom',lambda m:last.__setitem__(0,time.monotonic()),10)
    try:
        if not client.wait_for_server(timeout_sec=20):raise RuntimeError('Nav2 action unavailable')
        end=time.monotonic()+8
        while time.monotonic()<end and not last[0]:rclpy.spin_once(n,timeout_sec=.2)
        if not last[0]:raise RuntimeError('No MuJoCo odometry')
        for i,(x,y) in enumerate(POINTS,1):
            goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.pose.position.x=float(x);goal.pose.pose.position.y=float(y);goal.pose.pose.orientation.w=1.
            print(f'GOAL {i}/{len(POINTS)} ({x},{y})',flush=True)
            f=client.send_goal_async(goal);rclpy.spin_until_future_complete(n,f,timeout_sec=15)
            if not f.done() or not f.result().accepted:raise RuntimeError('Goal rejected or unavailable')
            handle=f.result();r=handle.get_result_async();deadline=time.monotonic()+900
            while not r.done():
                rclpy.spin_once(n,timeout_sec=.2)
                if time.monotonic()-last[0]>5 or time.monotonic()>deadline:raise RuntimeError('Odometry stopped or waypoint timeout')
            status=r.result().status;handle=None
            if status!=GoalStatus.STATUS_SUCCEEDED:raise RuntimeError(f'Waypoint {i} failed status={status}')
            print(f'ARRIVED {i}/{len(POINTS)}',flush=True)
        print('PASS: all 10 goals succeeded',flush=True)
    except (KeyboardInterrupt,RuntimeError) as e:
        print('STOP:',e,flush=True)
        if handle is not None:
            f=handle.cancel_goal_async();rclpy.spin_until_future_complete(n,f,timeout_sec=3)
        return 1
    finally:n.destroy_node();rclpy.try_shutdown()
    return 0
if __name__=='__main__':raise SystemExit(main())
