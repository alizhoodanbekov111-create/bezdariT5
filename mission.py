"""Public NavigateToPose action; actual motion is exclusively performed by Nav2.
The mission manager delegates final and online exploration goals to the Nav2 action.
"""
import math
import time
import threading
import copy
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, ActionClient, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from rclpy.duration import Duration
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from tf2_ros import Buffer, TransformListener, TransformException
from algorithms import yaw, rotation, map_options, wrap

class Mission(Node):
    def __init__(self):
        super().__init__('t5_mission')
        self.group=ReentrantCallbackGroup(); self.lock=threading.Lock(); self.active=False
        self.map=None; self.buffer=Buffer(); self.listener=TransformListener(self.buffer,self)
        self.declare_parameter('mission_timeout',900.)
        self.declare_parameter('frontier_clearance',.32)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid,'/map',self.map_cb,qos,callback_group=self.group)
        self.create_subscription(PoseWithCovarianceStamped,'/initialpose',self.initial,10,callback_group=self.group)
        self.client=ActionClient(self,NavigateToPose,'/navigate_to_pose_internal',callback_group=self.group)
        self.server=ActionServer(self,NavigateToPose,'/navigate_to_pose',execute_callback=self.execute,
            goal_callback=self.accept,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=self.group)

    def initial(self,m):
        p=m.pose.pose
        if math.hypot(p.position.x,p.position.y)>.05 or abs(yaw(p.orientation))>.1:
            self.get_logger().error('Unexpected nonzero initial pose; this T5 configuration assumes contract start (0,0,0).')
        else: self.get_logger().info('Judge initial pose agrees with map origin')

    def map_cb(self,m): self.map=m
    def now(self): return self.get_clock().now().nanoseconds*1e-9
    def accept(self,req):
        p=req.pose.pose
        if req.pose.header.frame_id!='map' or not all(math.isfinite(x) for x in (p.position.x,p.position.y,p.orientation.z,p.orientation.w)):
            return GoalResponse.REJECT
        with self.lock:
            if self.active: return GoalResponse.REJECT
            self.active=True
        return GoalResponse.ACCEPT

    def current(self):
        try: return self.buffer.lookup_transform('map','trunk',Time()).transform
        except TransformException: return None

    def feedback(self,gh,target,start):
        tf=self.current()
        if tf is None: return
        f=NavigateToPose.Feedback(); f.current_pose.header.frame_id='map'
        f.current_pose.header.stamp=self.get_clock().now().to_msg()
        p=f.current_pose.pose; p.position.x=tf.translation.x; p.position.y=tf.translation.y; p.position.z=tf.translation.z; p.orientation=tf.rotation
        f.distance_remaining=math.hypot(target.pose.position.x-p.position.x,target.pose.position.y-p.position.y)
        f.navigation_time=Duration(seconds=max(0.,self.now()-start)).to_msg()
        gh.publish_feedback(f)

    def delegate(self,pose,gh,deadline):
        g=NavigateToPose.Goal(); g.pose=copy.deepcopy(pose); g.pose.header.stamp=self.get_clock().now().to_msg()
        g.behavior_tree='/opt/go1/config/navigate.xml'
        fut=self.client.send_goal_async(g)
        canceled=False
        while rclpy.ok() and not fut.done():
            if gh.is_cancel_requested or self.now()>deadline: canceled=True
            time.sleep(.03)
        if not fut.done(): return False
        handle=fut.result()
        if not handle or not handle.accepted: return False
        result=handle.get_result_async()
        cancel_future=None
        # Await terminal state before delegating another goal, even after timeout.
        while rclpy.ok() and not result.done():
            if (canceled or gh.is_cancel_requested or self.now()>deadline) and cancel_future is None:
                canceled=True; cancel_future=handle.cancel_goal_async()
            self.feedback(gh,gh.request.pose,self.mission_start)
            time.sleep(.10)
        return result.done() and not canceled and result.result().status==GoalStatus.STATUS_SUCCEEDED

    def execute(self,gh):
        result=NavigateToPose.Result()
        try:
            self.mission_start=self.now()
            deadline=self.mission_start+self.get_parameter('mission_timeout').value
            target=gh.request.pose; visited=[]; failures=0; last_direct_failure=-1e9
            while rclpy.ok() and self.now()<deadline and not gh.is_cancel_requested:
                tf=self.current(); m=self.map
                if tf is None or m is None or not self.client.server_is_ready():
                    time.sleep(.1); continue
                if self.mission_start==0 and self.now()>0:
                    self.mission_start=self.now(); deadline=self.mission_start+self.get_parameter('mission_timeout').value
                self.feedback(gh,target,self.mission_start)
                res=m.info.resolution; o=m.info.origin; R=rotation(yaw(o.orientation)); origin=np.array([o.position.x,o.position.y])
                def cell(xy):
                    x,y=np.floor(R.T@(np.array(xy)-origin)/res).astype(int); return int(y),int(x)
                def world(rc): return origin+R@((np.array([rc[1],rc[0]])+.5)*res)
                xy=(tf.translation.x,tf.translation.y); goalxy=(target.pose.position.x,target.pose.position.y)
                start,end=cell(xy),cell(goalxy)
                grid=np.asarray(m.data,dtype=np.int16).reshape(m.info.height,m.info.width)
                # A margin of unknown cells exposes frontier at map bounds.
                pad=12; grid=np.pad(grid,pad,constant_values=-1)
                start=tuple(np.array(start)+pad); end=tuple(np.array(end)+pad)
                recent=[tuple(np.array(cell(p))+pad) for p in visited[-30:]]
                direct,opts=map_options(grid,res,start,end,self.get_parameter('frontier_clearance').value,recent)
                if direct and self.now()-last_direct_failure>20.:
                    self.get_logger().info('Goal reachable on online map; delegating final pose to Nav2')
                    ok=self.delegate(target,gh,min(deadline,self.now()+max(75.,math.hypot(goalxy[0]-xy[0],goalxy[1]-xy[1])/.07+35.)))
                    if ok:
                        tf=self.current()
                        if tf is not None and math.hypot(tf.translation.x-goalxy[0],tf.translation.y-goalxy[1])<=.30 and abs(wrap(yaw(tf.rotation)-yaw(target.pose.orientation)))<=.30:
                            gh.succeed(); return result
                    failures+=1; last_direct_failure=self.now()
                elif opts:
                    p=opts[0]; rc=np.array(p)-pad; wx,wy=world(rc)
                    # Face the nearest unknown region to observe beyond this frontier.
                    rr,cc=np.indices(grid.shape); near=(grid<0)&((rr-p[0])**2+(cc-p[1])**2<=(.65/res)**2)
                    ys,xs=np.where(near)
                    if len(xs):
                        ux,uy=world(np.array([ys.mean(),xs.mean()])-pad)
                        a=math.atan2(uy-wy,ux-wx)
                    else: a=math.atan2(wy-xy[1],wx-xy[0])
                    pose=PoseStamped(); pose.header.frame_id='map'; pose.pose.position.x=float(wx); pose.pose.position.y=float(wy)
                    pose.pose.orientation.z=math.sin(a/2); pose.pose.orientation.w=math.cos(a/2)
                    visited.append((wx,wy))
                    self.get_logger().info(f'Exploring live frontier ({wx:.2f},{wy:.2f}) via Nav2')
                    ok=self.delegate(pose,gh,min(deadline,self.now()+75.))
                    failures=0 if ok else failures+1
                elif direct:
                    time.sleep(.3); continue
                else:
                    # No admissible frontier at this instant: wait for map update.
                    time.sleep(.3); continue
                if failures>=12: break
                time.sleep(.15)
            if gh.is_cancel_requested: gh.canceled()
            else: gh.abort()
            return result
        except Exception as e:
            self.get_logger().error(f'Mission failed: {e}')
            if gh.is_active: gh.abort()
            return result
        finally:
            with self.lock: self.active=False


def main():
    rclpy.init(); n=Mission(); ex=MultiThreadedExecutor(num_threads=4); ex.add_node(n)
    try: ex.spin()
    except KeyboardInterrupt: pass
    finally: ex.shutdown(); n.destroy_node(); rclpy.try_shutdown()

if __name__=='__main__': main()
