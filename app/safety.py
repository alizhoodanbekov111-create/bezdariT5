"""Final cmd_vel gate: only forward Nav2 commands with fresh odom and scan.
Check a short swept footprint against current LiDAR points; never drive independently.
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener, TransformException
from algorithms import rotation, rotation3

class Gate(Node):
    def __init__(self):
        super().__init__('velocity_safety')
        self.buf=Buffer(); self.listener=TransformListener(self.buf,self)
        self.pub=self.create_publisher(Twist,'/cmd_vel',10)
        self.create_subscription(Twist,'/cmd_vel_nav',self.command,10)
        self.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',self.odom,10)
        self.cmd=Twist(); self.points=None; self.times={'cmd':-1e9,'scan':-1e9,'odom':-1e9}
        self.create_timer(.05,self.tick)

    def now(self): return self.get_clock().now().nanoseconds*1e-9
    def command(self,m): self.cmd=m; self.times['cmd']=self.now()
    def odom(self,m): self.times['odom']=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    def scan(self,m):
        try: t=self.buf.lookup_transform('trunk',m.header.frame_id,Time()).transform
        except TransformException: return
        r=np.array(m.ranges); a=m.angle_min+np.arange(len(r))*m.angle_increment
        valid=np.isfinite(r)&(r>max(.08,m.range_min))&(r<min(5.,m.range_max))
        p=np.column_stack((r[valid]*np.cos(a[valid]),r[valid]*np.sin(a[valid]),np.zeros(valid.sum())))
        self.points=(p@rotation3(t.rotation).T+np.array([t.translation.x,t.translation.y,t.translation.z]))[:,:2]
        # Drop points well inside body (possible self returns), not near footprint perimeter.
        self.points=self.points[~((abs(self.points[:,0])<.20)&(abs(self.points[:,1])<.12))]
        self.times['scan']=m.header.stamp.sec+m.header.stamp.nanosec*1e-9

    def tick(self):
        now=self.now(); stop=Twist()
        if self.points is None or any(now-self.times[k]>age or now-self.times[k]<-.1 for k,age in [('cmd',.45),('scan',.45),('odom',.6)]):
            self.pub.publish(stop); return
        v,w=self.cmd.linear.x,self.cmd.angular.z
        if not math.isfinite(v) or not math.isfinite(w): self.pub.publish(stop); return
        v=float(np.clip(v,0.,.28)); w=float(np.clip(w,-.75,.75))
        for t in np.linspace(.08,.50,6):
            a=w*t
            xy=np.array([v*t,0.]) if abs(w)<1e-6 else np.array([v*math.sin(a)/w,v*(1-math.cos(a))/w])
            q=(self.points-xy)@rotation(a)
            if np.any((np.abs(q[:,0])<.36)&(np.abs(q[:,1])<.245)):
                self.pub.publish(stop); return
        out=Twist(); out.linear.x=v; out.angular.z=w; self.pub.publish(out)

def main():
    rclpy.init(); n=Gate()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.pub.publish(Twist()); n.destroy_node(); rclpy.try_shutdown()

if __name__=='__main__': main()
