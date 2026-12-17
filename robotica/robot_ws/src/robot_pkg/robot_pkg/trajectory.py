from scipy.spatial.transform import Rotation  
import xml.etree.ElementTree as ET
import numpy as np
import PyKDL
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped


class Segmento():
    def __init__(self, numero:int, wi:np.ndarray, wf: np.ndarray):
        self.numero = numero
        self.dist= wf-wi
        self.tc= 0.200
        if self.dist[0]==0:
            self.type = "dir"
            self.duration = 0.7
            self.vc = np.array([0,0.02,0])
            self.ac = np.array([0,0.1,0])
        elif self.dist[0]==0.08:
            self.type = "cima"
            self.duration = 4.2
            self.vc = np.array([0.02,0,0])
            self.ac = np.array([0.1,0,0])
        else: 
            self.type = "baixo"
            self.duration = 4.2
            self.vc = np.array([-0.02,0,0])
            self.ac = np.array([-0.1,0,0])
        

class TrajectoryNode(Node):
    def __init__(self):
        super().__init__('trajectory_node')

        self.vel = None
        self.pos = None
        # Waypoints da trajetória zigue-zague expressos em F_{de} (em metros)
        self.waypoints_de = np.array([
            [ 0.04, 0.00, 0.0],  # Waypoint 1
            [-0.04, 0.00, 0.0],  # Waypoint 2
            [-0.04, 0.01, 0.0],  # Waypoint 3
            [ 0.04, 0.01, 0.0],  # Waypoint 4
            [ 0.04, 0.02, 0.0],  # Waypoint 5
            [-0.04, 0.02, 0.0],  # Waypoint 6
            [-0.04, 0.03, 0.0],  # Waypoint 7
            [ 0.04, 0.03, 0.0],  # Waypoint 8
            [ 0.04, 0.04, 0.0],  # Waypoint 9
            [-0.04, 0.04, 0.0],  # Waypoint 10
        ], dtype=float)
        self.l_segs=[]
        for i in range(1,len(self.waypoints_de)):
            self.l_segs.append(Segmento(i-1,self.waypoints_de[i-1],self.waypoints_de[i]))
        self.seg : Segmento = self.l_segs[0] 

        # Publicadores de pose desejada (x_d) e velocidade desejada (\dot{x}_d) em F_{ab}
        self.pose_pub_ = self.create_publisher(PoseStamped, '/desired_pose', 10)
        self.twist_pub_ = self.create_publisher(TwistStamped, '/desired_twist', 10)

        self.dt = 0.01  # 100 Hz
        self.start_time = self.get_clock().now().nanoseconds * 1e-9
        self.t_start_seg = self.start_time
        self.finished_logged = False
        self.create_timer(self.dt, self.publish_trajectory)

    def mudar_seg(self):
        self.get_logger().info(f"Troca de Segmento t = {self.get_clock().now().nanoseconds}")
        if self.seg.numero+1==len(self.l_segs):
            self.get_logger().info(f"Trajeto finalizou")
            self.finished_logged=True
            self.vel = np.zeros(3)
        self.seg = self.l_segs[self.seg.numero+1]
        self.t_start_seg = self.get_clock().now().nanoseconds*1e-9
    

    def eval_trapezoidal(self):
        if self.finished_logged: 
            return
        self.time_seg = (self.get_clock().now().nanoseconds * 1e-9-self.t_start_seg)
        self.pos= self.waypoints_de[self.seg.numero]
        if self.time_seg <= self.seg.tc:
            self.vel = self.seg.ac * self.seg.tc
            self.pos+= self.time_seg**2*self.seg.ac/2
        elif self.time_seg >= self.seg.duration - self.seg.tc:
            self.vel = self.seg.ac * (self.seg.duration - self.seg.tc)
            self.pos+= self.seg.dist - np.abs(self.seg.ac)*(self.seg.duration-self.time_seg)**2/2
        else:
            self.vel = self.seg.vc
            self.pos+= self.time_seg**2*self.seg.ac/2 + self.seg.vc * (self.time_seg-self.seg.tc)


    def publish_trajectory(self):
        if self.finished_logged:
            self.get_logger().info('Trajetória concluída no Waypoint 10 (velocidade nula).', throttle_duration_sec=2.0)
            return    
        self.eval_trapezoidal()

        r = Rotation.from_euler("xyz",[np.pi,0,np.pi/2])
        qx,qy,qz,qw = r.as_quat()

        now = self.get_clock().now()
        stamp = now.to_msg()

        # 3. Publica PoseStamped (/desired_pose)
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = "frame_de"
        pose_msg.pose.position.x = self.pos[0]
        pose_msg.pose.position.y = self.pos[1]
        pose_msg.pose.position.z = self.pos[2]
        pose_msg.pose.orientation.x = qx
        pose_msg.pose.orientation.y = qy
        pose_msg.pose.orientation.z = qz
        pose_msg.pose.orientation.w = qw
        self.pose_pub_.publish(pose_msg)

        # 4. Publica TwistStamped (/desired_twist) — velocidade angular nula (orientação constante)
        twist_msg = TwistStamped()
        twist_msg.header.stamp = stamp
        twist_msg.header.frame_id = "frame_de"
        twist_msg.twist.linear.x = self.vel[0]
        twist_msg.twist.linear.y = self.vel[1]
        twist_msg.twist.linear.z = self.vel[2]
        twist_msg.twist.angular.x = 0.0
        twist_msg.twist.angular.y = 0.0
        twist_msg.twist.angular.z = 0.0
        self.twist_pub_.publish(twist_msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()