import math
import xml.etree.ElementTree as ET
import numpy as np
import PyKDL
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped


class TrajectoryNode(Node):
    def __init__(self):
        super().__init__('trajectory_node')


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
        l_times=[2.2]+4*[0.7,2.2]
        self.traj_times = np.array([2.2]+4*[0.7,2.2])

        # Parâmetros do perfil trapezoidal
        self.v_c = 0.02  # Velocidade de cruzeiro (m/s)
        self.a_c = 0.10  # Aceleração (m/s^2)
        self.t_c = 0.20  # Tempo de rampa (s)

        # Publicadores de pose desejada (x_d) e velocidade desejada (\dot{x}_d) em F_{ab}
        self.pose_pub_ = self.create_publisher(PoseStamped, '/desired_pose', 10)
        self.twist_pub_ = self.create_publisher(TwistStamped, '/desired_twist', 10)

        self.dt = 0.01  # 100 Hz
        self.start_time = self.get_clock().now()
        self.finished_logged = False
        self.create_timer(self.dt, self.publish_trajectory)

    def move_direita(self, p0: np.ndarray) -> np.ndarray:
        """Move o TCP para a direita (eixo y de F_{de}) em 0.01 m."""
        return p0 + np.array([0.0, 0.01, 0.0])

    def _eval_trapezoidal(self, seg: dict, tau: float) -> tuple[float, float]:
        """Calcula deslocamento s(tau) e velocidade escalar ds(tau) analiticamente."""
        L = seg['length']
        T = seg['duration']
        if L < 1e-9 or tau <= 0.0:
            return 0.0, 0.0
        if tau >= T:
            return L, 0.0

        d_ramp = self.v_c * self.t_c
        if L >= d_ramp:
            t_cruise = T - 2.0 * self.t_c
            if tau < self.t_c:
                s = 0.5 * self.a_c * (tau ** 2)
                ds = self.a_c * tau
            elif tau < self.t_c + t_cruise:
                s = 0.5 * self.a_c * (self.t_c ** 2) + self.v_c * (tau - self.t_c)
                ds = self.v_c
            else:
                dt_rem = T - tau
                s = L - 0.5 * self.a_c * (dt_rem ** 2)
                ds = self.a_c * dt_rem
        else:
            t_peak = 0.5 * T
            if tau < t_peak:
                s = 0.5 * self.a_c * (tau ** 2)
                ds = self.a_c * tau
            else:
                dt_rem = T - tau
                s = L - 0.5 * self.a_c * (dt_rem ** 2)
                ds = self.a_c * dt_rem

        return s, ds
    

    def compute_trajectory_segments(self, t_seg:float):
        self.timems = (self.get_clock().now()-self.start_time).nanoseconds * 1e-6
        t_seg = self.timems%2900
        if t_seg > 2200: t_seg = t_seg%2200
        if t_seg <= self.t_c:
            vel = self.a_c * self.t_c
        elif t_seg >= seg.duration - self.t_c:
            vel = self.a_c * (seg.duration - t_seg)
        else:
            vel = self.v_c


    def publish_trajectory(self):
        now = self.get_clock().now()
        t = (now - self.start_time).nanoseconds * 1e-9

        # 1. Avalia posição e velocidade linear no referencial de deposição F_{de}
        if t >= self.total_duration:
            p_de = self.waypoints_de[-1]
            v_de = np.zeros(3)
            if not self.finished_logged:
                self.get_logger().info('Trajetória concluída no Waypoint 10 (velocidade nula).')
                self.finished_logged = True
        else:
            seg = next(s for s in self.segments if s['t_start'] <= t < s['t_end'])
            tau = t - seg['t_start']
            s, ds = self._eval_trapezoidal(seg, tau)
            p_de = seg['p0'] + s * seg['dir']
            v_de = ds * seg['dir']

        # 2. Transforma x_d e \dot{x}_d de F_{de} para a base do manipulador F_{ab}
        p_ab = self.T_ab_de * PyKDL.Vector(*p_de)
        v_ab = self.T_ab_de.M * PyKDL.Vector(*v_de)
        R_ab_t = self.T_ab_de.M * self.R_de_t
        qx, qy, qz, qw = R_ab_t.GetQuaternion()

        stamp = now.to_msg()

        # 3. Publica PoseStamped (/desired_pose)
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = self.base_frame
        pose_msg.pose.position.x = p_ab.x()
        pose_msg.pose.position.y = p_ab.y()
        pose_msg.pose.position.z = p_ab.z()
        pose_msg.pose.orientation.x = qx
        pose_msg.pose.orientation.y = qy
        pose_msg.pose.orientation.z = qz
        pose_msg.pose.orientation.w = qw
        self.pose_pub_.publish(pose_msg)

        # 4. Publica TwistStamped (/desired_twist) — velocidade angular nula (orientação constante)
        twist_msg = TwistStamped()
        twist_msg.header.stamp = stamp
        twist_msg.header.frame_id = self.base_frame
        twist_msg.twist.linear.x = v_ab.x()
        twist_msg.twist.linear.y = v_ab.y()
        twist_msg.twist.linear.z = v_ab.z()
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