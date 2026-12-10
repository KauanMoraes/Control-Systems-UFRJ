import math
import xml.etree.ElementTree as ET
import numpy as np
import PyKDL
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped


def urdf_to_kdl_chain(urdf_path: str, base_link: str, tip_link: str) -> PyKDL.Chain:
    """Extrai uma cadeia cinemática PyKDL a partir do arquivo URDF."""
    root = ET.parse(urdf_path).getroot()
    child_to_joint = {
        j.find("child").attrib["link"]: j for j in root.findall("joint")
    }

    joints_ordered = []
    curr = tip_link
    while curr != base_link:
        if curr not in child_to_joint:
            raise ValueError(f"Caminho não encontrado entre '{base_link}' e '{tip_link}'.")
        jnt = child_to_joint[curr]
        joints_ordered.append(jnt)
        curr = jnt.find("parent").attrib["link"]

    joints_ordered.reverse()

    chain = PyKDL.Chain()
    for jnt in joints_ordered:
        name = jnt.attrib["name"]
        jtype = jnt.attrib["type"]
        origin_el = jnt.find("origin")
        xyz = [float(v) for v in origin_el.attrib.get("xyz", "0 0 0").split()] if origin_el is not None else [0.0, 0.0, 0.0]
        rpy = [float(v) for v in origin_el.attrib.get("rpy", "0 0 0").split()] if origin_el is not None else [0.0, 0.0, 0.0]

        pos = PyKDL.Vector(*xyz)
        rot = PyKDL.Rotation.RPY(*rpy)
        f_parent_jnt = PyKDL.Frame(rot, pos)

        axis_el = jnt.find("axis")
        ax = [float(v) for v in axis_el.attrib.get("xyz", "1 0 0").split()] if axis_el is not None else [1.0, 0.0, 0.0]
        axis_in_parent = rot * PyKDL.Vector(*ax)

        if jtype in ("revolute", "continuous"):
            kdl_joint = PyKDL.Joint(name, pos, axis_in_parent, PyKDL.Joint.RotAxis)
            f_tip = PyKDL.Frame(rot)
        elif jtype == "prismatic":
            kdl_joint = PyKDL.Joint(name, pos, axis_in_parent, PyKDL.Joint.TransAxis)
            f_tip = PyKDL.Frame(rot)
        else:
            kdl_joint = PyKDL.Joint(name, PyKDL.Joint.Fixed)
            f_tip = f_parent_jnt

        chain.addSegment(PyKDL.Segment(name, kdl_joint, f_tip))

    return chain


class TrajectoryNode(Node):
    def __init__(self):
        super().__init__('trajectory_node')

        # Parâmetros opcionais para ler T_{ab -> de} diretamente do URDF via KDL
        self.declare_parameter('urdf_path', '')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('deposition_frame', 'deposition_frame')

        self.base_frame = self.get_parameter('base_frame').value
        self.T_ab_de = self._compute_deposition_frame()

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

        # Orientação desejada constante de F_t em relação a F_{de}: roll=pi, pitch=0, yaw=pi/2
        self.R_de_t = PyKDL.Rotation.RPY(math.pi, 0.0, math.pi / 2.0)

        # Parâmetros do perfil trapezoidal
        self.v_c = 0.02  # Velocidade de cruzeiro (m/s)
        self.a_c = 0.10  # Aceleração (m/s^2)
        self.t_c = 0.20  # Tempo de rampa (s)

        self.segments = self._build_segments()
        self.total_duration = self.segments[-1]['t_end']

        # Publicadores de pose desejada (x_d) e velocidade desejada (\dot{x}_d) em F_{ab}
        self.pose_pub_ = self.create_publisher(PoseStamped, '/desired_pose', 10)
        self.twist_pub_ = self.create_publisher(TwistStamped, '/desired_twist', 10)

        self.dt = 0.01  # 100 Hz
        self.start_time = self.get_clock().now()
        self.finished_logged = False
        self.create_timer(self.dt, self.publish_trajectory)

        self.get_logger().info(
            f'Trajectory Node iniciado ({len(self.segments)} segmentos, '
            f'duração total: {self.total_duration:.2f} s).'
        )

    def _compute_deposition_frame(self) -> PyKDL.Frame:
        """Calcula a transformação homogênea T_{ab}^{de} (base do manipulador -> deposição)."""
        urdf_path = self.get_parameter('urdf_path').value
        dep_frame = self.get_parameter('deposition_frame').value

        if urdf_path:
            chain_de = urdf_to_kdl_chain(urdf_path, self.base_frame, dep_frame)
            fk_solver = PyKDL.ChainFkSolverPos_recursive(chain_de)
            q_table = PyKDL.JntArray(chain_de.getNrOfJoints())  # Juntas da mesa em 0 rad
            frame_de = PyKDL.Frame()
            fk_solver.JntToFk(q_table, frame_de)
            self.get_logger().info('Transformação F_{ab} -> F_{de} carregada via URDF/KDL.')
            return frame_de

        # Fallback analítico usando T_at (Item 2) e T_{l,de} (Item 3) com juntas da mesa em 0
        T_at = PyKDL.Frame(
            PyKDL.Rotation(-1.0, 0.0, 0.0,
                           0.0, -1.0, 0.0,
                           0.0,  0.0, 1.0),
            PyKDL.Vector(0.90, 0.00, -0.48)
        )
        T_l_de = PyKDL.Frame(PyKDL.Rotation.Identity(), PyKDL.Vector(0.0, 0.0, 0.10))
        self.get_logger().warn(
            'Parâmetro urdf_path vazio: usando T_at * T_{l,de} sem o offset interno entre elos da mesa.'
        )
        return T_at * T_l_de

    def _build_segments(self) -> list:
        """Pré-calcula durações e vetores unitários de cada segmento entre waypoints."""
        segments = []
        t_curr = 0.0
        d_ramp = self.v_c * self.t_c  # Distância mínima para atingir v_c (0.004 m)

        for i in range(len(self.waypoints_de) - 1):
            p0 = self.waypoints_de[i]
            p1 = self.waypoints_de[i + 1]
            diff = p1 - p0
            length = float(np.linalg.norm(diff))
            direction = diff / length if length > 1e-9 else np.zeros(3)

            if length >= d_ramp:
                t_cruise = (length - d_ramp) / self.v_c
                duration = 2.0 * self.t_c + t_cruise
            else:
                # Perfil triangular caso algum segmento seja menor que v_c * t_c
                t_peak = math.sqrt(length / self.a_c)
                duration = 2.0 * t_peak

            segments.append({
                'p0': p0,
                'p1': p1,
                'length': length,
                'dir': direction,
                't_start': t_curr,
                't_end': t_curr + duration,
                'duration': duration,
            })
            t_curr += duration

        return segments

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