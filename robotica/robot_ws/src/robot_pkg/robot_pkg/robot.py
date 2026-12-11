import os
import rclpy
from rclpy.node import Node
import numpy as np
import PyKDL
import urdf_parser_py.urdf as urdf_parser
from std_msgs.msg import String


class RobotNode(Node):
    def __init__(self):
        super().__init__('robot_node')
        self.declare_parameter('urdf_path', './src/robot_pkg/robot_pkg/robot.urdf')
        self.declare_parameter('base_link', 'base_link')
        self.declare_parameter('tip_link', 'flange')

        self.chain = None
        self.fk_solver = None
        self.jac_solver = None

        self.create_subscription(String, 'urdfpath_topic', self.construir_robo_callback, 10)
        self.get_logger().info('RobotNode iniciado. Aguardando URDF via parâmetro ou "urdfpath_topic"...')

        urdf_param = self.get_parameter('urdf_path').get_parameter_value().string_value
        if urdf_param:
            self.carregar_e_testar_urdf(urdf_param)

    def construir_chain_kdl(self, robot: urdf_parser.URDF, base_link: str, tip_link: str) -> PyKDL.Chain:
        chain = PyKDL.Chain()
        nomes_juntas = robot.get_chain(base_link, tip_link, joints=True, links=False, fixed=True)

        for nome in nomes_juntas:
            joint = robot.joint_map[nome]

            xyz = joint.origin.xyz if (joint.origin and joint.origin.xyz is not None) else [0.0, 0.0, 0.0]
            rpy = joint.origin.rpy if (joint.origin and joint.origin.rpy is not None) else [0.0, 0.0, 0.0]
            transformh = PyKDL.Frame(PyKDL.Rotation.RPY(*rpy), PyKDL.Vector(*xyz))

            eixo_local = PyKDL.Vector(*(joint.axis if joint.axis is not None else [1.0, 0.0, 0.0]))
            eixo = transformh.M * eixo_local

            if joint.type in ('revolute', 'continuous'):
                kdl_joint = PyKDL.Joint(joint.name, transformh.p, eixo, PyKDL.Joint.RotAxis)
            elif joint.type == 'prismatic':
                kdl_joint = PyKDL.Joint(joint.name, transformh.p, eixo, PyKDL.Joint.TransAxis)
            else:
                kdl_joint = PyKDL.Joint(joint.name)

            inercia = PyKDL.RigidBodyInertia()
            child_link = robot.link_map.get(joint.child)
            if child_link and child_link.inertial:
                ine = child_link.inertial
                massa = ine.mass if ine.mass else 0.0
                c_xyz = ine.origin.xyz if (ine.origin and ine.origin.xyz is not None) else [0.0, 0.0, 0.0]
                c_rpy = ine.origin.rpy if (ine.origin and ine.origin.rpy is not None) else [0.0, 0.0, 0.0]
                f_com = transformh * PyKDL.Frame(PyKDL.Rotation.RPY(*c_rpy), PyKDL.Vector(*c_xyz))
                rot_ine = (
                    PyKDL.RotationalInertia(
                        ine.inertia.ixx, ine.inertia.iyy, ine.inertia.izz,
                        ine.inertia.ixy, ine.inertia.ixz, ine.inertia.iyz,
                    )
                    if ine.inertia else PyKDL.RotationalInertia()
                )
                inercia = f_com * PyKDL.RigidBodyInertia(massa, PyKDL.Vector(), rot_ine)

            chain.addSegment(PyKDL.Segment(joint.child, kdl_joint, transformh, inercia))

        return chain

    def compute_fk(self, q_vec: np.ndarray) -> PyKDL.Frame:
        n = self.chain.getNrOfJoints()
        q_kdl = PyKDL.JntArray(n)
        for i in range(n):
            q_kdl[i] = float(q_vec[i])
        frame = PyKDL.Frame()
        self.fk_solver.JntToCart(q_kdl, frame)
        return frame

    def compute_jacobian(self, q_vec: np.ndarray) -> np.ndarray:
        n = self.chain.getNrOfJoints()
        q_kdl = PyKDL.JntArray(n)
        for i in range(n):
            q_kdl[i] = float(q_vec[i])
        jac_kdl = PyKDL.Jacobian(n)
        self.jac_solver.JntToJac(q_kdl, jac_kdl)
        return np.array([[jac_kdl[i, j] for j in range(n)] for i in range(6)])

    def compute_xdot(self, q_vec: np.ndarray, qdot_vec: np.ndarray) -> np.ndarray:
        J = self.compute_jacobian(q_vec)
        return J @ np.asarray(qdot_vec, dtype=float)

    def carregar_e_testar_urdf(self, urdf_path: str):
        if not os.path.isfile(urdf_path):
            self.get_logger().error(f'Arquivo URDF não encontrado: {urdf_path}')
            return

        base_link = self.get_parameter('base_link').get_parameter_value().string_value
        tip_link = self.get_parameter('tip_link').get_parameter_value().string_value

        robot = urdf_parser.URDF.from_xml_file(urdf_path)
        self.chain = self.construir_chain_kdl(robot, base_link, tip_link)
        self.fk_solver = PyKDL.ChainFkSolverPos_recursive(self.chain)
        self.jac_solver = PyKDL.ChainJntToJacSolver(self.chain)

        n_juntas = self.chain.getNrOfJoints()
        n_seg = self.chain.getNrOfSegments()
        self.get_logger().info(
            f'Chain "{base_link}" -> "{tip_link}" construída: {n_seg} segmentos, {n_juntas} juntas móveis.'
        )

        # Teste 1: Configuração zero (q = 0)
        q_zero = np.zeros(n_juntas)
        pose_zero = self.compute_fk(q_zero)
        self.get_logger().info(
            f'[Teste q=0] Posição TCP (m): [{pose_zero.p[0]:.4f}, {pose_zero.p[1]:.4f}, {pose_zero.p[2]:.4f}]'
        )

        # Teste 2: Configuração arbitrária + Jacobiano + Pseudoinversa
        q_teste = np.array([0.0, -0.5, 0.5, 0.0, 0.5, 0.0][:n_juntas])
        pose_teste = self.compute_fk(q_teste)
        J = self.compute_jacobian(q_teste)
        J_pinv = np.linalg.pinv(J)
        xdot_teste = self.compute_xdot(q_teste, np.full(n_juntas, 0.05))

        self.get_logger().info(
            f'[Teste q={q_teste.tolist()}] Posição TCP (m): [{pose_teste.p[0]:.4f}, {pose_teste.p[1]:.4f}, {pose_teste.p[2]:.4f}]'
        )
        self.get_logger().info(f'Shape Jacobiano: {J.shape} | Posto: {np.linalg.matrix_rank(J)} | J_pinv: {J_pinv.shape}')
        self.get_logger().info(f'xdot para qdot=0.05 rad/s: {np.round(xdot_teste, 4).tolist()}')

    def construir_robo_callback(self, msg: String):
        self.carregar_e_testar_urdf(msg.data.strip())


def main(args=None):
    rclpy.init(args=args)
    node = RobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()