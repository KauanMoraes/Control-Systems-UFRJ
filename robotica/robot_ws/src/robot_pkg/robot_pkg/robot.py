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
        self.declare_parameter('urdf_path', 'src/robot_pkg/robot_pkg/robot.urdf')
        self.declare_parameter('base_link', 'deposition_link')
        self.declare_parameter('tip_link', 'tcp_link')

        # # self.chain = None
        # self.joint_names = []
        # # self.fk_solver = None
        # # self.jac_solver = None

        self.create_subscription(String, 'urdfpath_topic', self.construir_robo_callback, 10)
        self.get_logger().info('RobotNode iniciado. Aguardando URDF via parâmetro ou "urdfpath_topic"...')

        urdf_param = self.get_parameter('urdf_path').get_parameter_value().string_value
        if urdf_param:
            self.carregar_e_testar_urdf(urdf_param)
            
    def obter_caminho_links(self, robot: urdf_parser.URDF, start_link: str, end_link: str) -> list[str]:
        """Retorna a sequência ordenada de links entre quaisquer dois links da árvore URDF."""
        ancestrais_start = [start_link]
        atual = start_link
        while atual in robot.parent_map:
            atual = robot.parent_map[atual][1]
            ancestrais_start.append(atual)

        ancestrais_end = [end_link]
        atual = end_link
        while atual in robot.parent_map:
            atual = robot.parent_map[atual][1]
            ancestrais_end.append(atual)

        set_start = set(ancestrais_start)
        lca = next((lnk for lnk in ancestrais_end if lnk in set_start), None)
        if lca is None:
            raise ValueError(f'Os links "{start_link}" e "{end_link}" não pertencem à mesma árvore URDF.')

        # Trecho que sobe de start_link até o LCA + trecho que desce do LCA até end_link
        subida = list(reversed(robot.get_chain(lca, start_link, joints=False, links=True)))
        descida = robot.get_chain(lca, end_link, joints=False, links=True)
        return subida + descida[1:]

    def construir_chain_kdl(self, robot: urdf_parser.URDF, base_link: str, tip_link: str) -> PyKDL.Chain:
        chain = PyKDL.Chain()
        self.joint_names = []

        links_caminho = self.obter_caminho_links(robot, base_link, tip_link)

        for i in range(len(links_caminho) - 1):
            curr_link = links_caminho[i]
            next_link = links_caminho[i + 1]

            # Verifica se o passo desce (parent -> child) ou sobe (child -> parent) na árvore URDF
            if next_link in robot.parent_map and robot.parent_map[next_link][1] == curr_link: #se curr_link é pai
                joint_name = robot.parent_map[next_link][0]
                reverse = False
            elif curr_link in robot.parent_map and robot.parent_map[curr_link][1] == next_link:
                joint_name = robot.parent_map[curr_link][0]
                reverse = True
            else:
                raise RuntimeError(f'Não foi possível conectar "{curr_link}" a "{next_link}" no URDF.')

            joint = robot.joint_map[joint_name]
            xyz = joint.origin.xyz if (joint.origin and joint.origin.xyz is not None) else [0.0, 0.0, 0.0]
            rpy = joint.origin.rpy if (joint.origin and joint.origin.rpy is not None) else [0.0, 0.0, 0.0]
            transformh = PyKDL.Frame(PyKDL.Rotation.RPY(*rpy), PyKDL.Vector(*xyz))
            eixo_local = PyKDL.Vector(*(joint.axis if joint.axis is not None else [1.0, 0.0, 0.0]))

            if not reverse:
                # Sentido normal: parent -> child
                f_tip = transformh
                origem_junta = transformh.p
                eixo_junta = transformh.M * eixo_local
            else:
                # Sentido inverso: child -> parent => T_C_P(q) = Rot(-a_local, q) * F0^{-1}
                f_tip = transformh.Inverse()
                origem_junta = PyKDL.Vector(0.0, 0.0, 0.0)
                eixo_junta = -eixo_local

            if joint.type in ('revolute', 'continuous'):
                kdl_joint = PyKDL.Joint(joint.name, origem_junta, eixo_junta, PyKDL.Joint.RotAxis)
                self.joint_names.append(joint.name)
            elif joint.type == 'prismatic':
                kdl_joint = PyKDL.Joint(joint.name, origem_junta, eixo_junta, PyKDL.Joint.TransAxis)
                self.joint_names.append(joint.name)
            else:
                kdl_joint = PyKDL.Joint(joint.name)

            chain.addSegment(PyKDL.Segment(next_link, kdl_joint, f_tip))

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

    def compute_kinematic_control(
        self,
        q_vec: np.ndarray,
        frame_desejado: PyKDL.Frame,
        xdot_d: np.ndarray,
        K: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Calcula u = J(q)^dagger * (xdot_d + K * e) no espaço de 8 juntas."""
        frame_atual = self.compute_fk(q_vec)
        # Erro 6D [dx, dy, dz, rx, ry, rz] expresso em deposition_link (mesmo frame do Jacobiano)
        twist_erro = PyKDL.diff(frame_atual, frame_desejado)
        erro = np.array([
            twist_erro.vel[0], twist_erro.vel[1], twist_erro.vel[2],
            twist_erro.rot[0], twist_erro.rot[1], twist_erro.rot[2],
        ])

        J = self.compute_jacobian(q_vec)      # (6 x 8)
        J_pinv = np.linalg.pinv(J)            # (8 x 6)
        u = J_pinv @ (xdot_d + K @ erro)      # (8,)
        return u, erro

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
        self.get_logger().info(
            f'Chain "{base_link}" -> "{tip_link}": {self.chain.getNrOfSegments()} segmentos, '
            f'{n_juntas} juntas móveis.'
        )
        self.get_logger().info(f'Ordem das juntas no vetor q (8D): {self.joint_names}')

        # Teste 1: q = 0 (8 juntas)
        q_zero = np.zeros(n_juntas)
        pose_zero = self.compute_fk(q_zero)
        self.get_logger().info(
            f'[q=0] Posição TCP em F_de (m): '
            f'[{pose_zero.p[0]:.4f}, {pose_zero.p[1]:.4f}, {pose_zero.p[2]:.4f}]'
        )

        # Teste 2: Jacobiano (6x8), Pseudoinversa (8x6) e lei de controle para o Waypoint 1
        q_teste = np.array([0.0, 0.0, 0.0, -0.5, 0.5, 0.0, 0.5, 0.0])
        J = self.compute_jacobian(q_teste)
        J_pinv = np.linalg.pinv(J)

        # Waypoint 1 do PDF: p_dt = [0.04, 0, 0], roll=pi, pitch=0, yaw=pi/2
        frame_wp1 = PyKDL.Frame(
            PyKDL.Rotation.RPY(np.pi, 0.0, np.pi / 2.0),
            PyKDL.Vector(0.04, 0.0, 0.0),
        )
        K = np.diag([0.5, 0.5, 0.5, 0.5, 0.5, 0.5])
        u, erro = self.compute_kinematic_control(q_teste, frame_wp1, np.zeros(6), K)

        self.get_logger().info(f'Shape J: {J.shape} | Posto: {np.linalg.matrix_rank(J)} | Shape J_pinv: {J_pinv.shape}')
        self.get_logger().info(f'Erro até WP1: {np.round(erro, 4).tolist()}')
        self.get_logger().info(f'Comando u (8D rad/s): {np.round(u, 4).tolist()}')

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