import rclpy
from rclpy.node import Node
import numpy as np
import PyKDL
import urdf_parser_py.urdf as urdf_parser
from std_msgs.msg import String

class RobotNode(Node):
    def __init__(self):
        super().__init__('robot_node')
        self.get_logger().info('Robot Node has been started.')
        self.create_subscription(String, "urdfpath_topic", self.construir_robo,10)

    def compute_jacobian(self, q):
        pass


    def construir_chain_kdl(self, robot: urdf_parser.URDF, base_link: str, tip_link: str) -> PyKDL.Chain:
        chain = PyKDL.Chain()
        nomes_juntas = robot.get_chain(base_link, tip_link, joints=True, links=False, fixed=True)

        for nome in nomes_juntas:
            joint = robot.joint_map[nome]
            
            # transformação parent -> joint (trata casos onde <origin> foi omitido no URDF)
            if (joint.origin and joint.origin.xyz and joint.origin.rpy):
                xyz = joint.origin.xyz 
                rpy = joint.origin.rpy
            else: raise ValueError(f"Joint {joint.name} does not have a valid origin.")
            transformh = PyKDL.Frame(PyKDL.Rotation.RPY(*rpy), PyKDL.Vector(*xyz))

            # Eixo da junta rotacionado para o frame do segmento          rpy = [float(v) for v in origin_el.attrib      rpy = [float(v) for v in origin_el.attrib  rpy = [float(v) for v in origin_el.attrib
            eixo_local = PyKDL.Vector(*(joint.axis if joint.axis else [1.0, 0.0, 0.0]))
            eixo = transformh.M * eixo_local

            if joint.type in ("revolute", "continuous"):
                kdl_joint = PyKDL.Joint(joint.name, transformh.p, eixo, PyKDL.Joint.RotAxis)
            elif joint.type == "prismatic":
                kdl_joint = PyKDL.Joint(joint.name, transformh.p, eixo, PyKDL.Joint.TransAxis)
            else:
                kdl_joint = PyKDL.Joint(joint.name)  # Junta fixa

            # Propriedades inerciais do link filho (necessárias apenas se for calcular dinâmica)
            inercia = PyKDL.RigidBodyInertia()
            child_link = robot.link_map.get(joint.child)
            if child_link and child_link.inertial:
                ine = child_link.inertial
                massa = ine.mass if ine.mass else 0.0
                c_xyz = ine.origin.xyz if (ine.origin and ine.origin.xyz) else [0.0, 0.0, 0.0]
                c_rpy = ine.origin.rpy if (ine.origin and ine.origin.rpy) else [0.0, 0.0, 0.0]
                f_com = transformh * PyKDL.Frame(PyKDL.Rotation.RPY(*c_rpy), PyKDL.Vector(*c_xyz))

                rot_ine = (
                    PyKDL.RotationalInertia(
                        ine.inertia.ixx, ine.inertia.iyy, ine.inertia.izz,
                        ine.inertia.ixy, ine.inertia.ixz, ine.inertia.iyz,
                    )
                    if ine.inertia
                    else PyKDL.RotationalInertia()
                )
                inercia = f_com * PyKDL.RigidBodyInertia(massa, PyKDL.Vector(), rot_ine)

            chain.addSegment(PyKDL.Segment(joint.child, kdl_joint, transformh, inercia))

        return chain

    def construir_robo(self, msg):
        urdf_path = msg.data
        robot = urdf_parser.URDF.from_xml_file(urdf_path)
        chain = self.construir_chain_kdl(robot, "base_link", "tool0")
        self.get_logger().info(f"Cadeia KDL pronta com {chain.getNrOfJoints()} juntas móveis.")



# Substitua pelos nomes exatos dos links no seu arquivo URDF
robot = urdf_parser.URDF.from_xml_file("/robot.urdf")
chain = robot.get_chain("base_link", "tcp_link")
n_juntas = chain.getNrOfJoints()

# 2. Instancia o solver do Jacobiano e aloca as estruturas de entrada/saída
jac_solver = PyKDL.ChainJntToJacSolver(chain)
q = PyKDL.JntArray(n_juntas)
jac_kdl = PyKDL.Jacobian(n_juntas)

# 3. Preenche o vetor de posição das juntas (em radianos)
thetas = [0.0, -0.5, 0.5, 0.0, 0.5, 0.0]
for i in range(n_juntas):
    q[i] = thetas[i]

# 4. Calcula J(theta) na configuração atual
jac_solver.JntToJac(q, jac_kdl)

# Converte PyKDL.Jacobian para matriz NumPy (6 x n_juntas)
J = np.array([[jac_kdl[i, j] for j in range(n_juntas)] for i in range(6)])

# Pseudoinversa J(theta)^† para a lei de controle cinemático
J_pinv = np.linalg.pinv(J)
def compute_xdot(self, q, qdot):
        # Implement the computation of xdot based on q and qdot
        xdot = np.zeros(6)  # Example: 3D velocity 
        J = PyKDL.Jacobian(q)  # Compute the Jacobian based on q
        xdot = J * qdot  # Compute xdot using the Jacobian and qdot
        return xdot