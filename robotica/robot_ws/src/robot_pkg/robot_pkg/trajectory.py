import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class TrajectoryNode(Node):
    def __init__(self):
        super().__init__('trajectory_node')
        self.get_logger().info('Trajectory Node has been started.')
        self.traj_publisher_ = self.create_publisher(String, 'trajectory_topic', 10)