"""controller_node: turns each received reading into a torque. PD or LQR, chosen by parameter."""
import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from sensor_msgs.msg import JointState  # type: ignore

from .controllers import make_controller
from .messages import state_of, step_of, torque_message
from .settings import RECEIVED_TOPIC, TORQUE_TOPIC


class ControllerNode(Node):
    def __init__(self):
        super().__init__("controller_node")
        self.control = make_controller(self.declare_parameter("controller", "pd").value)
        self.publisher = self.create_publisher(JointState, TORQUE_TOPIC, 10)
        self.create_subscription(JointState, RECEIVED_TOPIC, self.on_reading, 10)

    def on_reading(self, msg: JointState):
        reading = state_of(msg)
        torque = self.control(reading[:2], reading[2:], 0.0)
        self.publisher.publish(torque_message(step_of(msg), torque))


def main():
    rclpy.init()
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
