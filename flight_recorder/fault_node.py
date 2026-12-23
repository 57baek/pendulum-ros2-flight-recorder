"""fault_node: the bad sensor line. True readings in, late / noisy / lost readings out.

The outgoing stamp is the ARRIVAL time, so the log does not show how old a reading is.
"""
import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from sensor_msgs.msg import JointState  # type: ignore

from .faults import FaultyLine
from .messages import state_message, state_of, step_of
from .settings import RECEIVED_TOPIC, TRUE_TOPIC


class FaultNode(Node):
    def __init__(self):
        super().__init__("fault_node")
        self.line = FaultyLine(
            delay_steps=self.declare_parameter("delay_steps", 0).value,  # 5 ms each
            noise=self.declare_parameter("noise", 0.0).value,  # rad
            drop=self.declare_parameter("drop", 0.0).value,  # 1
            seed=self.declare_parameter("seed", 0).value)
        self.step, self.message = -1, None
        self.publisher = self.create_publisher(JointState, RECEIVED_TOPIC, 10)
        self.create_subscription(JointState, TRUE_TOPIC, self.on_state, 10)

    def on_state(self, msg: JointState):
        step = step_of(msg)
        if step != self.step:  # a repeated step gets the same answer again
            self.step, self.message = step, state_message(step, self.line.send(state_of(msg)))
        self.publisher.publish(self.message)


def main():
    rclpy.init()
    node = FaultNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
