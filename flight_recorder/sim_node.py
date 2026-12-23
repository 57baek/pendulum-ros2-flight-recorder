"""sim_node: the rod. Publishes the true motion, steps when the torque for that step arrives.

Lockstep: physics waits for the controller. So a delay of 160 ms is exactly 32 steps,
on any computer and at any speed.
"""
import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from sensor_msgs.msg import JointState  # type: ignore

from .flight import FALLEN
from .messages import state_message, step_of
from .plant import Rod, tilt
from .settings import CONTROL_PERIOD, RECEIVED_TOPIC, TORQUE_TOPIC, TRUE_TOPIC


class SimNode(Node):
    def __init__(self):
        super().__init__("sim_node")
        start = [self.declare_parameter(name, 0.0).value for name in ("start_q1", "start_q2")]  # rad
        seconds = self.declare_parameter("seconds", 10.0).value
        # how many listeners each topic must have before the rod is released
        self.listeners = self.declare_parameter("listeners", 1).value
        self.last_step = round(seconds / CONTROL_PERIOD) - 1
        self.rod, self.step, self.done = Rod(start), 0, False
        self.publisher = self.create_publisher(JointState, TRUE_TOPIC, 10)
        self.create_subscription(JointState, TORQUE_TOPIC, self.on_torque, 10)
        self.seen, self.ready_ticks = -1, 0
        self.create_timer(0.25, self.on_timer)

    def on_timer(self):
        """Start when everyone listens. Later: send the reading again if the loop got stuck."""
        if self.seen < 0:
            ready = all(self.count_subscribers(topic) >= self.listeners
                        for topic in (TRUE_TOPIC, RECEIVED_TOPIC, TORQUE_TOPIC))
            self.ready_ticks = self.ready_ticks + 1 if ready else 0
            if self.ready_ticks < 3:
                return
            self.get_logger().info("rod released")
            self.seen = 0
            self.send()
        elif self.seen == self.step and not self.done:
            self.send()
        else:
            self.seen = self.step

    def send(self):
        self.publisher.publish(state_message(self.step, self.rod.state))

    def on_torque(self, msg: JointState):
        if self.done or step_of(msg) != self.step:
            return  # an answer to a repeated reading
        fell = tilt(self.rod.state) > FALLEN
        if fell or self.step == self.last_step:
            self.get_logger().info("the rod fell" if fell else "run finished")
            self.done = True
            return
        self.rod.advance(msg.effort)
        self.step += 1
        self.send()


def main():
    rclpy.init()
    node = SimNode()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
        # give the recorder a moment to write the last messages
        deadline = node.get_clock().now().nanoseconds + 500_000_000
        while rclpy.ok() and node.get_clock().now().nanoseconds < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
