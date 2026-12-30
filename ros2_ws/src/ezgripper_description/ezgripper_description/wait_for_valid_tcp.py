"""Exit successfully after receiving a valid transient-local TCP guard state."""

from __future__ import annotations


def main(args: list[str] | None = None) -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool

    class WaitForValidTcp(Node):
        def __init__(self) -> None:
            super().__init__("wait_for_valid_ezgripper_tcp")
            self.declare_parameter("status_topic", "/ezgripper/tcp_frame_valid")
            self.valid = False
            qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(
                Bool,
                str(self.get_parameter("status_topic").value),
                self._on_status,
                qos,
            )

        def _on_status(self, message: Bool) -> None:
            self.valid = bool(message.data)

    rclpy.init(args=args)
    node = WaitForValidTcp()
    try:
        while rclpy.ok() and not node.valid:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        success = node.valid
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if not success:
        raise SystemExit(2)
