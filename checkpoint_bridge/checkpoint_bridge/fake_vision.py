"""Stand-in for the real turret + vision node, for testing the chain before it exists.

Listens on /checkpoint/arrived, waits a few seconds (a pretend scan), then publishes a
made-up result on /checkpoint/scan_result: one colour per checkpoint, like the real board.
CP2 is always red so a fault shows up.

    ros2 run checkpoint_bridge fake_vision
"""
import json
import random

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class FakeVision(Node):
    def __init__(self):
        super().__init__('fake_vision')
        self.declare_parameter('scan_seconds', 3.0)
        self.pub = self.create_publisher(String, '/checkpoint/scan_result', 10)
        self.create_subscription(String, '/checkpoint/arrived', self.on_arrived, 10)
        self.pending = None
        self.get_logger().info('fake_vision ready')

    def on_arrived(self, msg):
        info = json.loads(msg.data)
        self.get_logger().info('Pretend scanning CP%d (aim hint: pan %s, dist %s)'
                               % (info['cp'], info.get('pan'), info.get('dist')))
        if self.pending:
            self.pending.cancel()
        self.pending = self.create_timer(self.get_parameter('scan_seconds').value,
                                         lambda: self.finish(info['cp']))

    def finish(self, cp):
        self.pending.cancel()
        self.pending = None
        if cp == 2:
            colour = 'red'
        else:
            colour = random.choices(['green', 'yellow', 'red', 'blue'], [0.7, 0.1, 0.1, 0.1])[0]
        out = String()
        out.data = json.dumps({'cp': cp, 'found': True, 'color': colour})
        self.pub.publish(out)
        self.get_logger().info('Published fake result for CP%d: %s' % (cp, colour))


def main():
    rclpy.init()
    node = FakeVision()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
