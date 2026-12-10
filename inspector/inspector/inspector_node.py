"""inspector_node: the turret + vision ROS node.

    listens  /checkpoint/arrived      {"cp": 2, "lap": 1, "pan": 95.2, "tilt": 4.1, "dist": 2.83}
    publishes /checkpoint/scan_result {"cp": 2, "found": true, "color": "red", "image_path": ...}

At start-up it connects to the Nano and homes the turret.
For each arrival it runs the scan in a background worker (so ROS stays responsive),
publishes the result (the car leaves), THEN returns the turret to straight ahead + level.
If anything goes wrong, it still publishes found=false straight away, so the car is never held.

    ros2 run inspector inspector_node
"""
import json
import queue
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .scanner import Scanner
from .turret import Turret, TurretError


class InspectorNode(Node):
    def __init__(self):
        super().__init__('inspector')
        self.pub = self.create_publisher(String, '/checkpoint/scan_result', 10)
        self.create_subscription(String, '/checkpoint/arrived', self.on_arrived, 10)

        self.jobs = queue.Queue()
        self.abort_flag = threading.Event()
        self.busy = threading.Event()
        self.turret = None
        self.vision = None
        self.connect_vision()
        self.connect_turret()
        threading.Thread(target=self.worker, daemon=True).start()
        self.get_logger().info('inspector ready')

    def log(self, text):
        self.get_logger().info(text)

    def connect_vision(self):
        try:
            from .vision import Vision          # imported here so a missing camera library can't stop the node
            self.vision = Vision()
            self.log('camera + board model ready')
        except Exception as e:                  # OAK unplugged, depthai/cv2 missing, model file missing
            self.vision = None
            self.get_logger().error('Camera not available: %s' % e)

    def connect_turret(self):
        try:
            self.turret = Turret(log=self.log)
            self.turret.home()
            self.turret.release()               # motors off while driving (an energised stepper also disturbs the GPS)
            self.log('Turret: released until the first checkpoint')
        except TurretError as e:
            self.turret = None
            self.get_logger().error('Turret not available: %s' % e)

    # ------------------------------------------------------------------ input
    def on_arrived(self, msg):
        try:
            info = json.loads(msg.data)
            int(info['cp'])
        except (ValueError, KeyError, TypeError):
            self.get_logger().error('Bad /checkpoint/arrived: %r' % msg.data)
            return
        if self.busy.is_set():                      # shouldn't happen: abandon the old scan
            self.get_logger().warn('New arrival while scanning - abandoning the current scan')
            self.abort_flag.set()
        self.jobs.put(info)

    # ------------------------------------------------------------------ the work
    def worker(self):
        while True:
            info = self.jobs.get()
            self.abort_flag.clear()
            self.busy.set()
            cp = int(info['cp'])
            hint = (info['pan'], info.get('tilt', 0.0)) if 'pan' in info else None
            try:
                if self.turret is None:
                    self.connect_turret()
                if self.vision is None:
                    self.connect_vision()
                if self.turret is None:
                    result = {'cp': cp, 'found': False, 'reason': 'turret not connected'}
                elif self.vision is None:
                    result = {'cp': cp, 'found': False, 'reason': 'camera not available'}
                else:
                    scanner = Scanner(self.turret, self.vision, log=self.log)
                    result = scanner.scan(cp, hint, abort=self.abort_flag.is_set)
            except Exception as e:                  # e.g. vision not written yet, camera unplugged
                self.get_logger().error('Scan failed: %s' % e)
                result = {'cp': cp, 'found': False, 'reason': 'scan error: %s' % e}

            out = String()
            out.data = json.dumps(result)
            self.pub.publish(out)                   # the car leaves now
            self.log('CP%d result: %s' % (cp, out.data))

            if self.turret is not None:             # then tidy up: straight ahead + level
                try:
                    self.turret.straight_ahead()
                except TurretError as e:
                    self.get_logger().error('Could not return to straight ahead: %s' % e)
                    self.turret = None
            self.busy.clear()


def main():
    rclpy.init()
    node = InspectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.turret:
            node.turret.close()
        if node.vision:
            node.vision.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
