"""checkpoint_bridge: the only link between DonkeyCar, the ROS turret/vision side and mission control.

  JOB 1  DonkeyCar --UDP 5600 "ARRIVED cp lap [pan=.. tilt=.. dist=..]"--> bridge
                   --/checkpoint/arrived--> turret + vision
  JOB 2  turret + vision --/checkpoint/scan_result--> bridge
                   --UDP 5601 "DONE cp"--> DonkeyCar (drives on)
                   --HTTP POST--> mission control

Topics (std_msgs/String carrying JSON):

  /checkpoint/arrived      published here
      {"cp": 2, "lap": 1, "pan": 95.2, "tilt": 4.1, "dist": 2.83}
      pan/tilt in degrees from the car's straight-ahead (pan + = left), dist in meters.
      pan/tilt/dist are only present if DonkeyCar sent them (GPS aiming).

  /checkpoint/scan_result  subscribed here
      {"cp": 2, "found": true, "color": "red", "image_path": "/tmp/scan_cp2.jpg"}
      found = false if the board was never seen (then color is ignored).
      color = the one lit LED: one of the words in mission control's LED_STATES,
              or "none" (nothing lit) / "multiple" (more than one lit).
"""
import base64
import json
import socket
import threading
import time
import urllib.request

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class CheckpointBridge(Node):
    def __init__(self):
        super().__init__('checkpoint_bridge')
        self.declare_parameter('arrived_port', 5600)
        self.declare_parameter('done_port', 5601)
        self.declare_parameter('mission_url', 'http://127.0.0.1:5000/api/scan')
        self.declare_parameter('max_image_bytes', 400000)

        self.done_addr = ('127.0.0.1', self.get_parameter('done_port').value)
        self.mission_url = self.get_parameter('mission_url').value
        self.max_image = self.get_parameter('max_image_bytes').value

        # UDP mailboxes: rx = where DonkeyCar's ARRIVED lands, tx = for sending DONE
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx.bind(('127.0.0.1', self.get_parameter('arrived_port').value))
        self.rx.setblocking(False)          # never wait at an empty mailbox
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self.pub = self.create_publisher(String, '/checkpoint/arrived', 10)          # job 1 output
        self.create_subscription(String, '/checkpoint/scan_result', self.on_scan, 10)  # job 2 input
        self.create_timer(0.05, self.poll_udp)                                        # job 1: check mailbox 20x/s

        self.current = None   # (cp, lap) the car is stopped at
        self.last_key = None  # (cp, lap) of the last ARRIVED passed on, and when we last heard it
        self.last_heard = 0.0
        self.done_key = None  # (cp, lap) we already sent DONE for
        self.get_logger().info('checkpoint_bridge ready: UDP %d in, UDP %d out, results -> %s'
                               % (self.get_parameter('arrived_port').value, self.done_addr[1],
                                  self.mission_url))

    # ------------------------------------------------------------------ JOB 1
    def poll_udp(self):
        """Check the mailbox; turn each ARRIVED into a /checkpoint/arrived message."""
        while True:
            try:
                data, _ = self.rx.recvfrom(1024)
            except (BlockingIOError, OSError):
                return                                  # mailbox empty: done for now
            parts = data.decode(errors='ignore').split()
            if len(parts) < 2 or parts[0] != 'ARRIVED':
                continue                                # not for us: ignore
            try:
                info = {'cp': int(parts[1]), 'lap': int(parts[2]) if len(parts) >= 3 else 1}
                for extra in parts[3:]:                 # optional aiming data: pan=95.2 tilt=4.1 dist=2.83
                    key, _, value = extra.partition('=')
                    if key and value:
                        info[key] = float(value)
            except ValueError:
                self.get_logger().warn('Bad ARRIVED message: %r' % data)
                continue
            key = (info['cp'], info['lap'])
            now = time.time()
            repeat = key == self.last_key and now - self.last_heard < 5.0
            self.last_key, self.last_heard = key, now
            if repeat:
                # The car re-sends ARRIVED every second while it waits. Don't pass repeats on:
                # the inspector would restart its scan. If we already released this stop,
                # the DONE must have been missed, so send it again.
                if key == self.done_key:
                    self.tx.sendto(('DONE %d' % key[0]).encode(), self.done_addr)
                continue
            self.current = key
            self.done_key = None
            msg = String()
            msg.data = json.dumps(info)
            self.pub.publish(msg)
            self.get_logger().info('Arrived: %s -> /checkpoint/arrived' % msg.data)

    # ------------------------------------------------------------------ JOB 2
    def on_scan(self, msg):
        """A scan finished: release the car, then pass the result to mission control."""
        try:
            result = json.loads(msg.data)
            cp = int(result['cp'])
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().error('Bad /checkpoint/scan_result: %s (%r)' % (e, msg.data[:200]))
            return

        if self.current and self.current[0] == cp:
            result.setdefault('lap', self.current[1])
        path = result.pop('image_path', None)
        if path and 'image_b64' not in result:
            try:
                with open(path, 'rb') as f:
                    raw = f.read()
                if len(raw) <= self.max_image:
                    result['image_b64'] = base64.b64encode(raw).decode()
                else:
                    self.get_logger().warn('Image %s too big (%d bytes), not sent' % (path, len(raw)))
            except OSError as e:
                self.get_logger().warn('Could not read image %s: %s' % (path, e))

        # Release the car FIRST: mission control being slow or down must never hold it.
        self.tx.sendto(('DONE %d' % cp).encode(), self.done_addr)
        self.get_logger().info('Scan for CP%d received -> DONE sent to DonkeyCar' % cp)
        self.done_key = self.current
        threading.Thread(target=self.post, args=(result,), daemon=True).start()
        self.current = None

    def post(self, result):
        try:
            req = urllib.request.Request(self.mission_url, data=json.dumps(result).encode(),
                                         headers={'Content-Type': 'application/json'})
            with urllib.request.urlopen(req, timeout=5) as r:
                reply = json.loads(r.read().decode())
            self.get_logger().info('Mission control: CP%s %s' % (reply.get('cp'), 'OK' if reply.get('ok') else 'FAULT'))
        except Exception as e:
            self.get_logger().warn('Could not reach mission control: %s' % e)


def main():
    rclpy.init()
    node = CheckpointBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
