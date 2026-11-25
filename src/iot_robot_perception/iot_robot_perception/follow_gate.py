"""Run a follow node only while the web controller is in its mode.

The web controller publishes its mode on /follow/mode several times a second. A node that
runs on another computer (the laptop, for the person follower) stays idle unless the
latest message names its mode and is recent. If the web controller stops, or the Wi-Fi
link drops, the messages stop and the node goes idle within `timeout`.
"""

import time

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

MODE_TOPIC = "/follow/mode"
MODE_QOS = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)


class FollowGate:
    """`active` is True while the web controller is in `mode`. An empty mode is always active."""

    def __init__(self, node, mode, timeout=1.0):
        self.mode = mode
        self.timeout = timeout
        self.heard = None  # (mode, monotonic time) of the latest message
        if mode:
            node.create_subscription(String, MODE_TOPIC, self.on_mode, MODE_QOS)

    def on_mode(self, msg):
        self.heard = (msg.data, time.monotonic())

    @property
    def active(self):
        if not self.mode:
            return True
        if self.heard is None:
            return False
        mode, heard_at = self.heard
        # Wall time, not node time: the heartbeat is about the link, not the simulation
        return mode == self.mode and time.monotonic() - heard_at < self.timeout
