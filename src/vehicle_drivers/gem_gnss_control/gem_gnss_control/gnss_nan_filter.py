#!/usr/bin/env python3
"""
Republish Septentrio /imu and /insnavgeod, dropping frames that contain NaN.

The Septentrio driver converts SBF "do-not-use" values to NaN, so when the
INS solution drops out for a frame the message is published with NaNs.
This node forwards only valid frames, unchanged and with the same message
type, on new topics (default: /imu/filtered and /insnavgeod/filtered).

Validity checks:
  - INSNavGeod: heading is finite
  - Imu: orientation.w and orientation.z are finite
"""

import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Imu
from septentrio_gnss_driver.msg import INSNavGeod


class GnssNanFilter(Node):

    def __init__(self):
        super().__init__('gnss_nan_filter')

        self.declare_parameter('imu_in_topic', '/imu')
        self.declare_parameter('imu_out_topic', '/imu/filtered')
        self.declare_parameter('insnavgeod_in_topic', '/insnavgeod')
        self.declare_parameter('insnavgeod_out_topic', '/insnavgeod/filtered')
        self.declare_parameter('stats_period', 5.0)

        gp = self.get_parameter
        imu_in, imu_out = gp('imu_in_topic').value, gp('imu_out_topic').value
        ins_in, ins_out = gp('insnavgeod_in_topic').value, gp('insnavgeod_out_topic').value

        # [received, dropped] since last stats log
        self.imu_stats = [0, 0]
        self.ins_stats = [0, 0]

        self.imu_pub = self.create_publisher(Imu, imu_out, 10)
        self.ins_pub = self.create_publisher(INSNavGeod, ins_out, 10)

        self.create_subscription(Imu, imu_in, self.imu_callback, 10)
        self.create_subscription(INSNavGeod, ins_in, self.ins_callback, 10)

        period = float(gp('stats_period').value)
        if period > 0.0:
            self.create_timer(period, self.log_stats)

        self.get_logger().info(
            f'Filtering NaN frames: {imu_in} -> {imu_out}, {ins_in} -> {ins_out}')

    def imu_callback(self, msg: Imu):
        self.imu_stats[0] += 1
        if math.isfinite(msg.orientation.w) and math.isfinite(msg.orientation.z):
            self.imu_pub.publish(msg)
        else:
            self.imu_stats[1] += 1

    def ins_callback(self, msg: INSNavGeod):
        self.ins_stats[0] += 1
        if math.isfinite(msg.heading):
            self.ins_pub.publish(msg)
        else:
            self.ins_stats[1] += 1

    def log_stats(self):
        imu_rx, imu_drop = self.imu_stats
        ins_rx, ins_drop = self.ins_stats
        if imu_drop or ins_drop:
            self.get_logger().warn(
                f'Dropped NaN frames: imu {imu_drop}/{imu_rx}, '
                f'insnavgeod {ins_drop}/{ins_rx}')
        self.imu_stats = [0, 0]
        self.ins_stats = [0, 0]


def main(args=None):
    rclpy.init(args=args)
    node = GnssNanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
