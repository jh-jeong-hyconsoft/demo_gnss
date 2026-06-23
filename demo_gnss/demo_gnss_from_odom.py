#!/usr/bin/env python3

import math
import random
from typing import Optional

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time

from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus


class DemoGnssFromOdom(Node):
    def __init__(self):
        super().__init__('demo_gnss_from_odom')

        self.declare_parameter('odom_topic', '/base_controller/odom')
        self.declare_parameter('fix_topic', '/demo/navsatfix')
        self.declare_parameter('frame_id', 'gps_link')

        self.declare_parameter('origin_latitude', 37.5665)
        self.declare_parameter('origin_longitude', 126.9780)
        self.declare_parameter('origin_altitude', 30.0)

        self.declare_parameter('odom_to_enu_yaw_deg', 0.0)
        self.declare_parameter('position_covariance', 9.0)

        self.declare_parameter('publish_rate_hz', 5.0)
        self.declare_parameter('publish_only_when_odom_received', True)
        self.declare_parameter('use_odom_timestamp', True)

        self.declare_parameter('add_noise', False)
        self.declare_parameter('noise_stddev_m', 0.0)

        self.declare_parameter('log_interval_sec', 5.0)

        self.odom_topic = self.get_parameter('odom_topic').value
        self.fix_topic = self.get_parameter('fix_topic').value
        self.frame_id = self.get_parameter('frame_id').value

        self.origin_latitude = float(self.get_parameter('origin_latitude').value)
        self.origin_longitude = float(self.get_parameter('origin_longitude').value)
        self.origin_altitude = float(self.get_parameter('origin_altitude').value)

        yaw_deg = float(self.get_parameter('odom_to_enu_yaw_deg').value)
        self.odom_to_enu_yaw = math.radians(yaw_deg)

        self.position_covariance = float(self.get_parameter('position_covariance').value)
        self.publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.publish_only_when_odom_received = bool(
            self.get_parameter('publish_only_when_odom_received').value
        )
        self.use_odom_timestamp = bool(self.get_parameter('use_odom_timestamp').value)

        self.add_noise = bool(self.get_parameter('add_noise').value)
        self.noise_stddev_m = float(self.get_parameter('noise_stddev_m').value)

        self.log_interval_sec = float(self.get_parameter('log_interval_sec').value)

        if self.publish_rate_hz <= 0.0:
            raise ValueError('publish_rate_hz must be greater than 0.0')

        if not (-90.0 <= self.origin_latitude <= 90.0):
            raise ValueError('origin_latitude must be in [-90, 90]')

        if not (-180.0 <= self.origin_longitude <= 180.0):
            raise ValueError('origin_longitude must be in [-180, 180]')

        if self.position_covariance < 0.0:
            raise ValueError('position_covariance must be non-negative')

        if self.noise_stddev_m < 0.0:
            raise ValueError('noise_stddev_m must be non-negative')

        self.earth_radius_m = 6378137.0

        self.odom_origin_x: Optional[float] = None
        self.odom_origin_y: Optional[float] = None
        self.latest_odom: Optional[Odometry] = None
        self.last_log_time = self.get_clock().now()

        self.fix_pub = self.create_publisher(NavSatFix, self.fix_topic, 10)
        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            10,
        )

        timer_period = 1.0 / self.publish_rate_hz
        self.timer = self.create_timer(timer_period, self.publish_fix)

        self.get_logger().info(f'subscribe odom_topic: {self.odom_topic}')
        self.get_logger().info(f'publish fix_topic: {self.fix_topic}')
        self.get_logger().info(f'frame_id: {self.frame_id}')
        self.get_logger().info(
            'origin: '
            f'lat={self.origin_latitude:.8f}, '
            f'lon={self.origin_longitude:.8f}, '
            f'alt={self.origin_altitude:.2f}'
        )
        self.get_logger().info(
            f'odom_to_enu_yaw_deg: {yaw_deg:.2f}, '
            f'publish_rate_hz: {self.publish_rate_hz:.2f}'
        )

    def odom_callback(self, msg: Odometry) -> None:
        self.latest_odom = msg

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        if self.odom_origin_x is None:
            self.odom_origin_x = x
            self.odom_origin_y = y
            self.get_logger().info(
                f'fixed odom origin: x={self.odom_origin_x:.3f}, '
                f'y={self.odom_origin_y:.3f}'
            )

    def publish_fix(self) -> None:
        if self.latest_odom is None:
            if not self.publish_only_when_odom_received:
                self.publish_static_origin()
            return

        x = self.latest_odom.pose.pose.position.x
        y = self.latest_odom.pose.pose.position.y

        if self.odom_origin_x is None or self.odom_origin_y is None:
            return

        dx = x - self.odom_origin_x
        dy = y - self.odom_origin_y

        east_m, north_m = self.rotate_odom_to_enu(dx, dy)

        if self.add_noise and self.noise_stddev_m > 0.0:
            east_m += random.gauss(0.0, self.noise_stddev_m)
            north_m += random.gauss(0.0, self.noise_stddev_m)

        latitude, longitude = self.enu_to_wgs84(east_m, north_m)

        msg = self.make_navsatfix(latitude, longitude, self.origin_altitude)
        if self.use_odom_timestamp:
            msg.header.stamp = self.latest_odom.header.stamp

        self.fix_pub.publish(msg)
        self.maybe_log(latitude, longitude, east_m, north_m)

    def publish_static_origin(self) -> None:
        msg = self.make_navsatfix(
            self.origin_latitude,
            self.origin_longitude,
            self.origin_altitude,
        )
        self.fix_pub.publish(msg)

    def rotate_odom_to_enu(self, dx: float, dy: float) -> tuple[float, float]:
        c = math.cos(self.odom_to_enu_yaw)
        s = math.sin(self.odom_to_enu_yaw)

        east_m = c * dx - s * dy
        north_m = s * dx + c * dy
        return east_m, north_m

    def enu_to_wgs84(self, east_m: float, north_m: float) -> tuple[float, float]:
        latitude = self.origin_latitude + (
            north_m / self.earth_radius_m
        ) * (180.0 / math.pi)

        cos_lat = math.cos(math.radians(self.origin_latitude))
        if abs(cos_lat) < 1e-9:
            longitude = self.origin_longitude
        else:
            longitude = self.origin_longitude + (
                east_m / (self.earth_radius_m * cos_lat)
            ) * (180.0 / math.pi)

        return latitude, longitude

    def make_navsatfix(self, latitude: float, longitude: float, altitude: float) -> NavSatFix:
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS

        msg.latitude = latitude
        msg.longitude = longitude
        msg.altitude = altitude

        msg.position_covariance = [
            self.position_covariance, 0.0, 0.0,
            0.0, self.position_covariance, 0.0,
            0.0, 0.0, self.position_covariance,
        ]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        return msg

    def maybe_log(self, latitude: float, longitude: float, east_m: float, north_m: float) -> None:
        now = self.get_clock().now()
        if now - self.last_log_time < Duration(seconds=self.log_interval_sec):
            return

        self.last_log_time = now
        self.get_logger().info(
            f'demo fix lat={latitude:.8f}, lon={longitude:.8f}, '
            f'east={east_m:.2f} m, north={north_m:.2f} m'
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DemoGnssFromOdom()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
