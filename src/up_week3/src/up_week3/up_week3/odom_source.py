"""DVL-like velocity source and raw dead-reckoned odometry.

The actuator command is integrated to a body velocity, then corrupted with
Gaussian noise, a constant velocity scale error and a constant yaw-rate bias.
Two topics are produced:

  /sensors/dvl      geometry_msgs/TwistStamped   (noisy body velocity)
  /odometry/raw     nav_msgs/Odometry            (naive dead reckoning)

The raw odometry intentionally uses the biased measurements without any
correction so that the benefit of state_estimator can be measured.
"""

import math

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class OdomSource(Node):

    def __init__(self):
        super().__init__('odom_source')
        self.declare_parameter('publish_rate', 30.0)
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('start_yaw', 0.0)
        self.declare_parameter('noise_std_vx', 0.025)
        self.declare_parameter('noise_std_vy', 0.020)
        self.declare_parameter('noise_std_wz', 0.010)
        self.declare_parameter('velocity_scale_bias', 1.015)
        self.declare_parameter('yaw_rate_bias', 0.012)
        self.declare_parameter('dropout_duration', 5.0)
        self.declare_parameter('simulate_dropout', False)
        self.declare_parameter('random_seed', 7)

        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.rng = np.random.default_rng(int(self.get_parameter('random_seed').value))

        self.x = float(self.get_parameter('start_x').value)
        self.y = float(self.get_parameter('start_y').value)
        self.yaw = float(self.get_parameter('start_yaw').value)
        self.cmd = (0.0, 0.0, 0.0)
        self.last_cmd_time = self.get_clock().now()
        self.last_time = self.get_clock().now()
        self.dropout_until = None
        if bool(self.get_parameter('simulate_dropout').value):
            self._start_dropout()

        self.create_subscription(Twist, '/model/auv/cmd_vel',
                                 self.cmd_callback, 10)
        self.dvl_pub = self.create_publisher(TwistStamped, '/sensors/dvl', 10)
        self.raw_pub = self.create_publisher(Odometry, '/odometry/raw', 10)
        period = 1.0 / float(self.get_parameter('publish_rate').value)
        self.timer = self.create_timer(period, self.tick)
        self.get_logger().info(
            'odom_source ready: DVL noise vx=%.3f vy=%.3f wz=%.3f, '
            'scale bias=%.3f, yaw-rate bias=%.4f'
            % (self.get_parameter('noise_std_vx').value,
               self.get_parameter('noise_std_vy').value,
               self.get_parameter('noise_std_wz').value,
               self.get_parameter('velocity_scale_bias').value,
               self.get_parameter('yaw_rate_bias').value))

    # ------------------------------------------------------------- parameters
    def _on_set_parameters(self, params):
        for parameter in params:
            if parameter.name == 'simulate_dropout':
                if parameter.value and self.dropout_until is None:
                    self._start_dropout()
                continue
            name = parameter.name
            if name in ('publish_rate', 'dropout_duration'):
                if float(parameter.value) <= 0.0:
                    return SetParametersResult(
                        successful=False, reason=f'{name} must be > 0')
            if name in ('noise_std_vx', 'noise_std_vy', 'noise_std_wz'):
                if float(parameter.value) < 0.0:
                    return SetParametersResult(
                        successful=False, reason=f'{name} must be >= 0')
            if name == 'velocity_scale_bias' and not \
                    0.5 <= float(parameter.value) <= 1.5:
                return SetParametersResult(
                    successful=False,
                    reason='velocity_scale_bias must be in [0.5, 1.5]')
            if name == 'yaw_rate_bias' and not \
                    -0.2 <= float(parameter.value) <= 0.2:
                return SetParametersResult(
                    successful=False, reason='yaw_rate_bias must be in [-0.2, 0.2]')
        return SetParametersResult(successful=True)

    def _start_dropout(self):
        duration = float(self.get_parameter('dropout_duration').value)
        self.dropout_until = self.get_clock().now().nanoseconds * 1e-9 + duration
        self.get_logger().warning(
            'Simulated DVL dropout for %.1f s (both /sensors/dvl and '
            '/odometry/raw will be silent).' % duration)

    # --------------------------------------------------------------- callbacks
    def cmd_callback(self, msg):
        self.cmd = (float(msg.linear.x), float(msg.linear.y),
                    float(msg.angular.z))
        self.last_cmd_time = self.get_clock().now()

    def tick(self):
        now = self.get_clock().now()
        dt = (now.nanoseconds - self.last_time.nanoseconds) * 1e-9
        self.last_time = now
        dt = min(max(dt, 0.0), 0.20)

        # Stop integrating a stale command so a crashed controller cannot keep
        # the vehicle moving forever.
        if (now.nanoseconds - self.last_cmd_time.nanoseconds) * 1e-9 > 1.0:
            self.cmd = (0.0, 0.0, 0.0)

        scale = float(self.get_parameter('velocity_scale_bias').value)
        yaw_bias = float(self.get_parameter('yaw_rate_bias').value)
        vx = self.cmd[0] * scale
        vy = self.cmd[1] * scale
        wz = self.cmd[2] + yaw_bias

        # Noisy measurement (the estimator only sees this).
        noise_vx = float(self.rng.normal(
            0.0, float(self.get_parameter('noise_std_vx').value)))
        noise_vy = float(self.rng.normal(
            0.0, float(self.get_parameter('noise_std_vy').value)))
        noise_wz = float(self.rng.normal(
            0.0, float(self.get_parameter('noise_std_wz').value)))
        measured_vx = vx + noise_vx
        measured_vy = vy + noise_vy
        measured_wz = wz + noise_wz

        # Naive dead reckoning with the biased measurements.
        self.yaw = math.atan2(math.sin(self.yaw + measured_wz * dt),
                              math.cos(self.yaw + measured_wz * dt))
        self.x += (measured_vx * math.cos(self.yaw) -
                   measured_vy * math.sin(self.yaw)) * dt
        self.y += (measured_vx * math.sin(self.yaw) +
                   measured_vy * math.cos(self.yaw)) * dt

        if self.dropout_until is not None:
            if now.nanoseconds * 1e-9 < self.dropout_until:
                return
            self.dropout_until = None
            self.get_logger().info('Simulated DVL dropout finished; '
                                   'measurements resumed.')
            self.set_parameters([Parameter('simulate_dropout', value=False)])

        stamp = now.to_msg()
        dvl = TwistStamped()
        dvl.header.stamp = stamp
        dvl.header.frame_id = 'base_link'
        dvl.twist.linear.x = measured_vx
        dvl.twist.linear.y = measured_vy
        dvl.twist.angular.z = measured_wz
        self.dvl_pub.publish(dvl)

        raw = Odometry()
        raw.header.stamp = stamp
        raw.header.frame_id = 'odom'
        raw.child_frame_id = 'base_link'
        raw.pose.pose.position.x = self.x
        raw.pose.pose.position.y = self.y
        raw.pose.pose.orientation.z = math.sin(self.yaw * 0.5)
        raw.pose.pose.orientation.w = math.cos(self.yaw * 0.5)
        raw.twist.twist.linear.x = measured_vx
        raw.twist.twist.linear.y = measured_vy
        raw.twist.twist.angular.z = measured_wz
        pose_cov = [0.0] * 36
        pose_cov[0] = pose_cov[7] = 0.05 + 0.01 * abs(self.x)
        pose_cov[35] = 0.05 + 0.01 * abs(self.yaw)
        raw.pose.covariance = pose_cov
        twist_cov = [0.0] * 36
        twist_cov[0] = float(self.get_parameter('noise_std_vx').value) ** 2
        twist_cov[7] = float(self.get_parameter('noise_std_vy').value) ** 2
        twist_cov[35] = float(self.get_parameter('noise_std_wz').value) ** 2
        raw.twist.covariance = twist_cov
        self.raw_pub.publish(raw)


def main(args=None):
    rclpy.init(args=args)
    node = OdomSource()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
