"""Self-written 6-state EKF fusing IMU and a DVL-like velocity source.

State vector (body-referenced):
    x = [x, y, yaw, vx, vy, wz]

Process model (constant body velocity, planar kinematics):
    x'    = x + (vx cos(yaw) - vy sin(yaw)) dt
    y'    = y + (vx sin(yaw) + vy cos(yaw)) dt
    yaw'  = wrap(yaw + wz dt)
    vx', vy', wz' = vx, vy, wz      (random walk driven by Q)

Measurements
    IMU orientation -> z = yaw           (H: state 2, angle-wrapped update)
    IMU gyro        -> z = wz            (H: state 5)
    DVL velocity    -> z = [vx, vy]      (H: states 3, 4)

Interpretation
    * x/y come only from the integrated velocity, so DVL corrects the
      position indirectly through vx/vy.
    * IMU yaw keeps the heading bounded, which corrects the drift that the
      biased gyro would otherwise cause.
    * The IMU linear acceleration is forwarded on /sensors/imu but not fused:
      the vehicle is constrained to a constant depth, so a = 0 would
      duplicate the velocity measurement.
    * The IMU yaw-rate measurement carries a constant bias in the simulated
      sensor; the EKF reduces its effect by repeatedly comparing the
      integrated heading with the absolute IMU orientation.

Missing sensors
    If a measurement is older than `sensor_timeout` seconds it is skipped,
    the remaining measurements keep the filter running and the node prints a
    warning.  When data returns it is fused again automatically.
"""

import math


import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class StateEstimator(Node):

    def __init__(self):
        super().__init__('state_estimator')
        defaults = {
            'publish_rate': 30.0,
            'sensor_timeout': 2.0,
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'initial_x': 0.0,
            'initial_y': 0.0,
            'initial_yaw': 0.0,
            'q_position': 0.0025,
            'q_linear_velocity': 0.04,
            'q_yaw': 0.001,
            'q_yaw_rate': 0.02,
            'r_imu_yaw': 0.0025,
            'r_imu_yaw_rate': 0.01,
            'r_dvl_vx': 0.01,
            'r_dvl_vy': 0.01,
            'initial_covariance': [0.01, 0.01, 0.01, 0.25, 0.25, 0.10],
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.state = np.array([
            float(self.get_parameter('initial_x').value),
            float(self.get_parameter('initial_y').value),
            float(self.get_parameter('initial_yaw').value),
            0.0, 0.0, 0.0], dtype=np.float64)
        self.covariance = np.diag(np.asarray(
            self.get_parameter('initial_covariance').value, dtype=np.float64))

        self.last_time = self.get_clock().now()
        self.last_dvl_time = None
        self.last_imu_time = None
        self.dvl_measurement = None
        self.imu_measurement = None
        self.dvl_silent = False
        self.imu_silent = False
        self.sensor_timeout = float(self.get_parameter('sensor_timeout').value)
        self.updates = {'imu_yaw': 0, 'imu_gyro': 0, 'dvl': 0}

        self.create_subscription(Imu, '/sensors/imu', self.imu_callback, 50)
        self.create_subscription(TwistStamped, '/sensors/dvl',
                                 self.dvl_callback, 30)

        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered', 20)
        self.tf_broadcaster = TransformBroadcaster(self)
        period = 1.0 / float(self.get_parameter('publish_rate').value)
        self.timer = self.create_timer(period, self.tick)
        self.get_logger().info(
            'state_estimator ready: 6-state EKF [x y yaw vx vy wz], '
            'publish_rate=%.1f Hz, sensor_timeout=%.1f s'
            % (float(self.get_parameter('publish_rate').value),
               self.sensor_timeout))

    # ------------------------------------------------------------- parameters
    def _on_set_parameters(self, params):
        for parameter in params:
            name = parameter.name
            if name in ('publish_rate', 'sensor_timeout') and \
                    float(parameter.value) <= 0.0:
                return SetParametersResult(
                    successful=False, reason=f'{name} must be > 0')
            if name.startswith(('q_', 'r_')) and float(parameter.value) < 0.0:
                return SetParametersResult(
                    successful=False, reason=f'{name} must be >= 0')
        return SetParametersResult(successful=True)

    # --------------------------------------------------------------- callbacks
    def dvl_callback(self, msg):
        self.last_dvl_time = self.get_clock().now().nanoseconds * 1e-9
        self.dvl_measurement = (float(msg.twist.linear.x),
                                float(msg.twist.linear.y))

    def imu_callback(self, msg):
        self.last_imu_time = self.get_clock().now().nanoseconds * 1e-9
        self.imu_measurement = (yaw_from_quaternion(msg.orientation),
                                float(msg.angular_velocity.z))

    # ------------------------------------------------------------------ filter
    def _process(self, dt):
        x, y, yaw, vx, vy, wz = self.state
        c, s = math.cos(yaw), math.sin(yaw)
        F = np.eye(6)
        F[0, 2] = (-vx * s - vy * c) * dt
        F[0, 3] = c * dt
        F[0, 4] = -s * dt
        F[1, 2] = (vx * c - vy * s) * dt
        F[1, 3] = s * dt
        F[1, 4] = c * dt
        F[2, 5] = dt

        self.state[0] = x + (vx * c - vy * s) * dt
        self.state[1] = y + (vx * s + vy * c) * dt
        self.state[2] = wrap(yaw + wz * dt)

        q_position = float(self.get_parameter('q_position').value)
        q_velocity = float(self.get_parameter('q_linear_velocity').value)
        q_yaw = float(self.get_parameter('q_yaw').value)
        q_yaw_rate = float(self.get_parameter('q_yaw_rate').value)
        Q = np.diag([q_position, q_position, q_yaw,
                     q_velocity, q_velocity, q_yaw_rate]) * dt
        self.covariance = F @ self.covariance @ F.T + Q

    def _update(self, z, H, R, angle_index=None):
        innovation = np.asarray(z, dtype=np.float64) - H @ self.state
        if angle_index is not None:
            innovation[angle_index] = wrap(float(innovation[angle_index]))
        S = H @ self.covariance @ H.T + R
        K = self.covariance @ H.T @ np.linalg.inv(S)
        self.state = self.state + K @ innovation
        self.state[2] = wrap(self.state[2])
        identity = np.eye(6)
        self.covariance = (identity - K @ H) @ self.covariance
        self.covariance = 0.5 * (self.covariance + self.covariance.T)

    def _fuse_imu(self):
        yaw, yaw_rate = self.imu_measurement
        H = np.zeros((1, 6))
        H[0, 2] = 1.0
        self._update(np.array([yaw]), H,
                     np.array([[float(self.get_parameter('r_imu_yaw').value)]]),
                     angle_index=0)
        self.updates['imu_yaw'] += 1
        H = np.zeros((1, 6))
        H[0, 5] = 1.0
        self._update(np.array([yaw_rate]), H,
                     np.array([[float(self.get_parameter('r_imu_yaw_rate').value)]]))
        self.updates['imu_gyro'] += 1

    def _fuse_dvl(self):
        H = np.zeros((2, 6))
        H[0, 3] = 1.0
        H[1, 4] = 1.0
        R = np.diag([float(self.get_parameter('r_dvl_vx').value),
                     float(self.get_parameter('r_dvl_vy').value)])
        self._update(np.array(self.dvl_measurement), H, R)
        self.updates['dvl'] += 1

    def tick(self):
        now = self.get_clock().now()
        dt = (now.nanoseconds - self.last_time.nanoseconds) * 1e-9
        self.last_time = now
        if dt <= 0.0:
            return
        dt = min(dt, 0.2)
        self.sensor_timeout = float(self.get_parameter('sensor_timeout').value)
        wall = self.get_clock().now().nanoseconds * 1e-9
        dvl_fresh = (self.last_dvl_time is not None and
                     wall - self.last_dvl_time <= self.sensor_timeout)
        imu_fresh = (self.last_imu_time is not None and
                     wall - self.last_imu_time <= self.sensor_timeout)

        if not dvl_fresh and not self.dvl_silent:
            self.dvl_silent = True
            self.get_logger().warning(
                'DVL (/sensors/dvl) silent for more than %.1f s; the filter '
                'continues with IMU + process model.' % self.sensor_timeout)
        elif dvl_fresh and self.dvl_silent:
            self.dvl_silent = False
            self.get_logger().info('DVL is back; velocity updates resumed.')

        if not imu_fresh and not self.imu_silent:
            self.imu_silent = True
            self.get_logger().warning(
                'IMU (/sensors/imu) silent for more than %.1f s; the filter '
                'continues with DVL + process model.' % self.sensor_timeout)
        elif imu_fresh and self.imu_silent:
            self.imu_silent = False
            self.get_logger().info('IMU is back; orientation updates resumed.')

        self._process(dt)
        if imu_fresh and self.imu_measurement is not None:
            self._fuse_imu()
            self.imu_measurement = None
        if dvl_fresh and self.dvl_measurement is not None:
            self._fuse_dvl()
            self.dvl_measurement = None
        self.publish(now)

    # --------------------------------------------------------------- publishing
    def publish(self, now):
        x, y, yaw, vx, vy, wz = self.state
        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(yaw * 0.5)
        msg.twist.twist.linear.x = float(vx)
        msg.twist.twist.linear.y = float(vy)
        msg.twist.twist.angular.z = float(wz)
        pose_cov = [0.0] * 36
        for i, a in enumerate((0, 1, 5)):
            for j, b in enumerate((0, 1, 5)):
                pose_cov[a * 6 + b] = float(self.covariance[i, j])
        twist_cov = [0.0] * 36
        for i, a in enumerate((0, 1, 5)):
            for j, b in enumerate((0, 1, 5)):
                twist_cov[a * 6 + b] = float(self.covariance[i, j])
        msg.pose.covariance = pose_cov
        msg.twist.covariance = twist_cov
        self.odom_pub.publish(msg)

        transform = TransformStamped()
        transform.header.stamp = now.to_msg()
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = float(x)
        transform.transform.translation.y = float(y)
        transform.transform.rotation.z = math.sin(yaw * 0.5)
        transform.transform.rotation.w = math.cos(yaw * 0.5)
        self.tf_broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = StateEstimator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
