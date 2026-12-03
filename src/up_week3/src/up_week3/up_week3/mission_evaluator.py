"""Mission and estimation performance evaluation (ground truth allowed).

This is the ONLY node that consumes Gazebo ground truth.  It subscribes to
the pose publisher output of the simulated AUV and to the contact sensor,
compares them with /odometry/filtered and /odometry/raw, and writes one CSV
per run plus a JSON summary with all metrics required by the assignment:

    mission_success, completion_time, collisions, travelled_path,
    rmse filtered / raw, final position & yaw error,
    final camera-target distance error and lateral centre error,
    DVL-dropout estimation degradation.

The target pose parameters are supplied by the launch file exclusively for
scoring; no autonomy node receives them.
"""

import json
import math
import os

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool

from ros_gz_interfaces.msg import Contacts


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PoseSample:
    __slots__ = ('t', 'x', 'y', 'yaw')

    def __init__(self, t, x, y, yaw):
        self.t, self.x, self.y, self.yaw = t, x, y, yaw


class MissionEvaluator(Node):

    def __init__(self):
        super().__init__('mission_evaluator')
        self.declare_parameter('output_dir', os.path.expanduser('~/up_week3_runs'))
        self.declare_parameter('run_name', 'run')
        self.declare_parameter('maze', 'a')
        self.declare_parameter('lighting', 'normal')
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('start_yaw', 0.0)
        # Ground-truth target panel pose (used only for scoring).
        self.declare_parameter('target_x', 0.0)
        self.declare_parameter('target_y', 0.0)
        self.declare_parameter('target_yaw', 0.0)
        self.declare_parameter('panel_width', 1.2)
        self.declare_parameter('panel_depth', 0.12)
        self.declare_parameter('camera_forward_offset', 0.438)
        self.declare_parameter('run_timeout', 600.0)
        self.declare_parameter('final_error_ratio', 0.03)
        self.declare_parameter('write_plots', True)

        self.run_name = str(self.get_parameter('run_name').value)
        self.maze = str(self.get_parameter('maze').value)
        self.lighting = str(self.get_parameter('lighting').value)
        self.output_dir = str(self.get_parameter('output_dir').value)

        self.truth = None
        self.filtered = None
        self.raw = None
        self.history = []
        self.truth_history = []
        self.start_time = None
        self.complete_time = None
        self.collisions = 0
        self.last_contact_time = None
        self.travelled = 0.0
        self.last_truth = None
        self.filtered_rmse_sum = 0.0
        self.raw_rmse_sum = 0.0
        self.filtered_samples = 0
        self.raw_samples = 0
        self.max_filtered_error = 0.0
        self.dropout = None
        self.raw_gap_start = None
        self.finished = False
        self.saved = False

        self.create_subscription(Odometry, '/evaluation/ground_truth', self.pose_cb, 20)
        self.truth_path = Path()
        self.truth_pub = self.create_publisher(Path, '/evaluation/path', 1)
        self.create_subscription(Contacts, '/sensors/contact', self.contact_cb, 30)
        self.create_subscription(Odometry, '/odometry/filtered',
                                 self.filtered_cb, 20)
        self.create_subscription(Odometry, '/odometry/raw', self.raw_cb, 20)
        self.create_subscription(Bool, '/mission/complete',
                                 self.complete_cb, 10)
        self.create_subscription(Path, '/explorer/path',
                                 self.path_cb, 10)
        self.create_timer(1.0, self.check_finish)
        self.get_logger().info(
            'mission_evaluator run=%s maze=%s lighting=%s output=%s'
            % (self.run_name, self.maze, self.lighting, self.output_dir))

    # --------------------------------------------------------------- callbacks
    def pose_cb(self, msg):
        self.truth = self.to_sample(msg)
        t, yaw = self.truth.t, self.truth.yaw
        if not self.truth_path.poses or t - self.last_path_stamp >= 0.5:
            pose = PoseStamped(header=msg.header, pose=msg.pose.pose)
            self.truth_path.header = msg.header
            self.truth_path.poses.append(pose)
            self.truth_pub.publish(self.truth_path)
            self.last_path_stamp = t
        if self.start_time is None:
            self.start_time = t
        if self.last_truth is not None:
            step = math.hypot(self.truth.x - self.last_truth.x,
                              self.truth.y - self.last_truth.y)
            if step < 0.5:   # ignore teleports
                self.travelled += step
        self.last_truth = self.truth
        self.truth_history.append((t, self.truth.x, self.truth.y, yaw))
        self.sample()

    def filtered_cb(self, msg):
        self.filtered = self.to_sample(msg)

    def raw_cb(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.dropout is not None and self.dropout['end'] is None and \
                stamp > self.dropout['start'] + 2.0:
            self.dropout['end'] = stamp
            self.dropout['error_after'] = self.last_filtered_error()
            self.get_logger().info(
                'DVL dropout over (%.1f s); filtered error after = %.3f m'
                % (stamp - self.dropout['start'],
                   self.dropout['error_after']))
        self.raw = PoseSample(stamp,
                              msg.pose.pose.position.x,
                              msg.pose.pose.position.y,
                              yaw_from_quaternion(msg.pose.pose.orientation))

    def path_cb(self, msg):
        # The publisher's Path is the estimated trajectory; nothing to score
        # here, but keeping a subscriber validates the topic for the demo.
        self.estimated_path = len(msg.poses)

    def complete_cb(self, msg):
        if msg.data and self.complete_time is None:
            self.complete_time = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().info(
                'Mission complete signal received at t=%.1f s'
                % self.complete_time)

    def contact_cb(self, msg):
        if not msg.contacts:
            return
        stamp = msg.header.stamp
        now = stamp.sec + stamp.nanosec * 1e-9
        # Fortress can omit empty contact frames entirely. A quiet interval
        # separates impacts while repeated frames from one contact count once.
        if self.last_contact_time is None or now - self.last_contact_time > 0.25:
            self.collisions += 1
            self.get_logger().warning(
                'Collision #%d detected at t=%.1f s' % (self.collisions, now))
        self.last_contact_time = now

    # ----------------------------------------------------------------- helpers
    @staticmethod
    def to_sample(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        return PoseSample(stamp, msg.pose.pose.position.x,
                          msg.pose.pose.position.y,
                          yaw_from_quaternion(msg.pose.pose.orientation))

    def last_filtered_error(self):
        if self.truth is None or self.filtered is None:
            return 0.0
        return math.hypot(self.truth.x - self.filtered.x,
                          self.truth.y - self.filtered.y)

    def sample(self):
        if self.truth is None:
            return
        row = {'t': self.truth.t,
               'true_x': self.truth.x, 'true_y': self.truth.y,
               'true_yaw': self.truth.yaw}
        if self.filtered is not None:
            error = math.hypot(self.truth.x - self.filtered.x,
                               self.truth.y - self.filtered.y)
            self.filtered_rmse_sum += error * error
            self.filtered_samples += 1
            self.max_filtered_error = max(self.max_filtered_error, error)
            row.update(filtered_x=self.filtered.x, filtered_y=self.filtered.y,
                       filtered_yaw=self.filtered.yaw,
                       err_filtered=error)
            if self.dropout is not None and self.dropout['end'] is None:
                self.dropout['max_filtered_error'] = max(
                    self.dropout['max_filtered_error'], error)
        if self.raw is not None:
            error = math.hypot(self.truth.x - self.raw.x,
                               self.truth.y - self.raw.y)
            self.raw_rmse_sum += error * error
            self.raw_samples += 1
            row.update(raw_x=self.raw.x, raw_y=self.raw.y,
                       raw_yaw=self.raw.yaw, err_raw=error)
        self.history.append(row)

    def target_metrics(self):
        if self.truth is None:
            return {}
        tx = float(self.get_parameter('target_x').value)
        ty = float(self.get_parameter('target_y').value)
        tyaw = float(self.get_parameter('target_yaw').value)
        half_depth = float(self.get_parameter('panel_depth').value) * 0.5
        # Camera pose in world frame.
        forward = float(self.get_parameter('camera_forward_offset').value)
        cam_x = self.truth.x + forward * math.cos(self.truth.yaw)
        cam_y = self.truth.y + forward * math.sin(self.truth.yaw)
        # The large face of the panel is perpendicular to its local x axis,
        # so the surface normal is (cos(yaw), sin(yaw)).
        normal = (math.cos(tyaw), math.sin(tyaw))
        to_cam = (cam_x - tx, cam_y - ty)
        if to_cam[0] * normal[0] + to_cam[1] * normal[1] < 0:
            normal = (-normal[0], -normal[1])
        surface_x = tx + normal[0] * half_depth
        surface_y = ty + normal[1] * half_depth
        tangent = (-normal[1], normal[0])
        rel_x = cam_x - surface_x
        rel_y = cam_y - surface_y
        # Perpendicular distance to the panel face and lateral offset.
        distance = rel_x * normal[0] + rel_y * normal[1]
        lateral = rel_x * tangent[0] + rel_y * tangent[1]
        # Same normalisation as /vision/target_offset: pixel offset divided
        # by half the image width equals (X/Z)/tan(hfov/2).
        horizontal_fov = 1.2217
        dx, dy = surface_x - cam_x, surface_y - cam_y
        c, s = math.cos(self.truth.yaw), math.sin(self.truth.yaw)
        depth = c * dx + s * dy
        centre_error = (abs(-s * dx + c * dy) / (depth * math.tan(horizontal_fov / 2))
                        if depth > 0 else None)
        return {'target_distance': distance,
                'target_lateral_m': lateral,
                'target_centre_error_normalized': centre_error,
                'goal_pose_ok': bool(0.75 <= distance <= 1.25 and
                                     centre_error is not None and centre_error <= 0.10)}

    # ----------------------------------------------------------------- summary
    def check_finish(self):
        if self.start_time is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        # Detect a DVL gap while it is happening (the stream simply stops).
        if self.raw is not None and self.dropout is None and \
                now - self.raw.t > 2.0 and self.complete_time is None:
            self.dropout = {'start': self.raw.t, 'end': None,
                            'max_filtered_error': 0.0,
                            'error_before': self.last_filtered_error()}
            self.get_logger().info(
                'DVL dropout detected at t=%.1f s; recording error growth.'
                % self.raw.t)
        if self.finished:
            return
        if self.complete_time is not None:
            self.finished = True
        elif now - self.start_time > float(self.get_parameter('run_timeout').value):
            self.get_logger().warning('Run timed out; writing partial metrics.')
            self.finished = True
        if self.finished and not self.saved:
            self.save()

    def save(self):
        self.saved = True
        os.makedirs(self.output_dir, exist_ok=True)
        prefix = os.path.join(self.output_dir, self.run_name)
        csv_path = prefix + '.csv'
        keys = ['t', 'true_x', 'true_y', 'true_yaw', 'filtered_x',
                'filtered_y', 'filtered_yaw', 'err_filtered', 'raw_x',
                'raw_y', 'raw_yaw', 'err_raw']
        with open(csv_path, 'w') as handle:
            handle.write(','.join(keys) + '\n')
            for row in self.history:
                handle.write(','.join(str(row.get(k, '')) for k in keys) + '\n')

        filtered_rmse = (math.sqrt(self.filtered_rmse_sum / self.filtered_samples)
                         if self.filtered_samples else None)
        raw_rmse = (math.sqrt(self.raw_rmse_sum / self.raw_samples)
                    if self.raw_samples else None)
        final = {}
        if self.truth is not None:
            final['true_x'] = self.truth.x
            final['true_y'] = self.truth.y
            final['true_yaw'] = self.truth.yaw
        if self.filtered is not None and self.truth is not None:
            final['position_error'] = math.hypot(
                self.truth.x - self.filtered.x, self.truth.y - self.filtered.y)
            final['yaw_error'] = abs(wrap(self.truth.yaw - self.filtered.yaw))
        if self.raw is not None and self.truth is not None:
            final['raw_position_error'] = math.hypot(
                self.truth.x - self.raw.x, self.truth.y - self.raw.y)
            final['raw_yaw_error'] = abs(wrap(self.truth.yaw - self.raw.yaw))

        completion = None
        if self.complete_time is not None and self.start_time is not None:
            completion = self.complete_time - self.start_time
        ratio = float(self.get_parameter('final_error_ratio').value)
        error_limit = ratio * self.travelled
        target = self.target_metrics()
        summary = {
            'run_name': self.run_name,
            'maze': self.maze,
            'lighting': self.lighting,
            'start_pose': [float(self.get_parameter('start_x').value),
                           float(self.get_parameter('start_y').value),
                           float(self.get_parameter('start_yaw').value)],
            'mission_success': bool(completion is not None and completion <= 600
                                    and target.get('goal_pose_ok')),
            'completion_time_s': completion,
            'collisions': self.collisions,
            'travelled_path_m': self.travelled,
            'rmse_position_filtered_m': filtered_rmse,
            'rmse_position_raw_m': raw_rmse,
            'fusion_better_than_raw': filtered_rmse is not None and raw_rmse is not None and filtered_rmse < raw_rmse,
            'max_filtered_error_m': self.max_filtered_error,
            'final': final,
            'final_position_error_limit_m': error_limit,
            'final_error_within_3pct': bool(
                final.get('position_error', 1e9) < error_limit),
            'dvl_dropout': self.dropout,
            'target': target,
        }
        if bool(self.get_parameter('write_plots').value):
            self.write_plots(prefix)
        json_path = prefix + '.json'
        temporary = json_path + '.tmp'
        with open(temporary, 'w') as handle:
            json.dump(summary, handle, indent=2)
        os.replace(temporary, json_path)
        self.get_logger().info(f'Metrics written to {csv_path} and {json_path}')

    def write_plots(self, prefix):
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
        except Exception as exc:
            self.get_logger().warning(f'Plotting skipped: {exc}')
            return
        if not self.history:
            return
        fig, axis = plt.subplots(figsize=(7, 7))
        axis.plot([r['true_x'] for r in self.history],
                  [r['true_y'] for r in self.history], 'k-', label='ground truth')
        filtered = [r for r in self.history if 'filtered_x' in r]
        raw = [r for r in self.history if 'raw_x' in r]
        if filtered:
            axis.plot([r['filtered_x'] for r in filtered],
                      [r['filtered_y'] for r in filtered], 'b--',
                      label='EKF estimate')
        if raw:
            axis.plot([r['raw_x'] for r in raw],
                      [r['raw_y'] for r in raw], 'r:', label='raw odometry')
        axis.set_aspect('equal')
        axis.set_xlabel('x [m]')
        axis.set_ylabel('y [m]')
        axis.legend()
        axis.set_title(f'{self.run_name} ({self.maze}, {self.lighting})')
        fig.tight_layout()
        fig.savefig(prefix + '_trajectory.png', dpi=130)
        plt.close(fig)

        fig, axis = plt.subplots(figsize=(8, 4))
        times = [r['t'] - self.history[0]['t'] for r in self.history]
        axis.plot(times, [r.get('err_filtered', float('nan'))
                          for r in self.history], 'b-', label='EKF')
        axis.plot(times, [r.get('err_raw', float('nan'))
                          for r in self.history], 'r-', label='raw odometry')
        if self.dropout is not None:
            axis.axvspan(self.dropout['start'] - self.history[0]['t'],
                         (self.dropout['end'] or self.dropout['start'] +
                          5.0) - self.history[0]['t'],
                         color='orange', alpha=0.3, label='DVL dropout')
        axis.set_xlabel('time [s]')
        axis.set_ylabel('position error [m]')
        axis.legend()
        axis.grid(True)
        fig.tight_layout()
        fig.savefig(prefix + '_error.png', dpi=130)
        plt.close(fig)


def main(args=None):
    rclpy.init(args=args)
    node = MissionEvaluator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if not node.saved:
            node.save()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
