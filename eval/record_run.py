# Record run to CSV files in eval/runs/<run_id>/

# Start after build but before a mission:

# For single run recording:
#   source ros2_ws/install/setup.bash   (from the repo root)
#   python3 eval/record_run.py --run-id lap_01
#   (in another terminal) ros2 action send_goal --feedback /inspect_shelves \
#     inspector_interfaces/action/InspectShelves "{shelves: [], laps: 1}"
#
# For multi-run recording
#   source ros2_ws/install/setup.bash   (from the repo root)
#   bash eval/run_laps.sh 10


import argparse
import csv
import datetime as dt
import math
import pathlib
import signal
import threading

from common import rel, RUNS_DIR, stamp_s
from geometry_msgs.msg import PoseWithCovarianceStamped
from inspector_interfaces.msg import FocusScore, InspectionResult, MarkerDetectionArray
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

# Half the length and width of the robot with its wheels, around the laser at its centre (m)
HALF_BODY_M = (0.1325, 0.153)


def yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# laser ranges (m), angle of the first and between two (rad) -> room around the robot's body (m)
# 0 when something touches it, infinite when no beam hits anything
def room_around(ranges, first: float, step: float) -> float:
    ranges = np.asarray(ranges, dtype=float)
    angles = first + step * np.arange(len(ranges))
    # Minus infinite is closer than the laser can measure, which is only the robot's own arm column
    hit = np.isfinite(ranges)
    points = ranges[hit, None] * np.stack([np.cos(angles[hit]), np.sin(angles[hit])], axis=1)
    outside = np.maximum(np.abs(points) - HALF_BODY_M, 0.0)
    return float(np.hypot(*outside.T).min(initial=math.inf))


class Recorder(Node):

    def __init__(self, out_dir: pathlib.Path):
        super().__init__('eval_recorder')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        out_dir.mkdir(parents=True, exist_ok=True)
        self._files = []
        self._writers = {}

        def writer(name, fields):
            f = open(out_dir / f'{name}.csv', 'w', newline='')
            self._files.append(f)
            w = csv.writer(f)
            w.writerow(fields)
            self._writers[name] = (w, f)

        writer('inspection_results',
               ['stamp', 'shelf', 'expected_id', 'observed_id', 'status', 'focus', 'dwell_s',
                'position_error_m'])
        writer('focus', ['stamp', 'tenengrad', 'in_focus', 'score_ms'])
        writer('detections', ['stamp', 'marker_id', 'distance_m', 'processing_ms'])
        writer('detection_frames', ['stamp', 'markers', 'detect_ms', 'pose_ms', 'processing_ms'])
        writer('amcl_pose', ['stamp', 'x', 'y', 'yaw', 'var_x', 'var_y', 'var_yaw'])
        writer('room', ['stamp', 'room_m'])
        writer('controller', ['stamp', 'controller'])
        for name in ('ekf_odom', 'wheel_odom', 'ground_truth', 'nav2_pose'):
            writer(name, ['stamp', 'x', 'y', 'yaw'])

        self.create_subscription(InspectionResult, '/inspection_results', self._on_result, 50)
        self.create_subscription(FocusScore, '/focus_score', self._on_focus, 50)
        self.create_subscription(MarkerDetectionArray, '/detections', self._on_det, 50)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 50)
        self.create_subscription(Odometry, '/odometry/filtered',
                                 lambda m: self._on_odom('ekf_odom', m), 50)
        self.create_subscription(Odometry, '/odom', lambda m: self._on_odom('wheel_odom', m), 50)
        self.create_subscription(Odometry, '/ground_truth',
                                 lambda m: self._on_odom('ground_truth', m), 50)
        self._transforms = Buffer()
        self._listener = TransformListener(self._transforms, self)
        self.create_timer(0.1, self._on_pose_timer)
        self._network = 'unknown network'
        self._policy = AsyncParameterClient(self, 'policy_node')
        self._ask = self.create_timer(0.5, self._ask_for_network)
        self.get_logger().info(f'Recording to {rel(out_dir)}')

    def _row(self, name, row):
        w, f = self._writers[name]
        w.writerow(row)
        f.flush()

    def _on_result(self, m):
        self._row('controller', [stamp_s(m.header), self._controller()])
        self._row('inspection_results', [stamp_s(m.header), m.shelf, m.expected_marker_id,
                                         m.observed_marker_id, m.status, m.focus_score,
                                         m.dwell_time_s, m.marker_position_error_m])

    def _on_focus(self, m):
        self._row('focus', [stamp_s(m.header), m.tenengrad, int(m.in_focus),
                            m.score_time_ms])

    def _on_det(self, m):
        self._row('detection_frames', [stamp_s(m.header), len(m.detections), m.detect_time_ms,
                                       m.pose_time_ms, m.processing_time_ms])
        for d in m.detections:
            self._row('detections', [stamp_s(m.header), d.marker_id, d.distance_m,
                                     m.processing_time_ms])

    # Nav2's collision monitor only listens to this topic while a network drives, others always may
    def _controller(self) -> str:
        listeners = self.get_subscriptions_info_by_topic('/cmd_vel_policy')
        names = {listener.node_name for listener in listeners}
        return self._network if 'collision_monitor' in names else 'nav2'

    # Asks until policy_node is there, and never gets an answer when Nav2 drives itself
    def _ask_for_network(self):
        if self._policy.services_are_ready():
            self._ask.cancel()
            self._policy.get_parameters(['model'], self._on_network)

    def _on_network(self, reply):
        self._network = pathlib.Path(reply.result().values[0].string_value).stem

    def _on_scan(self, m):
        self._row('room', [stamp_s(m.header),
                           room_around(m.ranges, m.angle_min, m.angle_increment)])

    def _on_amcl(self, m):
        p, c = m.pose.pose, m.pose.covariance
        self._row('amcl_pose', [stamp_s(m.header), p.position.x, p.position.y,
                                yaw(p.orientation), c[0], c[7], c[35]])

    def _on_odom(self, name, m):
        p = m.pose.pose
        self._row(name, [stamp_s(m.header), p.position.x, p.position.y, yaw(p.orientation)])

    # The pose Nav2 drives by, which is AMCL's correction of about 1 s ago on top of the odometry
    # AMCL dates its corrections 1 s ahead, so that nobody has to wait for them
    def _on_pose_timer(self):
        try:
            pose = self._transforms.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            # Not localised yet
            return
        place = pose.transform.translation
        self._row('nav2_pose', [stamp_s(pose.header), place.x, place.y,
                                yaw(pose.transform.rotation)])

    def close(self):
        for f in self._files:
            f.close()


def main():
    # Ctrl+C waits until a message is written, halfway through one it would end in an error
    asked_to_end = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: asked_to_end.set())

    parser = argparse.ArgumentParser(description='Record run to CSV files in eval/runs/<run_id>')
    parser.add_argument('--run-id', default=dt.datetime.now().strftime('%Y%m%d-%H%M%S'))
    args = parser.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Recorder(RUNS_DIR / args.run_id)
    try:
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        while not asked_to_end.is_set():
            executor.spin_once(timeout_sec=0.2)
    except ExternalShutdownException:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
