"""Fuse wheel speed, IMU yaw rate and BLE RSSI into a map-frame pose.

Inputs (typed, header stamps are acquisition times):
  imu         sensor_msgs/Imu                 gyro z, bias already present
  wheel_twist geometry_msgs/TwistStamped      encoder speed (linear.x) and yaw rate (angular.z)
  ble_rssi    ble_localization_msgs/BleRssi   one advertisement per message
Outputs:
  odom        nav_msgs/Odometry               fused pose and 2D pose covariance, frame map
  path        nav_msgs/Path                   fused track
  status      ble_localization_msgs/FilterStatus
  markers     visualization_msgs/MarkerArray  beacons and the 95% position ellipse

The robot must stay still for stationary_calibration_s after the first message;
the mean gyro over that time is the initial gyro bias. With record_dir set, the
node saves every event and estimate so the run can be replayed and scored offline.
"""
import json
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped, PoseStamped, Point
from nav_msgs.msg import Odometry, Path as PathMsg
from sensor_msgs.msg import Imu
from visualization_msgs.msg import Marker, MarkerArray
from ble_localization_msgs.msg import BleRssi, FilterStatus
from localization.events import load_config, estimator_config, event, ReorderBuffer, write_json, write_events, fingerprint
from localization.evaluation import engine_summary
from localization.replay import FusionEngine, MODES


def seconds(stamp):
    return stamp.sec+stamp.nanosec*1e-9


class FusionNode(Node):
    def __init__(self):
        super().__init__('ble_imu_fusion')
        share = Path(get_package_share_directory('ble_imu_localization'))
        p = {name: self.declare_parameter(name, default).value for name, default in [
            ('config_file', str(share/'config/localization.json')),
            ('calibration_file', str(share/'config/calibration.json')),
            ('reorder_hold_s', .1), ('stationary_calibration_s', 2.), ('initial_pose', [0., 0., 0.]),
            ('override_initial_pose', False), ('record_dir', ''), ('duration_s', 0.),
            ('map_frame', 'map'), ('base_frame', 'base_link')]}
        self.p = p
        self.config = estimator_config(load_config(p['config_file']))
        if p['override_initial_pose']:
            self.config['start'] = [float(v) for v in p['initial_pose']]
        self.cal = json.loads(Path(p['calibration_file']).read_text())
        self.buffer = ReorderBuffer(p['reorder_hold_s'])
        self.engine = None; self.epoch = None; self.seq = 0; self.gyros = []
        self.events = []; self.times = []; self.rows = []; self.cov = []; self.done = False
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, 'wheel_twist', self.on_wheels, 50)
        self.create_subscription(BleRssi, 'ble_rssi', self.on_ble, 50)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 20)
        self.path_pub = self.create_publisher(PathMsg, 'path', 10)
        self.status_pub = self.create_publisher(FilterStatus, 'status', 20)
        self.marker_pub = self.create_publisher(MarkerArray, 'markers', 10)
        self.path = PathMsg(); self.path.header.frame_id = p['map_frame']
        self.get_logger().info(f'Hold the robot still for {p["stationary_calibration_s"]:g} s after the first sensor message.')

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def receive(self, stamp, kind, payload):
        if self.done:
            return
        t = seconds(stamp)
        if self.epoch is None:
            self.epoch = t
        if t < self.epoch:
            return
        e = event(t-self.epoch, self.seq, kind, payload); self.seq += 1
        e['delivery_t'] = max(e['t'], self.now()-self.epoch)
        for ready in self.buffer.push(e):
            self.fuse(ready)
        if self.p['duration_s'] > 0 and self.now()-self.epoch >= self.p['duration_s']:
            self.finish()

    def on_imu(self, msg):
        a, w = msg.linear_acceleration, msg.angular_velocity
        self.receive(msg.header.stamp, 'imu', {'ax': a.x, 'ay': a.y, 'az': a.z, 'gx': w.x, 'gy': w.y, 'gz': w.z})

    def on_wheels(self, msg):
        self.receive(msg.header.stamp, 'encoder', {'speed_mps': msg.twist.linear.x, 'yaw_rate_radps': msg.twist.angular.z})

    def on_ble(self, msg):
        self.receive(msg.header.stamp, 'ble', {'beacon_id': msg.beacon_id, 'rssi_dbm': msg.rssi_dbm})

    def fuse(self, e):
        self.events.append(e)
        calibration = self.p['stationary_calibration_s']
        if e['t'] < calibration:
            if e['kind'] == 'imu':
                self.gyros.append(e['payload']['gz'])
            return
        if self.engine is None:
            if not self.gyros:
                self.get_logger().error('No IMU data during stationary calibration; not fusing'); return
            self.engine = FusionEngine(self.config, self.cal, float(np.mean(self.gyros)))
        # The reorder buffer releases events in time order, but delivery time must not regress.
        e = dict(e, delivery_t=max(e['delivery_t'], self.engine.delivery_time))
        self.engine.process(e)
        if e['kind'] == 'encoder' and self.engine.time == e['t'] and (not self.times or e['t'] > self.times[-1]):
            self.publish(e['t'])

    def publish(self, t):
        states = self.engine.snapshot(t); fused = self.engine.filters['fused']; P = fused.pose_covariance()
        self.times.append(t); self.rows.append(states); self.cov.append(P)
        stamp = rclpy.time.Time(seconds=t+self.epoch).to_msg()
        odom = Odometry(); odom.header.stamp = stamp; odom.header.frame_id = self.p['map_frame']
        odom.child_frame_id = self.p['base_frame']; x = states['fused']
        odom.pose.pose.position.x, odom.pose.pose.position.y = float(x[0]), float(x[1])
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = float(np.sin(x[2]/2)), float(np.cos(x[2]/2))
        cov = np.zeros((6, 6)); index = [0, 1, 5]
        cov[np.ix_(index, index)] = P[:3, :3]; cov[[2, 3, 4], [2, 3, 4]] = 1e6
        odom.pose.covariance = cov.ravel().tolist(); self.odom_pub.publish(odom)
        pose = PoseStamped(); pose.header = odom.header; pose.pose = odom.pose.pose
        self.path.header.stamp = stamp; self.path.poses.append(pose); self.path.poses = self.path.poses[-3000:]
        self.path_pub.publish(self.path)
        diag = fused.diagnostics; recovery = self.engine.recovery; offsets = fused.offsets()
        status = FilterStatus(); status.header = odom.header
        status.ble_updates_accepted = sum(d['accepted'] for d in diag)
        status.ble_updates_rejected = len(diag)-status.ble_updates_accepted
        status.late_rejected = self.engine.late; status.rollbacks = self.engine.rollbacks
        status.unknown_beacons = self.engine.unknown
        status.slip_detected = bool(abs(self.engine.yaw_disagreement-self.engine.yaw_baseline) > self.config['filter']['slip_yaw_rate_radps'])
        status.pose_search_active = bool(recovery and recovery.search is not None)
        status.pose_searches = recovery.searches if recovery else 0
        status.handovers = len(recovery.handovers) if recovery else 0
        status.beacon_ids = list(offsets); status.beacon_offsets_db = list(offsets.values())
        self.status_pub.publish(status)
        self.publish_markers(odom.header, x, P)

    def publish_markers(self, header, x, P):
        markers = MarkerArray()
        for i, b in enumerate(self.config['beacons']):
            m = Marker(); m.header = header; m.ns = 'beacons'; m.id = i; m.type = Marker.SPHERE
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, b['xyz'])
            m.pose.orientation.w = 1.; m.scale.x = m.scale.y = m.scale.z = .3; m.color.g = .7; m.color.a = 1.
            markers.markers.append(m)
        ellipse = Marker(); ellipse.header = header; ellipse.ns = 'position_95pct'; ellipse.type = Marker.LINE_STRIP
        ellipse.pose.orientation.w = 1.; ellipse.scale.x = .03; ellipse.color.b = 1.; ellipse.color.a = .8
        values, vectors = np.linalg.eigh(P[:2, :2])
        for angle in np.linspace(0, 2*np.pi, 50):
            xy = x[:2]+vectors@(np.sqrt(np.maximum(values, 0)*5.991)*[np.cos(angle), np.sin(angle)])
            ellipse.points.append(Point(x=float(xy[0]), y=float(xy[1]), z=.2))
        markers.markers.append(ellipse); self.marker_pub.publish(markers)

    def finish(self):
        """Save the recording, if asked, and stop. Called once."""
        if self.done:
            return
        self.done = True
        if self.p['record_dir']:
            self.save(Path(self.p['record_dir']))
        raise SystemExit(0)

    def save(self, out):
        out.mkdir(parents=True, exist_ok=True)
        write_events(out/'events.jsonl', self.events)
        write_json(out/'estimator_config.json', self.config); write_json(out/'calibration.json', self.cal)
        complete = self.engine is not None and len(self.rows) > 10
        if complete:
            np.savez_compressed(out/'recording.npz', time=np.array(self.times), covariance=np.array(self.cov),
                                **{m: np.array([r[m] for r in self.rows]) for m in MODES})
            write_json(out/'engine_summary.json', engine_summary(self.engine))
        counts = {k: sum(e['kind'] == k for e in self.events) for k in ['imu', 'encoder', 'ble']}
        write_json(out/'fusion_manifest.json', {
            'schema_version': 1, 'status': 'complete' if complete else 'partial', 'epoch_s': self.epoch,
            'duration_s': self.times[-1] if self.times else 0., 'messages': counts,
            'reorder_hold_s': self.p['reorder_hold_s'], 'max_delay_s': self.config['filter']['max_delay_s'],
            'initial_pose': self.config['start'], 'calibration_hash': fingerprint(self.cal)})
        self.get_logger().info(f'Saved {len(self.rows)} estimates to {out}')


def main():
    rclpy.init()
    node = FusionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if not node.done and node.p['record_dir']:
            node.done = True; node.save(Path(node.p['record_dir']))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
