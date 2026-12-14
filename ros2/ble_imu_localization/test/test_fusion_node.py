"""Feed typed messages to the fusion node and check its estimate and status."""
import time
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from ble_localization_msgs.msg import BleRssi, FilterStatus
from ble_imu_localization.fusion_node import FusionNode
from localization.models import rssi_model


def test_stationary_robot_with_exact_rssi_stays_at_start():
    rclpy.init()
    try:
        fusion = FusionNode(); source = rclpy.create_node('test_source')
        imu = source.create_publisher(Imu, 'imu', 10)
        wheels = source.create_publisher(TwistStamped, 'wheel_twist', 10)
        ble = source.create_publisher(BleRssi, 'ble_rssi', 10)
        odom, status = [], []
        source.create_subscription(Odometry, 'odom', odom.append, 10)
        source.create_subscription(FilterStatus, 'status', status.append, 10)
        executor = SingleThreadedExecutor(); executor.add_node(fusion); executor.add_node(source)
        config, cal = fusion.config, fusion.cal; k = 0; end = time.monotonic()+5
        while time.monotonic() < end:
            stamp = source.get_clock().now().to_msg()
            m = Imu(); m.header.stamp = stamp; m.angular_velocity.z = .018; m.linear_acceleration.z = 9.81; imu.publish(m)
            w = TwistStamped(); w.header.stamp = stamp; wheels.publish(w)
            b = config['beacons'][k % len(config['beacons'])]; p = cal['beacons'][b['id']]
            r = BleRssi(); r.header.stamp = stamp; r.beacon_id = b['id']
            r.rssi_dbm = rssi_model(np.r_[config['start'], 0.], b['xyz'], config['receiver_z_m'], p['p0_dbm'], p['n'])[0]
            ble.publish(r); k += 1
            for _ in range(10):  # Handle every queued message before the next tick.
                executor.spin_once(timeout_sec=.005)
        assert odom, 'no estimate published'
        x = odom[-1].pose.pose.position
        assert np.hypot(x.x-config['start'][0], x.y-config['start'][1]) < .05
        assert status[-1].ble_updates_accepted > 20 and status[-1].late_rejected == 0
        assert np.allclose(status[-1].beacon_offsets_db, 0, atol=.5)
    finally:
        rclpy.shutdown()
