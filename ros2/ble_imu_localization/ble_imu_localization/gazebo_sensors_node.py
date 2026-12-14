"""Simulation only: turn Gazebo topics into the sensor messages a real robot would give.

- gz_imu (native Gazebo IMU) gets the configured gyro bias added and goes out as imu.
- gz_wheel_odometry (diff-drive wheel odometry) gets encoder scale, bias and noise and
  goes out as wheel_twist.
- ble_rssi is synthesized from ground truth with the log-distance model.
- A scripted controller drives a circle from ground truth. It is not part of localization.

Scenarios change only these sensor streams: beacon_outage (no BLE 25-45 s),
miscalibration (every RSSI 4 dB low), wheel_slip (encoder speed x1.7 and yaw +0.04 rad/s
at 25-40 s). Ground truth never reaches the fusion node.
"""
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from ble_localization_msgs.msg import BleRssi
from localization.events import load_config
from localization.models import wrap

SCENARIOS = ['nominal', 'beacon_outage', 'miscalibration', 'wheel_slip']


def yaw(q):
    return float(np.arctan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))


class GazeboSensors(Node):
    def __init__(self):
        super().__init__('gazebo_sensors')
        share = Path(get_package_share_directory('ble_imu_localization'))
        config = self.declare_parameter('config_file', str(share/'config/localization.json')).value
        self.scenario = self.declare_parameter('scenario', 'nominal').value
        seed = self.declare_parameter('seed', 7).value
        if self.scenario not in SCENARIOS:
            raise ValueError(f'scenario must be one of {SCENARIOS}')
        self.c = load_config(config)
        self.enc_rng, self.radio_rng, self.loss_rng = [np.random.default_rng(s) for s in np.random.SeedSequence(seed).spawn(3)]
        self.pose = None; self.start = None; self.beacon_index = 0
        self.imu_pub = self.create_publisher(Imu, 'imu', qos_profile_sensor_data)
        self.wheel_pub = self.create_publisher(TwistStamped, 'wheel_twist', 50)
        self.ble_pub = self.create_publisher(BleRssi, 'ble_rssi', 50)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 20)
        self.create_subscription(Imu, 'gz_imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'gz_wheel_odometry', self.on_wheels, 50)
        self.create_timer(.05, self.drive)
        self.create_timer(self.c['radio']['period_s']/len(self.c['beacons']), self.radio)

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def elapsed(self):
        return self.now()-self.start if self.start is not None else 0.

    def on_truth(self, msg):
        p = msg.pose.pose
        self.pose = np.array([p.position.x, p.position.y, yaw(p.orientation)])

    def on_imu(self, msg):
        if self.start is None:
            self.start = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        msg.angular_velocity.z += self.c['imu']['gyro_bias_radps']
        msg.header.frame_id = 'base_link'; self.imu_pub.publish(msg)

    def on_wheels(self, msg):
        if self.start is None:
            return
        e = self.c['encoder']
        speed = msg.twist.twist.linear.x*e['speed_scale']+self.enc_rng.normal(0, e['speed_sigma_mps'])
        rate = msg.twist.twist.angular.z+e['yaw_bias_radps']+self.enc_rng.normal(0, e['yaw_sigma_radps'])
        if self.scenario == 'wheel_slip' and 25 <= self.elapsed() <= 40:
            speed *= 1.7; rate += .04
        out = TwistStamped(); out.header = msg.header; out.header.frame_id = 'base_link'
        out.twist.linear.x, out.twist.angular.z = float(speed), float(rate)
        self.wheel_pub.publish(out)

    def drive(self):
        cmd = Twist()
        if self.pose is not None and self.elapsed() > 3:
            # Circle of radius 4 m around (0, 4), steered from ground truth.
            delta = self.pose[:2]-np.array([0., 4.]); radius = np.linalg.norm(delta)
            desired = np.arctan2(delta[1], delta[0])+np.pi/2+np.arctan2(radius-4., 1.5)
            error = wrap(desired-self.pose[2])
            cmd.linear.x = .4*max(.25, np.cos(error)); cmd.angular.z = float(np.clip(.8*error, -.65, .65))
        self.cmd_pub.publish(cmd)

    def radio(self):
        if self.pose is None or self.start is None:
            return
        b = self.c['beacons'][self.beacon_index % len(self.c['beacons'])]; self.beacon_index += 1
        t = self.elapsed(); r = self.c['radio']
        noise, lost = self.radio_rng.normal(), self.loss_rng.random()
        if (self.scenario == 'beacon_outage' and 25 <= t <= 45) or lost < r['loss_probability']:
            return
        d = np.sqrt(np.sum((self.pose[:2]-b['xyz'][:2])**2)+(self.c['receiver_z_m']-b['xyz'][2])**2)
        if not r['min_distance_m'] <= d <= r['max_distance_m']:
            return
        rssi = b['p0_dbm']-10*b['n']*np.log10(d)+noise*r['sigma_dbm']-(4. if self.scenario == 'miscalibration' else 0.)
        msg = BleRssi(); msg.header.stamp = self.get_clock().now().to_msg(); msg.header.frame_id = 'base_link'
        msg.beacon_id = b['id']; msg.rssi_dbm = float(rssi); self.ble_pub.publish(msg)


def main():
    rclpy.init()
    node = GazeboSensors()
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
