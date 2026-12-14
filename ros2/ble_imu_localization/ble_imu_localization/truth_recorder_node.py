"""Simulation only: record Gazebo ground truth for offline scoring and show it in RViz."""
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from .gazebo_sensors_node import yaw


class TruthRecorder(Node):
    def __init__(self):
        super().__init__('truth_recorder')
        out = self.declare_parameter('record_dir', '').value
        self.file = None
        if out:
            Path(out).mkdir(parents=True, exist_ok=True)
            self.file = (Path(out)/'truth_absolute.csv').open('w')
            self.file.write('stamp_s,x,y,yaw\n')
        self.path = PathMsg(); self.pub = self.create_publisher(PathMsg, 'truth_path', 10)
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 50)

    def on_truth(self, msg):
        p = msg.pose.pose; t = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if self.file:
            self.file.write(f'{t:.6f},{p.position.x:.6f},{p.position.y:.6f},{yaw(p.orientation):.6f}\n'); self.file.flush()
        pose = PoseStamped(); pose.header = msg.header; pose.header.frame_id = 'map'; pose.pose = p
        self.path.header = pose.header; self.path.poses.append(pose); self.path.poses = self.path.poses[-3000:]
        self.pub.publish(self.path)


def main():
    rclpy.init()
    node = TruthRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.file:
            node.file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
