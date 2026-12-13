"""Publish real BLE advertisements as ble_localization_msgs/BleRssi (robot only).

Needs the bleak Python package and a BlueZ adapter, such as the Raspberry Pi 4B's
built-in Bluetooth. Parameter beacons_file maps advertisement address or local name to
beacon ID, in the format of config/ble_beacons.example.json. Advertisements from other
devices are ignored. Stamps use the node clock at reception.
"""
import asyncio
import threading
import rclpy
from rclpy.node import Node
from ble_localization_msgs.msg import BleRssi
from localization.beacon_map import load_beacons, identify


class BleScanner(Node):
    def __init__(self):
        super().__init__('ble_scanner')
        path = self.declare_parameter('beacons_file', '').value
        self.frame = self.declare_parameter('frame_id', 'base_link').value
        if not path:
            raise SystemExit('Set the beacons_file parameter')
        self.lookup = load_beacons(path)
        self.pub = self.create_publisher(BleRssi, 'ble_rssi', 50)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=lambda: asyncio.run(self.scan()), daemon=True); self.thread.start()

    def seen(self, device, advertisement):
        identity = identify(self.lookup, device.address, advertisement.local_name)
        if identity:
            msg = BleRssi(); msg.header.stamp = self.get_clock().now().to_msg(); msg.header.frame_id = self.frame
            msg.beacon_id = identity; msg.rssi_dbm = float(advertisement.rssi); self.pub.publish(msg)

    async def scan(self):
        from bleak import BleakScanner
        scanner = BleakScanner(detection_callback=self.seen, scanning_mode='active', bluez={'filters': {'DuplicateData': True}})
        await scanner.start()
        while not self.stop.is_set():
            await asyncio.sleep(.2)
        await scanner.stop()


def main():
    rclpy.init()
    node = BleScanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop.set(); node.thread.join(timeout=2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
