#!/usr/bin/env python3
"""Record BLE RSSI at tape-measured distances (run on the Raspberry Pi receiver).

  pip install bleak
  python3 scripts/ble_survey.py --beacons config/ble_beacons.json --output data/real/survey.jsonl

For each beacon ID and distance you type, the script records every advertisement from
that beacon for --seconds, then asks for the next one. Cover each beacon at several
distances across the range the robot will see (for example 0.5, 1, 2, 3, 5, 8 and
12 m). Keep the receiver at the robot's antenna height and the beacons where they will
be mounted. Measure the straight-line
distance from receiver antenna to beacon. Each line of the output is one advertisement:
  {"t": unix seconds, "session": ..., "beacon_id": "B01", "address": ..., "rssi_dbm": -63,
   "distance_m": 2.0, "note": ...}
Run it again on another day (new --session) to measure how much RSSI shifts between
sessions; that shift is what the filter's beacon offset states must absorb.
"""
import argparse
import asyncio
import json
from pathlib import Path
import sys
import time
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT/'src'))
from localization.beacon_map import load_beacons, identify


async def record(lookup, seconds, write):
    from bleak import BleakScanner

    def seen(device, advertisement):
        identity = identify(lookup, device.address, advertisement.local_name)
        if identity:
            write(identity, device.address, advertisement.rssi)
    # DuplicateData keeps BlueZ from reporting each beacon only once per scan.
    scanner = BleakScanner(detection_callback=seen, scanning_mode='active', bluez={'filters': {'DuplicateData': True}})
    await scanner.start(); await asyncio.sleep(seconds); await scanner.stop()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--beacons', type=Path, required=True); p.add_argument('--output', type=Path, required=True)
    p.add_argument('--session', default=time.strftime('%Y%m%d_%H%M')); p.add_argument('--seconds', type=float, default=60)
    a = p.parse_args(); lookup = load_beacons(a.beacons)
    a.output.parent.mkdir(parents=True, exist_ok=True)
    with a.output.open('a') as f:
        while True:
            text = input('Beacon ID and distance in metres, for example "B01 2.0" (blank to stop): ').split()
            if not text:
                break
            target, distance = text[0], float(text[1])
            if target not in lookup.values():
                print('Unknown beacon', target); continue
            note = input('Note (optional, for example "line of sight"): ').strip()
            counts = {}

            def write(identity, address, rssi):
                if identity != target:
                    return
                counts[identity] = counts.get(identity, 0)+1
                f.write(json.dumps({'t': time.time(), 'session': a.session, 'beacon_id': identity, 'address': address,
                                    'rssi_dbm': float(rssi), 'distance_m': distance, 'note': note})+'\n')
            asyncio.run(record(lookup, a.seconds, write)); f.flush()
            print(f'Recorded {counts or "nothing"} at {distance:g} m')


if __name__ == '__main__':
    main()
