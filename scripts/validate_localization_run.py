#!/usr/bin/env python3
"""Check completeness of a Gazebo run, not just process exit status."""
import argparse
import json
from pathlib import Path
import numpy as np
p=argparse.ArgumentParser(); p.add_argument('run',type=Path); a=p.parse_args()
m=json.loads((a.run/'manifest.json').read_text())
if m['status']!='complete': raise SystemExit('Run incomplete')
if not m['messages']['imu'] or not m['messages']['encoder'] or not m['messages']['ble']: raise SystemExit('Missing required sensors')
s=np.load(a.run/'recording.npz')
if len(s['time'])<10 or not np.all(np.diff(s['time'])>0): raise SystemExit('Invalid trajectory timestamps')
if not np.isfinite(s['fused']).all(): raise SystemExit('Nonfinite fused trajectory')
if np.linalg.eigvalsh(s['covariance']).min() < -1e-9: raise SystemExit('Non-PSD covariance')
if s['truth'][-1,0]<s['time'][-1]-1: raise SystemExit('Ground truth ends before the estimates')
if np.sum(np.linalg.norm(np.diff(s['truth'][:,1:3],axis=0),axis=1))<1: raise SystemExit('Robot did not move')
metrics=json.loads((a.run/'metrics.json').read_text())
accepted=[r for r in json.loads((a.run/'engine_summary.json').read_text())['innovations'] if r['accepted']]
if len({r['beacon_id'] for r in accepted})<3: raise SystemExit('Fewer than three distinct beacons supplied accepted updates')
print(f"Validated {a.run.name}: native IMU, encoders, BLE updates, trajectory, covariance; fused RMSE {metrics['fused']['rmse_m']:.3f} m")
