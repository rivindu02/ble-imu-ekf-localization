#!/usr/bin/env python3
"""Score a Gazebo recording: align ground truth to the fusion clock and compute metrics."""
import argparse
import json
from pathlib import Path
import platform
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]; sys.path.insert(0,str(ROOT/'src'))
from localization.events import write_json,fingerprint
from localization.evaluation import metrics
from localization.replay import MODES
p=argparse.ArgumentParser(); p.add_argument('run',type=Path); p.add_argument('--scenario',default='nominal')
p.add_argument('--seed',type=int,default=7); p.add_argument('--initial-pose-error',default='0,0,0'); a=p.parse_args()
fusion=json.loads((a.run/'fusion_manifest.json').read_text())
manifest={'schema_version':2,'status':fusion['status'],'scenario':a.scenario,'seed':a.seed,
          'initial_pose_error':[float(v) for v in a.initial_pose_error.split(',')],
          'clock':'Gazebo simulation seconds from the first sensor message','simulator':'Ignition Gazebo Fortress',
          'messages':fusion['messages'],'duration_s':fusion['duration_s'],'reorder_hold_s':fusion['reorder_hold_s'],
          'max_delay_s':fusion['max_delay_s'],'python':platform.python_version(),'numpy':np.__version__,
          'source_hash':fingerprint({f.name:f.read_text() for f in sorted((ROOT/'src/localization').glob('*.py'))})}
if fusion['status']=='complete':
    truth=np.loadtxt(a.run/'truth_absolute.csv',delimiter=',',skiprows=1,ndmin=2)
    truth[:,0]-=fusion['epoch_s']
    truth=truth[np.r_[True,np.diff(truth[:,0])>0]]  # Drop repeated stamps.
    truth=np.column_stack([truth,np.zeros(len(truth))])  # Gyro bias truth is not available.
    z=dict(np.load(a.run/'recording.npz')); keep=z['time']<=truth[-1,0]
    states={m:z[m][keep] for m in MODES}
    scored=metrics(z['time'][keep],states,z['covariance'][keep],truth,json.loads((a.run/'engine_summary.json').read_text()))
    np.savez_compressed(a.run/'recording.npz',**z,truth=truth)
    write_json(a.run/'metrics.json',scored)
    print(json.dumps({m:round(scored[m]['rmse_m'],3) for m in MODES if 'rmse_m' in scored[m]}))
write_json(a.run/'manifest.json',manifest)
