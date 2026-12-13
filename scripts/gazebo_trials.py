#!/usr/bin/env python3
"""Run repeated Gazebo trials in parallel and summarize them. Run inside the ROS 2 environment.

Each trial gets its own ROS_DOMAIN_ID and IGN_PARTITION so parallel runs cannot hear
each other. A trial that fails validation is retried once with the same seed.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]; sys.path.insert(0,str(ROOT/'src'))
from localization.events import write_json
MODES=['wheel_only','wheel_imu','ble_wheel','fused']
WRONG_START='4,3,3.14159'
CONDITIONS=[('nominal','0,0,0'),('beacon_outage','0,0,0'),('miscalibration','0,0,0'),('wheel_slip','0,0,0'),('nominal',WRONG_START)]


def trial(args):
    index,scenario,error,seed,duration,out=args
    name=f"{scenario}{'_wrong_start' if error!='0,0,0' else ''}_{duration:g}s_seed{seed}"
    folder=out/name
    for attempt in [1,2]:
        env=os.environ|{'LOCALIZATION_OUTPUT_DIR':str(folder),'ROS_DOMAIN_ID':str(100+index),'IGN_PARTITION':f'trial_{index}'}
        r=subprocess.run(['bash',str(ROOT/'ros2/run_gazebo.sh'),'headless',str(duration),scenario,str(seed),error],
                         env=env,capture_output=True,text=True)
        if r.returncode==0:
            break
        print(f'{name}: attempt {attempt} failed: {r.stdout.strip().splitlines()[-1:]} {r.stderr.strip().splitlines()[-1:]}',flush=True)
    else:
        return {'name':name,'scenario':scenario,'initial_pose_error':error,'seed':seed,'duration_s':duration,'status':'failed'}
    m=json.loads((folder/'metrics.json').read_text())
    print(f"{name}: fused {m['fused']['rmse_m']:.3f} m, wheel_imu {m['wheel_imu']['rmse_m']:.3f} m",flush=True)
    return {'name':name,'scenario':scenario,'initial_pose_error':error,'seed':seed,'duration_s':duration,'status':'complete',
            'attempts':attempt,'rmse_m':{k:m[k]['rmse_m'] for k in MODES},'final_error_m':{k:m[k]['final_error_m'] for k in MODES},
            'diagnostics':{k:m['diagnostics'][k] for k in ['slip_detected_s','pose_searches','handover_times_s','late_packets','rollbacks','position_95pct_ellipse_coverage']}}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trials',type=int,default=5); p.add_argument('--duration',type=float,default=300)
    p.add_argument('--long-trials',type=int,default=3,help='extra nominal runs of --long-duration')
    p.add_argument('--long-duration',type=float,default=1200); p.add_argument('--parallel',type=int,default=6)
    p.add_argument('--output',type=Path,default=ROOT/'results/localization/gazebo_trials'); a=p.parse_args()
    jobs=[(scenario,error,seed,a.duration) for scenario,error in CONDITIONS for seed in range(7,7+a.trials)]
    jobs+=[('nominal','0,0,0',seed,a.long_duration) for seed in range(7,7+a.long_trials)]
    jobs.sort(key=lambda j:-j[3])  # Long runs first.
    a.output.mkdir(parents=True,exist_ok=True)
    with ThreadPoolExecutor(a.parallel) as pool:
        rows=list(pool.map(trial,[(i,*j,a.output) for i,j in enumerate(jobs)]))
    summary=[]
    for scenario,error,duration in sorted({(r['scenario'],r['initial_pose_error'],r['duration_s']) for r in rows}):
        group=[r for r in rows if (r['scenario'],r['initial_pose_error'],r['duration_s'])==(scenario,error,duration) and r['status']=='complete']
        if not group: continue
        summary.append({'scenario':scenario,'initial_pose_error':error,'duration_s':duration,'trials':len(group),
            'rmse_mean_m':{k:float(np.mean([r['rmse_m'][k] for r in group])) for k in MODES},
            'rmse_sd_m':{k:float(np.std([r['rmse_m'][k] for r in group],ddof=1)) if len(group)>1 else 0. for k in MODES},
            'fused_better_than_wheel_imu':sum(r['rmse_m']['fused']<r['rmse_m']['wheel_imu'] for r in group),
            'slip_detected_mean_s':float(np.mean([r['diagnostics']['slip_detected_s'] for r in group]))})
    write_json(a.output/'summary.json',{'status':'complete' if all(r['status']=='complete' for r in rows) else 'partial',
        'failed':[r['name'] for r in rows if r['status']!='complete'],'summary':summary,'trials':rows})
    print(json.dumps(summary,indent=1))


if __name__=='__main__': main()
