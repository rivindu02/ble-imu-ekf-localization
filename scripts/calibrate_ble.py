#!/usr/bin/env python3
"""Fit the RSSI path-loss model to a real survey and test it on held-out data.

  python3 scripts/calibrate_ble.py data/real/survey.jsonl --output data/real/calibration.json

For each session, beacon and distance, the last --holdout fraction of samples in time
is held out, so the test uses later data than the fit. With two or more sessions, the
model fitted on the first session is also tested on each later one: the mean residual
per beacon is the shift between sessions that the filter's offset states must absorb.
The output has the same format as data/simulated/calibration/fit.json, so the fusion
node can use it through its calibration_file parameter.
"""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]; sys.path.insert(0,str(ROOT/'src'))
from localization.calibration import fit
from localization.events import write_json


def split(rows,holdout):
    """Mark the last part of each (session, beacon, distance) group, in time, as validation."""
    groups={}
    for r in rows: groups.setdefault((r['session'],r['beacon_id'],r['distance_m']),[]).append(r)
    out=[]
    for group in groups.values():
        group=sorted(group,key=lambda r:r['t']); cut=int(round(len(group)*(1-holdout)))
        out+=[dict(r,split='train' if i<cut else 'validation') for i,r in enumerate(group)]
    return out


def residuals(model,rows):
    return np.array([r['rssi_dbm']-model['p0_dbm']+10*model['n']*np.log10(r['distance_m']) for r in rows])


def report(rows,holdout):
    sessions=sorted({r['session'] for r in rows})
    fitted=fit(split(rows,holdout)); result={'calibration':fitted,'sessions':sessions,'beacons':{}}
    for identity,model in fitted['beacons'].items():
        mine=[r for r in rows if r['beacon_id']==identity]
        entry={'samples':len(mine),'distances_m':sorted({r['distance_m'] for r in mine}),
               'p0_dbm':model['p0_dbm'],'n':model['n'],'heldout_rmse_dbm':model['validation_rmse_dbm']}
        if len(sessions)>1:
            first=fit(split([r for r in rows if r['session']==sessions[0]],holdout))['beacons'].get(identity)
            if first:
                entry['shift_from_first_session_db']={s:float(np.mean(residuals(first,[r for r in mine if r['session']==s])))
                                                     for s in sessions[1:] if any(r['session']==s for r in mine)}
        result['beacons'][identity]=entry
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('survey',type=Path); p.add_argument('--output',type=Path,required=True)
    p.add_argument('--holdout',type=float,default=.2); a=p.parse_args()
    rows=[json.loads(line) for line in a.survey.read_text().splitlines() if line.strip()]
    if not 0<a.holdout<1: p.error('--holdout must be between 0 and 1')
    result=report(rows,a.holdout)
    write_json(a.output,result['calibration']); write_json(a.output.with_name(a.output.stem+'_report.json'),result)
    for identity,e in result['beacons'].items():
        shift=', '.join(f'{s}: {v:+.1f} dB' for s,v in e.get('shift_from_first_session_db',{}).items())
        print(f"{identity}: p0 {e['p0_dbm']:.1f} dBm, n {e['n']:.2f}, held-out RMSE {e['heldout_rmse_dbm']:.1f} dB, "
              f"{e['samples']} samples at {len(e['distances_m'])} distances"+(f'; shift {shift}' if shift else ''))


if __name__=='__main__': main()
