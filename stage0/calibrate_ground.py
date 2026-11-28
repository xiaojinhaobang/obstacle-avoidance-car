#!/usr/bin/env python3
"""Ground calibration using independent distance and turn references, never odom as its own truth."""
import argparse
import json
import math
from pathlib import Path
import yaml


def load_trace(path):
    d = json.loads(Path(path).read_text())
    if d['fault'] or len(d['trace']) < 10: raise ValueError('faulty or insufficient increment capture')
    return sum(x[1] for x in d['trace']), sum(x[2] for x in d['trace'])


def main():
    p = argparse.ArgumentParser(); p.add_argument('--facts', required=True)
    p.add_argument('--straight', required=True); p.add_argument('--cw', required=True); p.add_argument('--ccw', required=True)
    p.add_argument('--measured-straight-m', required=True, type=float)
    p.add_argument('--cw-reference-rad', required=True, type=float); p.add_argument('--ccw-reference-rad', required=True, type=float)
    p.add_argument('--independent-references-confirmed', action='store_true')
    a = p.parse_args(); path = Path(a.facts); f = yaml.safe_load(path.read_text(encoding='utf-8-sig'))
    if not a.independent_references_confirmed: raise ValueError('independent measured distance/angles required')
    if not f['stage0_candidate'].get('encoder_resolution_physically_verified'): raise ValueError('counts/revolution not physically verified; refuse fabricated wheel diameters')
    if not (a.measured_straight_m > 0 and a.cw_reference_rad < 0 < a.ccw_reference_rad): raise ValueError('invalid external references')
    l,r = load_trace(a.straight)
    if min(l,r) <= 0: raise ValueError('straight reference requires both wheels forward')
    # Straight capture must be independently confirmed straight, not merely nominal cmd_vel.
    left_step,right_step = a.measured_straight_m/l,a.measured_straight_m/r
    tracks=[]
    for file,angle in [(a.cw,a.cw_reference_rad),(a.ccw,a.ccw_reference_rad)]:
        dl,dr=load_trace(file); track=(dr*right_step-dl*left_step)/angle
        if track <= 0: raise ValueError('encoder/reference sign mismatch')
        tracks.append(track)
    if abs(tracks[0]-tracks[1])/sum(tracks)*2 > 0.1: raise ValueError('CW/CCW effective track differs >10%; repeat ground test, do not average away slip')
    ticks=f['stage0_candidate']['encoder_ticks_per_revolution_initial']
    c={'left_radius_m':left_step*ticks/(2*math.pi),'right_radius_m':right_step*ticks/(2*math.pi),'track_m':sum(tracks)/2,
       'effective_track_cw_ccw_m':tracks,'geometry_calibrated':True,
       'reference_files':[a.straight,a.cw,a.ccw],'distance_reference_m':a.measured_straight_m,'angles_reference_rad':[a.cw_reference_rad,a.ccw_reference_rad],
       'scope':'effective ground kinematics at measured test conditions; precision acceptance still separate'}
    backup=path.with_suffix('.pre-ground-calibration.yaml')
    if backup.exists(): raise FileExistsError('preserve earlier calibration backup; choose a fresh facts copy')
    backup.write_text(path.read_text(encoding='utf-8-sig'))
    f['stage0_candidate'].update(c);f['stage0_ground_calibration']=c
    path.write_text(yaml.safe_dump(f,allow_unicode=True,sort_keys=False));print(json.dumps(c,indent=2))

if __name__ == '__main__': main()
