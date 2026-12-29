#!/usr/bin/env python3
"""Explicit simulated flight test. Run with a disarmed flow world and no UI MSP client.
Ground truth from gz is read ONLY by this evaluator, never sent to the FC.
"""
import json
import math
import os
from pathlib import Path
from queue import Queue, Empty
import subprocess
import sys
import threading
import time
os.environ['AEROLOOP_FLOW']='1'
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from transport import Controller

STATE=Path(__file__).resolve().parents[1]/'.state-flow'
FAULTS=STATE/'faults.json'

def main():
    q=Queue(); controller=Controller(q)
    latest={}; records=[]; truth=[]; phase_name='READY'; done=threading.Event()
    controller.start()
    def heartbeat():
        while not done.wait(.04):controller.heartbeat()
    threading.Thread(target=heartbeat,daemon=True).start()
    def sample_truth():
        while not done.is_set():
            try:
                output=subprocess.run(['gz','model','-m','iris_demo','-p'],capture_output=True,text=True,timeout=2)
                pose=list(map(float,output.stdout.split()))
                if len(pose)==6:truth.append(dict(time=time.monotonic(),phase=phase_name,pose=pose))
            except (OSError,ValueError,subprocess.TimeoutExpired):pass
            done.wait(.35)
    thread=threading.Thread(target=sample_truth,daemon=True);thread.start()
    def phase(name, seconds, fault=None, **values):
        nonlocal phase_name
        phase_name=name;FAULTS.write_text(json.dumps(fault or {}));controller.update(**values)
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            try:
                event,data=q.get(timeout=.15)
                if event=='error':raise RuntimeError(data)
                if event=='telemetry':
                    latest.update(data)
                    records.append(dict(time=time.monotonic(),phase=name,**data))
                    if name!='READY' and not data['armed']:raise RuntimeError('Unexpected disarm in '+name)
                    if data.get('gps_fix'):raise RuntimeError('GPS must stay disabled')
            except Empty:pass
        print(name,{k:latest.get(k) for k in ('armed','hold_active','flow_ready','range_ready','flow_quality','altitude','range_m_fc','debug')},flush=True)
    try:
        phase('READY',3,angle=True,position_hold=True)
        if not latest.get('range_ready'):raise RuntimeError('FC ToF not ready')
        # ARM confirmation can take a few frames; perform it before flight phases.
        controller.update(armed=True,throttle=1000)
        deadline=time.monotonic()+3
        while time.monotonic()<deadline:
            event,data=q.get(timeout=.3)
            if event=='telemetry':
                latest.update(data)
                if data['armed']:break
        if not latest.get('armed'):raise RuntimeError('ARM failed: '+str(latest.get('blockers')))
        phase('CLIMB',3,throttle=1800)
        phase('HOVER',7,throttle=1500)
        phase('MOVE',3,pitch=1850)
        phase('MOVE_RIGHT',2,pitch=1500,roll=1850)
        phase('BRAKE',8,pitch=1500,roll=1500)
        phase('FLOW_LOSS',1.5,fault={'drop_flow':True})
        phase('FLOW_RECOVERY',4)
        phase('TOF_LOSS',1.5,fault={'drop_range':True})
        phase('TOF_RECOVERY',4)
        phase('TEXTURE_LOSS',1.5,fault={'blank_image':True})
        phase('TEXTURE_RECOVERY',4)
        phase('IMAGE_NOISE',2,fault={'image_noise_std':20})
        phase('NOISE_RECOVERY',3)
        phase('DESCEND',8,throttle=1150)
    finally:
        FAULTS.write_text('{}')
        controller.update(armed=False,throttle=1000,position_hold=False)
        time.sleep(.4);done.set();controller.stop();controller.join(2);thread.join(3)
        STATE.mkdir(exist_ok=True)
        (STATE/'benchmark.json').write_text(json.dumps(dict(telemetry=records,truth=truth),indent=2))
    def drift(name,last_seconds=4):
        rows=[r for r in truth if r['phase']==name]
        if not rows:return float('inf')
        rows=[r for r in rows if r['time']>=rows[-1]['time']-last_seconds]
        x,y=rows[0]['pose'][:2]
        return max(math.hypot(r['pose'][0]-x,r['pose'][1]-y) for r in rows)
    hover=[r for r in truth if r['phase']=='HOVER']
    move=[r for r in truth if r['phase']=='MOVE']
    right=[r for r in truth if r['phase']=='MOVE_RIGHT']
    settled_hover=[r for r in hover if r['time']>=hover[-1]['time']-4] if hover else []
    altitude_span=(max(r['pose'][2] for r in settled_hover)-min(r['pose'][2] for r in settled_hover)
                   if settled_hover else float('inf'))
    move_distance=(math.dist(hover[-1]['pose'][:2],move[-1]['pose'][:2])
                   if hover and move else 0.)
    right_distance=(math.dist(move[-1]['pose'][:2],right[-1]['pose'][:2])
                    if move and right else 0.)
    checks={
        'gps_disabled':all(not r.get('gps_fix') for r in records),
        'hover_drift_under_15cm':drift('HOVER')<.15,
        'hover_altitude_span_under_25cm':altitude_span<.25,
        'horizontal_command_moves_over_10cm':move_distance>.1,
        'lateral_command_moves_over_10cm':right_distance>.1,
        'settled_brake_drift_under_25cm':drift('BRAKE')<.25,
    }
    for loss,recover in [('FLOW_LOSS','FLOW_RECOVERY'),('TOF_LOSS','TOF_RECOVERY'),('TEXTURE_LOSS','TEXTURE_RECOVERY')]:
        lost=[r for r in records if r['phase']==loss]
        back=[r for r in records if r['phase']==recover]
        checks[loss.lower()+'_detected']=bool(lost) and not lost[-1].get('flow_ready')
        checks[recover.lower()]=bool(back) and bool(back[-1].get('hold_active') and back[-1].get('flow_ready'))
    summary=dict(checks=checks,hover_drift_m=drift('HOVER'),brake_drift_m=drift('BRAKE'),
                 hover_altitude_span_m=altitude_span,move_distance_m=move_distance,
                 lateral_distance_m=right_distance,
                 passed=all(checks.values()))
    (STATE/'benchmark-summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary,indent=2))
    return 0 if summary['passed'] else 1

if __name__=='__main__':sys.exit(main())
