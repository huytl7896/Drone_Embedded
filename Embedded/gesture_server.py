#!/usr/bin/env python3
"""Cyton acquisition/classification on Jetson; JSON telemetry over SSH-forwarded TCP."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import argparse,csv,json,re,select,socket,time
from pathlib import Path
import numpy as np
from brainflow.board_shim import BoardShim,BrainFlowInputParams,BoardIds
from emg_core import LABELS,Processor,fit

from cyton_settings import configure

def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=18765);p.add_argument('--serial',default='/dev/ttyUSB0');p.add_argument('--synthetic',action='store_true');args=p.parse_args()
    directory=Path(__file__).resolve().parent/'sessions'/time.strftime('%Y%m%d-%H%M%S');directory.mkdir(parents=True,exist_ok=False)
    server=socket.socket();server.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1);server.bind(('127.0.0.1',args.port));server.listen(1)
    print(f'Waiting for UI on localhost:{args.port}',flush=True)
    client,_=server.accept();client.setblocking(False);board=None;prepared=False;started=False
    def send(d):
        payload=(json.dumps(d,allow_nan=False)+'\n').encode()
        client.setblocking(True);client.settimeout(.3)
        try:client.sendall(payload)
        finally:client.settimeout(None);client.setblocking(False)
    try:
        send(dict(state='CONNECTING',gesture='WAITING',message='Opening Cyton dongle'))
        bid=BoardIds.SYNTHETIC_BOARD.value if args.synthetic else BoardIds.CYTON_BOARD.value
        params=BrainFlowInputParams();params.serial_port=args.serial;board=BoardShim(bid,params)
        for attempt in range(3):
            send(dict(state='CONNECTING',gesture='WAITING',message=f'Connecting to Cyton {attempt+1}/3. Keep board powered and near dongle.'))
            try:board.prepare_session();prepared=True;break
            except Exception:
                try:board.release_session()
                except Exception:pass
                if attempt==2:raise
                time.sleep(2)
        hardware={} if args.synthetic else configure(board,directory,lambda msg:send(dict(state="CONFIGURING",gesture="WAITING",message=msg)))
        send(dict(state='CONFIGURED',gesture='WAITING',message='CH1–CH4 ON · Bias Include OFF · SRB2 OFF · CH5–CH8 OFF',hardware=hardware,synthetic=args.synthetic))
        channels=BoardShim.get_eeg_channels(bid)[:4];ts=BoardShim.get_timestamp_channel(bid);counter=BoardShim.get_package_num_channel(bid)
        board.start_stream();started=True
        proc=Processor();captures={};capture=None;rows=[];model=None;capture_start=0;candidate=None;candidate_start=0;gesture='UNCALIBRATED';last_data=time.monotonic();last_status=0;buffer=b'';count=0;gaps=0;previous=None;running=True;note='Capture each gesture: 2 s preparation + 8 s hold';window_start=time.monotonic();n_rate=0;rate=0
        with (directory/'raw.csv').open('w',newline='') as raw:
            writer=csv.writer(raw);writer.writerow(['timestamp_unix','sample_counter','capture_label','CH1_uV','CH2_uV','CH3_uV','CH4_uV'])
            while running:
                now=time.monotonic()
                if select.select([client],[],[],0)[0]:
                    b=client.recv(8192)
                    if not b:break
                    buffer+=b
                    if len(buffer)>65536:raise ValueError('Command too large')
                    while b'\n' in buffer:
                        line,buffer=buffer.split(b'\n',1);cmd=json.loads(line)
                        if cmd.get('action')=='stop':running=False
                        elif cmd.get('action')=='reset':captures={};capture=None;rows=[];model=None;gesture='UNCALIBRATED';note='Calibration reset'
                        elif cmd.get('action')=='capture' and cmd.get('label') in LABELS:
                            if now-last_data>.5:note='No fresh EMG data; wait before capture'
                            else:capture=cmd['label'];capture_start=now;rows=[];candidate=None;gesture='CALIBRATING';note='Prepare, then hold'
                data=board.get_board_data()
                if data.shape[1]:
                    idx=data[counter].astype(int);bad=int(np.count_nonzero(np.diff(idx)%256!=1))+(int((idx[0]-previous)%256!=1) if previous is not None else 0);previous=int(idx[-1]);gaps+=bad
                    if bad or now-last_data>.5:
                        proc.reset();candidate=None
                        if capture:capture=None;rows=[];note='Capture aborted: sample gap. Repeat gesture.'
                        gesture='WARMUP'
                    last_data=now;count+=data.shape[1];n_rate+=data.shape[1];x=data[channels].T
                    writer.writerows([[float(data[ts,i]),int(idx[i]),capture or '',*x[i].tolist()] for i in range(len(x))])
                    for f in proc.feed(x):
                        if capture:
                            if now-capture_start>=2.3:rows.append(f)
                        elif model is not None:
                            pred=LABELS[int(model.predict([f])[0])]
                            if pred!=candidate:candidate=pred;candidate_start=now;gesture='TRANSITION'
                            elif now-candidate_start>=.25:gesture=pred
                        else:gesture='UNCALIBRATED'
                if now-window_start>=1:rate=n_rate/(now-window_start);window_start=now;n_rate=0
                if capture and now-capture_start>=10:
                    if len(rows)>=20:
                        captures[capture]=np.asarray(rows);np.savez(directory/'calibration.npz',**captures)
                        if len(captures)==3:model=fit(captures);gesture='TRANSITION';note='LIVE CALIBRATION ACTIVE · Test fresh gestures in a different order'
                        else:gesture='UNCALIBRATED';note='Captured '+', '.join(captures)+'; capture remaining gestures'
                    else:note='Too few windows; repeat this gesture';gesture='UNCALIBRATED'
                    capture=None;rows=[];candidate=None
                fresh=now-last_data<=.5
                if not fresh:
                    proc.reset();candidate=None;gesture='WAITING'
                    if capture:capture=None;rows=[];note='Capture aborted: stale stream'
                if now-last_status>=.1:
                    elapsed=now-capture_start
                    progress=(f'{capture}: PREPARE {max(0,2-elapsed):.1f}s' if elapsed<2 else f'{capture}: HOLD {max(0,10-elapsed):.1f}s') if capture else note
                    send(dict(state='LIVE' if fresh else 'STALE',gesture=gesture,message=progress,rms=proc.rms.tolist(),samples=count,sample_rate=rate,gaps=gaps,captured=list(captures),synthetic=args.synthetic));last_status=now;raw.flush()
                time.sleep(.01)
    except (BrokenPipeError,ConnectionError,socket.timeout):print('UI disconnected',flush=True)
    except Exception as e:
        try:send(dict(state='ERROR',gesture='WAITING',message=str(e)))
        except Exception:pass
        raise
    finally:
        if started:board.stop_stream()
        if prepared:board.release_session()
        client.close();server.close();print('Stopped; serial port released',flush=True)
if __name__=='__main__':main()
