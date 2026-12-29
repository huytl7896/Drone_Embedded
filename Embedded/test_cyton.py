#!/usr/bin/env python3
"""Read Cyton USB dongle directly; no GUI, no flight commands."""
import argparse,csv,json,time
from pathlib import Path
import numpy as np
from brainflow.board_shim import BoardShim,BrainFlowInputParams,BoardIds

def main():
    p=argparse.ArgumentParser();p.add_argument('--port',default='/dev/ttyUSB0');p.add_argument('--seconds',type=float,default=10);p.add_argument('--synthetic',action='store_true');args=p.parse_args()
    if not 1<=args.seconds<=3600:p.error('--seconds must be 1–3600')
    bid=BoardIds.SYNTHETIC_BOARD.value if args.synthetic else BoardIds.CYTON_BOARD.value
    params=BrainFlowInputParams();params.serial_port=args.port
    board=BoardShim(bid,params);fs=BoardShim.get_sampling_rate(bid);channels=BoardShim.get_eeg_channels(bid);ts=BoardShim.get_timestamp_channel(bid)
    directory=Path(__file__).resolve().parent/'recordings';directory.mkdir(exist_ok=True)
    stem=('synthetic-' if args.synthetic else 'cyton-')+time.strftime('%Y%m%d-%H%M%S');path=directory/(stem+'.csv')
    chunks=[];started=False;prepared=False;interrupted=False
    try:
        print(f'Connecting: {args.port}, board={bid}, expected rate={fs} Hz',flush=True)
        board.prepare_session();prepared=True;board.start_stream();started=True
        with path.open('x',newline='') as stream:
            writer=csv.writer(stream);writer.writerow(['timestamp_unix',*[f'CH{i+1}_uV' for i in range(len(channels))]])
            start=time.monotonic();last=start
            while time.monotonic()-start<args.seconds:
                time.sleep(.1);data=board.get_board_data()
                if data.shape[1]:
                    chunks.append(data);writer.writerows(np.column_stack((data[ts],data[channels].T)))
                now=time.monotonic()
                if now-last>=1:
                    total=sum(c.shape[1] for c in chunks)
                    print(f'{now-start:.1f}s | samples={total} | avg={total/(now-start):.1f} Hz',flush=True);last=now
            board.stop_stream();started=False
            data=board.get_board_data()
            if data.shape[1]:chunks.append(data);writer.writerows(np.column_stack((data[ts],data[channels].T)))
    except KeyboardInterrupt:
        interrupted=True;print('Stopped by user',flush=True)
    finally:
        if started:board.stop_stream()
        if prepared:board.release_session()
    if not chunks:raise RuntimeError('No samples received. Check Cyton power, dongle mode and serial port.')
    data=np.concatenate(chunks,axis=1);x=data[channels];idx=data[BoardShim.get_package_num_channel(bid)]
    duration=float(data[ts,-1]-data[ts,0]);report=dict(synthetic=args.synthetic,port=args.port,sample_rate=fs,samples=data.shape[1],timestamp_duration_s=duration,observed_hz=(data.shape[1]-1)/duration if duration>0 else None,interrupted=interrupted,finite=bool(np.isfinite(x).all()),channels=len(channels),std_uV=np.std(x,axis=1).tolist(),peak_to_peak_uV=np.ptp(x,axis=1).tolist(),nonunit_counter_transitions=int(np.count_nonzero(np.diff(idx)%256!=1)),csv=str(path))
    (directory/(stem+'.json')).write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
    if not report['finite']:raise RuntimeError('Nonfinite data')
if __name__=='__main__':main()
