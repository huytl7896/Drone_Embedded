#!/usr/bin/env python3
"""Local raw-EMG classifier test; no flight output."""
import os
os.environ.setdefault('MPLCONFIGDIR','/tmp/aeroloop-mpl')
import argparse,json,socket,sys,time
from pathlib import Path
from queue import Empty
import tkinter as tk
from tkinter import ttk
import numpy as np
from scipy import signal
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler
from sklearn.svm import SVC
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from emg.analyze_recordings import load,features,WINDOW,FS
from emg.cyton import CytonSerialReader,default_cyton_port

LABELS=('RELAXED','EXTENDED','CLOSED')
BACKUP_DEFAULT=Path(__file__).resolve().parents[1]/'EMG_RAW_WORKING'/'data'/'OpenBCI-RAW-2026-11-06_13-26-30.txt'
DEFAULT=Path('/home/huy/Documents/OpenBCI_GUI/Recordings/OpenBCISession_2026-11-06_11-55-50/OpenBCI-RAW-2026-11-06_13-26-30.txt')
if not DEFAULT.is_file() and BACKUP_DEFAULT.is_file():
    DEFAULT=BACKUP_DEFAULT

def filters():
    return [signal.butter(4,[20,110],btype='bandpass',fs=FS,output='sos'),*[signal.butter(4,b,btype='bandstop',fs=FS,output='sos') for b in ([45,55],[95,105])]]

class Stream:
    def __init__(self):self.reset()
    def reset(self):self.states=None;self.pending=np.empty((0,4));self.seen=0
    def feed(self,x):
        x=np.asarray(x,dtype=float)
        if x.ndim!=2 or x.shape[1]!=4 or not np.isfinite(x).all():raise ValueError('Expected finite samples × four channels')
        if not len(x):return []
        if self.states is None:
            self.states=[signal.sosfilt_zi(filters()[0])[:,:,None]*x[0],*[np.zeros((len(s),2,4)) for s in filters()[1:]]]
        for i,s in enumerate(filters()):x,self.states[i]=signal.sosfilt(s,x,axis=0,zi=self.states[i])
        self.pending=np.concatenate((self.pending,x));out=[]
        while len(self.pending)>=WINDOW:
            w=self.pending[:WINDOW];self.pending=self.pending[WINDOW:];self.seen+=WINDOW
            if self.seen>=2*FS:out.append(features(w).reshape(-1))
        return out

def parse(packet):
    if isinstance(packet,bytes):
        if packet.startswith((b'/',b'#bundle')) or b'\x00' in packet:
            raise ValueError('Binary / OSC packet received. In OpenBCI Networking select UDP, not OSC; TimeSeriesRaw; port 12346.')
        try: packet=packet.decode('utf-8')
        except UnicodeError: raise ValueError('Expected UTF-8 UDP JSON. Select UDP + TimeSeriesRaw in OpenBCI Networking.') from None
    try: p=json.loads(packet)
    except (ValueError,TypeError): raise ValueError('Invalid UDP JSON. Select UDP + TimeSeriesRaw in OpenBCI Networking.') from None
    if not isinstance(p,dict):raise ValueError('Expected an OpenBCI JSON object')
    if p.get('type')!='timeSeriesRaw':raise ValueError('Select TimeSeriesRaw, not EMG / TimeSeriesFilt')
    x=np.asarray(p['data'],dtype=float)
    if x.ndim!=2 or x.shape[0]!=8 or not 1<=x.shape[1]<=1000 or not np.isfinite(x).all():raise ValueError('Expected eight Cyton channels in channel-major layout')
    return x[:4].T

def train(path):
    f,x,a=load(path)
    if not all(c in a for c in range(4)):raise ValueError('CH1–CH4 must be active')
    t=f.Timestamp.to_numpy()-f.Timestamp.iloc[0];events=f.loc[f['Marker Channel']!=0]
    if len(events)<9 or len(events)%3 or not np.array_equal(events['Marker Channel'],np.resize([1,2,3],len(events))):raise ValueError('Expected complete marker cycles 1/2/3')
    mt=events.Timestamp.to_numpy()-f.Timestamp.iloc[0]
    z=x[:,:4]
    for i,s in enumerate(filters()):
        z=signal.sosfilt(s,z,axis=0,zi=signal.sosfilt_zi(s)[:,:,None]*z[0])[0] if i==0 else signal.sosfilt(s,z,axis=0)
    X=[];Y=[]
    for start in range(2*FS,len(z)-2*FS-WINDOW,WINDOW):
        for j,b in enumerate(mt):
            end=mt[j+1] if j+1<len(mt) else t[-1]
            if t[start]>=b+1 and t[start+WINDOW-1]<end-1:
                X.append(features(z[start:start+WINDOW]).reshape(-1));Y.append(j%3);break
    return make_pipeline(StandardScaler(),SVC(C=1,gamma='scale',class_weight='balanced')).fit(X,Y),len(Y)

class Window(tk.Tk):
    def __init__(self,path,serial_port=None):
        super().__init__();self.title('Aeroloop · Raw EMG gesture test (SVM)');self.geometry('1000x780');self.configure(bg='#101827')
        self.model,n=train(path);self.stream=Stream();self.sock=None;self.reader=None;self.last=0;self.candidate=None;self.since=0;self.count=0;self.invalid=0;self.calibration={};self.capture=None;self.capture_start=0;self.capture_features=[];self.calibrating=False;self.status_error=''
        def label(s,size=12):
            w=tk.Label(self,text=s,bg='#101827',fg='#e8eef8',font=('DejaVu Sans',size),wraplength=870,justify='left');w.pack(padx=20,pady=10);return w
        label('EMG · LIVE GESTURE TEST (SVM)',22)
        label('CH1–CH4 · 250 Hz · Time-domain features + SVM\nFLIGHT OUTPUT DISABLED')
        label('Direct Cyton USB (no OpenBCI GUI needed) or OpenBCI GUI → UDP → TimeSeriesRaw :12346',10)
        row=ttk.Frame(self);row.pack(pady=8)
        self.source=tk.StringVar(value='Cyton Direct')
        self.source_box=ttk.Combobox(row,textvariable=self.source,values=('Cyton Direct','OpenBCI GUI (UDP)'),state='readonly',width=17)
        self.source_box.pack(side='left',padx=(4,8))
        self.source_box.bind('<<ComboboxSelected>>',lambda _e:self._update_source_ui())
        self.serial_port=tk.StringVar(value=serial_port or default_cyton_port())
        self.port=tk.StringVar(value='12346')
        self.entry=ttk.Entry(row,textvariable=self.serial_port,width=14);self.entry.pack(side='left',padx=6)
        self.button=ttk.Button(row,text='CONNECT',command=self.toggle);self.button.pack(side='left',padx=4)
        self.gesture=label('WAITING',32);self.status=label('OFFLINE · Click CONNECT (power Cyton ON in PC mode)');self.detail=label('Try gestures in a different order. Recalibrate if electrode placement changed.')
        controls=ttk.Frame(self);controls.pack(pady=5)
        for name in LABELS:ttk.Button(controls,text='CALIBRATE '+name,command=lambda n=name:self.begin_capture(n)).pack(side='left',padx=4)
        self.calstatus=label('Optional live calibration: 2 s preparation + 8 s hold for each gesture.',10)
        label(f'Training: {path.name} · {n} windows\nMarkers: 1 RELAXED / 2 EXTENDED / 3 CLOSED\nFixed training session; no automatic recalibration.',10)
        label('Broad 50/100 Hz interference exclusion · 256 ms windows + 250 ms stability\nMissing data resets the filter and shows WAITING. No confidence guarantee.',10)
        self.protocol('WM_DELETE_WINDOW',self.close);self.after(30,self.tick)
        if serial_port:self.after(100,self.toggle)
    def _update_source_ui(self):
        if self.sock or self.reader:return
        if self.source.get()=='Cyton Direct':
            self.entry.configure(textvariable=self.serial_port,width=14)
            self.button.configure(text='CONNECT')
        else:
            self.entry.configure(textvariable=self.port,width=8)
            self.button.configure(text='START LISTENING')
    def begin_capture(self,name):
        if (not self.sock and not self.reader) or time.monotonic()-self.last>.5:
            self.calstatus.configure(text='Live data required before calibration.');return
        self.calibrating=True;self.capture=name;self.capture_start=time.monotonic();self.capture_features=[];self.candidate=None
        self.calstatus.configure(text=f'{name}: prepare for 2 s, then hold for 8 s.')
    def finish_capture(self):
        self.calibration[self.capture]=self.capture_features[:];self.capture=None
        if len(self.calibration)==3:
            X=[];y=[]
            for i,n in enumerate(LABELS):X.extend(self.calibration[n]);y.extend([i]*len(self.calibration[n]))
            self.model=make_pipeline(StandardScaler(),SVC(C=1,gamma='scale',class_weight='balanced')).fit(X,y)
            self.calibrating=False;self.candidate=None
            self.calstatus.configure(text='LIVE CALIBRATION ACTIVE · Test new gestures in a different order. Calibration is not an accuracy test.')
        else:self.calstatus.configure(text='Captured '+', '.join(self.calibration)+'. Capture the remaining gestures.')
    def toggle(self):
        if self.sock or self.reader:
            if self.reader:self.reader.close();self.reader=None
            if self.sock:self.sock.close();self.sock=None
            self.stream.reset();self.candidate=None;self.last=0
            self.source_box.configure(state='readonly');self.entry.configure(state='normal')
            self._update_source_ui();return
        if self.source.get()=='Cyton Direct':
            try:
                path=self.serial_port.get().strip()
                self.reader=CytonSerialReader(path,n_channels=4)
                self.last=0;self.candidate=None;self.invalid=0;self.status_error='';self.stream.reset()
                self.button.configure(text='DISCONNECT')
                self.source_box.configure(state='disabled');self.entry.configure(state='disabled')
            except (ValueError,OSError,ConnectionError) as e:
                self.status_error=str(e);self.status.configure(text=self.status_error)
            return
        try:
            port=int(self.port.get())
            if not 1024<=port<=65535:raise ValueError('Port must be 1024–65535')
            s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
            try:s.bind(('127.0.0.1',port));s.setblocking(False)
            except Exception:s.close();raise
            self.sock=s;self.last=0;self.candidate=None;self.status_error='';self.stream.reset()
            self.button.configure(text='STOP LISTENING')
            self.source_box.configure(state='disabled');self.entry.configure(state='disabled')
        except (ValueError,OSError) as e:self.status_error=str(e);self.status.configure(text=self.status_error)
    def _ingest_raw(self,x,now):
        if now-self.last>.5:self.stream.reset();self.candidate=None
        self.last=now;self.detail.configure(text='Raw EMG received · Try gestures in a different order.')
        for feat in self.stream.feed(x):
            if self.capture and now-self.capture_start>=2.3:self.capture_features.append(feat)
            if self.calibrating:continue
            name=LABELS[int(self.model.predict([feat])[0])];self.count+=1
            if self.count%20==1: print(f'LIVE windows={self.count} prediction={name} rejected={self.invalid}',flush=True)
            if name!=self.candidate:self.candidate=name;self.since=now;self.gesture.configure(text='TRANSITION')
            elif now-self.since>=.25:self.gesture.configure(text=name)
    def tick(self):
        now=time.monotonic()
        if self.reader:
            if self.reader.error:
                self.status_error=self.reader.error
                self.toggle()
            else:
                while True:
                    try:x=self.reader.samples.get_nowait()
                    except Empty:break
                    self._ingest_raw(x,now)
        elif self.sock:
            for _ in range(128):
                try:p=self.sock.recv(65536)
                except BlockingIOError:break
                try:
                    x=parse(p)
                    self._ingest_raw(x,now)
                except (ValueError,TypeError,KeyError,UnicodeError) as e:
                    self.invalid+=1
                    if now-self.last>.5:self.detail.configure(text=str(e))
        if self.reader or self.sock:
            fresh=now-self.last<=.5
            if self.capture:
                elapsed=now-self.capture_start
                self.gesture.configure(text='CALIBRATING')
                if not fresh:
                    self.capture=None;self.capture_features=[];self.calstatus.configure(text='Capture aborted: data gap. Repeat this gesture.')
                elif elapsed>=10:
                    if len(self.capture_features)>=20:self.finish_capture()
                    else:self.capture=None;self.calstatus.configure(text='Not enough windows. Repeat this gesture.')
                else:self.calstatus.configure(text=f'{self.capture} · '+(f'PREPARE {2-elapsed:.1f} s' if elapsed<2 else f'HOLD {10-elapsed:.1f} s'))
            elif self.calibrating:self.gesture.configure(text='CALIBRATION INCOMPLETE')
            if self.reader:
                self.status.configure(text=f'{"LIVE" if fresh else "WAITING / STALE"} · Cyton {self.reader.port} · pkts {self.reader.packet_count} · windows {self.count}')
            else:
                self.status.configure(text=f'{"LIVE" if fresh else "WAITING / STALE"} · windows {self.count} · rejected packets {self.invalid}')
            if not fresh:self.gesture.configure(text='WAITING');self.candidate=None;self.stream.reset()
        else:
            self.gesture.configure(text='OFFLINE')
            if self.status_error:self.status.configure(text=self.status_error)
        self.after(30,self.tick)
    def close(self):
        if self.reader:self.reader.close()
        if self.sock:self.sock.close()
        self.destroy()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--training',type=Path,default=DEFAULT);p.add_argument('--serial',default=None,help='Auto-connect Cyton dongle port (e.g. /dev/ttyUSB0)');args=p.parse_args();Window(args.training,serial_port=args.serial).mainloop()
