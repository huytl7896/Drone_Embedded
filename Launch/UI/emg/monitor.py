#!/usr/bin/env python3
"""Read-only EMG test window. No controller import, RC connection or flight output."""
import csv
from collections import deque
from datetime import datetime
from pathlib import Path
from queue import Empty
import socket
import statistics
import sys
import time
import tkinter as tk
from tkinter import ttk

# Avoid shadowing Python's stdlib signal module.
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from emg.cyton import CytonSerialReader, EmgEnvelopeProcessor, default_cyton_port
from emg.features import GestureModel, LABELS, parse_packet

BG='#0b1019';CARD='#141d2b';TEXT='#e8eef8';MUTED='#8c9bb1';TEAL='#48d8ce'

class EmgMonitor(tk.Tk):
    def __init__(self):
        super().__init__();self.title('Aeroloop · EMG Test — no flight output')
        self.geometry('1000x800');self.configure(bg=BG)
        self.status_error='';self.sock=None;self.reader=None;self.envelope=None
        self.last=0.;self.values=();self.window=deque();self.model=GestureModel()
        self.capture_label=None;self.capture_start=0.;self.capture_rows=[]
        self.history=deque(maxlen=250);self.invalid=0;self.record_file=None;self.writer=None
        self.label('EMG TEST · OPENBCI',20,TEAL).pack(anchor='w',padx=24,pady=(20,5))
        self.label('Read-only · No IMU required · Direct Cyton USB or OpenBCI GUI UDP · No flight output',11).pack(anchor='w',padx=24)
        connection=tk.Frame(self,bg=BG);connection.pack(fill='x',padx=24,pady=16)
        tk.Label(connection,text='Source',bg=BG,fg=TEXT).pack(side='left')
        self.source=tk.StringVar(value='Cyton Direct')
        self.source_box=ttk.Combobox(connection,textvariable=self.source,values=('Cyton Direct','OpenBCI GUI (UDP)'),state='readonly',width=17)
        self.source_box.pack(side='left',padx=(6,12))
        self.source_box.bind('<<ComboboxSelected>>',lambda _e:self._update_source_ui())
        self.target_lbl=tk.Label(connection,text='Serial',bg=BG,fg=TEXT);self.target_lbl.pack(side='left')
        self.serial_port=tk.StringVar(value=default_cyton_port())
        self.port=tk.StringVar(value='12345')
        self.port_entry=ttk.Entry(connection,textvariable=self.serial_port,width=14);self.port_entry.pack(side='left',padx=6)
        self.ch_lbl=tk.Label(connection,text='CH',bg=BG,fg=TEXT);self.ch_lbl.pack(side='left',padx=(4,2))
        self.channels=tk.StringVar(value='4')
        self.ch_box=ttk.Combobox(connection,textvariable=self.channels,values=('1','2','3','4','8'),state='readonly',width=3)
        self.ch_box.pack(side='left',padx=(0,8))
        self.connect_btn=ttk.Button(connection,text='CONNECT',command=self.toggle);self.connect_btn.pack(side='left')
        self.record_btn=ttk.Button(connection,text='RECORD CSV',command=self.record);self.record_btn.pack(side='right')
        self.status=self.label('OFFLINE · Cyton Direct (no OpenBCI GUI needed) · Plug dongle + power Cyton ON (PC)',10)
        self.status.pack(anchor='w',padx=24)
        self.gesture=self.label('NEUTRAL',24,TEAL);self.gesture.pack(pady=(16,4))
        self.reason=self.label('Capture the three poses, then test them in a different order.',10)
        self.reason.pack()
        self.chart=tk.Canvas(self,bg=CARD,highlightthickness=0,height=270)
        self.chart.pack(fill='both',expand=True,padx=24,pady=14)
        self.channel_text=self.label('Waiting for normalized EMG activations (0–1)',10)
        self.channel_text.pack(anchor='w',padx=24)
        calibration=tk.Frame(self,bg=BG);calibration.pack(fill='x',padx=24,pady=14)
        for label in LABELS:
            ttk.Button(calibration,text='CAPTURE '+label,command=lambda n=label:self.capture(n)).pack(side='left',padx=(0,8))
        ttk.Button(calibration,text='RESET',command=self.reset).pack(side='right')
        self.cal_status=self.label('Each capture: 2 s preparation + 3 s hold. Calibration applies to this session only.',10)
        self.cal_status.pack(anchor='w',padx=24)
        self.label('Cyton Direct computes causal 20–110 Hz (50/100 Hz rejected) RMS envelopes (0–1) locally without OpenBCI GUI.',10).pack(anchor='w',padx=24,pady=8)
        self.label('FLIGHT OUTPUT: DISABLED · No commands are sent to the drone.',11,TEAL).pack(anchor='w',padx=24,pady=(0,16))
        self.protocol('WM_DELETE_WINDOW',self.close);self.after(20,self.tick)

    def _update_source_ui(self):
        if self.sock or self.reader:return
        if self.source.get()=='Cyton Direct':
            self.target_lbl.configure(text='Serial')
            self.port_entry.configure(textvariable=self.serial_port,width=14)
            self.ch_lbl.pack(side='left',padx=(4,2),before=self.connect_btn)
            self.ch_box.pack(side='left',padx=(0,8),before=self.connect_btn)
            self.connect_btn.configure(text='CONNECT')
        else:
            self.target_lbl.configure(text='UDP port')
            self.port_entry.configure(textvariable=self.port,width=8)
            self.ch_lbl.pack_forget();self.ch_box.pack_forget()
            self.connect_btn.configure(text='START LISTENING')

    def label(self,text,size=10,color=TEXT):
        return tk.Label(self,text=text,bg=BG,fg=color,font=('DejaVu Sans',size),anchor='w',justify='left',wraplength=950)

    def reset(self):
        self.model=GestureModel();self.capture_label=None;self.window.clear()
        if self.envelope:self.envelope.reset()
        self.cal_status.configure(text='Calibration reset. Capture all three poses again.')

    def toggle(self):
        if self.sock or self.reader:
            if self.sock:self.sock.close();self.sock=None
            if self.reader:self.reader.close();self.reader=None
            self.envelope=None;self.last=0.;self.capture_label=None
            self.reset();self.history.clear();self.values=()
            self.source_box.configure(state='readonly');self.port_entry.configure(state='normal');self.ch_box.configure(state='readonly')
            self._update_source_ui();return
        if self.source.get()=='Cyton Direct':
            try:
                path=self.serial_port.get().strip()
                n_ch=int(self.channels.get())
                self.envelope=EmgEnvelopeProcessor(n_channels=n_ch)
                self.reader=CytonSerialReader(path,n_channels=n_ch)
                self.last=0.;self.invalid=0;self.status_error=''
                self.connect_btn.configure(text='DISCONNECT')
                self.source_box.configure(state='disabled');self.port_entry.configure(state='disabled');self.ch_box.configure(state='disabled')
            except (ValueError,OSError,ConnectionError) as exc:
                self.envelope=None;self.status_error=str(exc);self.status.configure(text=self.status_error)
            return
        try:
            port=int(self.port.get())
            if not 1024<=port<=65535:raise ValueError('Use a port from 1024 to 65535.')
            sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
            try:sock.bind(('127.0.0.1',port))
            except Exception:sock.close();raise
            sock.setblocking(False);self.sock=sock;self.last=0.;self.invalid=0;self.status_error=''
            self.connect_btn.configure(text='STOP LISTENING')
            self.source_box.configure(state='disabled');self.port_entry.configure(state='disabled')
        except (ValueError,OSError) as exc:self.status_error=str(exc);self.status.configure(text=self.status_error)

    def capture(self,label):
        if (not self.sock and not self.reader) or time.monotonic()-self.last>.5:
            self.cal_status.configure(text='Connect Cyton or start listening and wait for LIVE EMG data first.');return
        self.capture_label=label;self.capture_start=time.monotonic();self.capture_rows=[]
        self.model.candidate=None

    def record(self):
        if self.record_file:
            self.record_file.close();self.record_file=None;self.writer=None
            self.record_btn.configure(text='RECORD CSV');return
        directory=Path(__file__).resolve().parents[1]/'.logs';directory.mkdir(exist_ok=True)
        path=directory/('emg-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.csv')
        self.record_file=path.open('w',newline='');self.writer=csv.writer(self.record_file)
        self.writer.writerow(['host_time_unix','capture_label','normalized_activation_per_channel...'])
        self.record_btn.configure(text='STOP RECORDING');self.cal_status.configure(text='Recording local envelopes: '+str(path))

    def _ingest_values(self,values,now):
        if self.values and len(values)!=len(self.values):
            self.reset();self.history.clear()
        self.values=values;self.last=now;self.window.append((now,values));self.history.append(values)
        if self.capture_label and now-self.capture_start>=2.3:self.capture_rows.append(values)
        if self.writer:self.writer.writerow([time.time(),self.capture_label or '',*values])

    def tick(self):
        now=time.monotonic()
        if self.reader:
            if self.reader.error:
                self.status_error=self.reader.error
                self.toggle()
            else:
                while True:
                    try:block=self.reader.samples.get_nowait()
                    except Empty:break
                    values=self.envelope.feed(block)
                    if values is not None:
                        self._ingest_values(values,now)
        elif self.sock:
            for _ in range(128):
                try:packet=self.sock.recv(65536)
                except BlockingIOError:break
                except OSError:break
                try:values=parse_packet(packet)
                except (ValueError,TypeError,UnicodeError):
                    self.invalid+=1;self.last=0.;self.model.candidate=None;continue
                self._ingest_values(values,now)
        while self.window and now-self.window[0][0]>.2:self.window.popleft()
        active=self.sock is not None or self.reader is not None
        fresh=active and now-self.last<=.5
        if self.capture_label:
            elapsed=now-self.capture_start
            if not fresh:
                self.cal_status.configure(text='Capture aborted: stream stale. Capture this pose again.');self.capture_label=None
            elif elapsed>=5:
                try:
                    self.model.capture(self.capture_label,self.capture_rows)
                    self.cal_status.configure(text='Captured: '+', '.join(self.model.samples)+'. '+(self.model.error or 'Test held-out gestures now.'))
                except ValueError as exc:self.cal_status.configure(text=str(exc))
                self.capture_label=None
            else:self.cal_status.configure(text=f'{self.capture_label} · '+(f'Prepare: {2-elapsed:.1f} s' if elapsed<2 else f'HOLD: {5-elapsed:.1f} s'))
        average=tuple(statistics.mean(c) for c in zip(*(v for _,v in self.window))) if self.window else self.values
        name,reason=self.model.predict(average,now,fresh)
        if self.capture_label:name,reason='NEUTRAL','Calibration in progress'
        self.gesture.configure(text=name);self.reason.configure(text=reason)
        if self.reader:
            self.status.configure(text=('LIVE' if fresh else 'WAITING / STALE · NEUTRAL')+f' · Cyton {self.reader.port} · pkts: {self.reader.packet_count} · dropped bytes: {self.reader.decoder.dropped_bytes}')
        elif self.sock:self.status.configure(text=('LIVE' if fresh else 'WAITING / STALE · NEUTRAL')+f' · 127.0.0.1:{self.port.get()} · rejected packets: {self.invalid}')
        else:self.status.configure(text=self.status_error or 'OFFLINE · Flight output remains neutral')
        if self.values:self.channel_text.configure(text='  '.join(f'CH{i+1}: {v:.3f}' for i,v in enumerate(self.values)))
        self.draw()
        if self.record_file:self.record_file.flush()
        self.after(40,self.tick)

    def draw(self):
        c=self.chart;c.delete('all');w=max(500,c.winfo_width());h=max(200,c.winfo_height())
        if not self.values:
            msg='Click CONNECT (Cyton Direct) or switch to OpenBCI GUI (UDP)' if not (self.sock or self.reader) else 'Waiting for EMG packets…'
            c.create_text(w/2,h/2,text=msg,fill=MUTED);return
        colors=['#48d8ce','#ffb45c','#88aaff','#ff88aa','#bb88ff','#ccdd77','#66bbff','#eeaa66']
        n=len(self.values);row=h/n
        for index in range(n):
            base=(index+1)*row-5;c.create_text(28,base-row/2,text=f'CH{index+1}',fill=MUTED)
            c.create_line(55,base,w-8,base,fill='#263448')
            points=[]
            for i,values in enumerate(self.history):points.extend((55+(w-65)*i/249,base-values[index]*max(2,row-12)))
            if len(points)>=4:c.create_line(*points,fill=colors[index%len(colors)])

    def close(self):
        if self.reader:self.reader.close()
        if self.sock:self.sock.close()
        if self.record_file:self.record_file.close()
        self.destroy()

if __name__=='__main__':EmgMonitor().mainloop()
