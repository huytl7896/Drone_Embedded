#!/usr/bin/env python3
"""Laptop UI. Jetson handles hardware, filters and classification."""
import argparse,json,socket,time,tkinter as tk
from tkinter import ttk
from collections import deque

class UI(tk.Tk):
    def __init__(self,port):
        super().__init__();self.title('Aeroloop · Jetson EMG · Three gestures');self.geometry('1040x780');self.configure(bg='#101827');self.sock=None;self.buffer=b'';self.last=0;self.setup=False;self.failed=False;self.port=port;self.history=deque(maxlen=150)
        def label(t,size=12,color='#e8eef8'):
            w=tk.Label(self,text=t,font=('DejaVu Sans',size),bg='#101827',fg=color,wraplength=980,justify='left');w.pack(padx=22,pady=8);return w
        label('JETSON · EMG LIVE TEST',24,'#48d8ce')
        label('Cyton dongle → Jetson processing → SSH tunnel → this UI\nCH1–CH4 · Bias Include OFF · SRB2 OFF · Flight output disabled',11)
        self.status=label('Connecting to Jetson…');self.gesture=label('WAITING',34,'#48d8ce');self.message=label('Calibrate each gesture before testing.')
        self.chart=tk.Canvas(self,height=230,bg='#172235',highlightthickness=0);self.chart.pack(fill='x',padx=25,pady=10)
        self.values=label('CH1 —     CH2 —     CH3 —     CH4 —',11)
        row=ttk.Frame(self);row.pack(pady=12);self.buttons=[]
        for name in ('RELAXED','EXTENDED','CLOSED'):
            b=ttk.Button(row,text='CALIBRATE '+name,command=lambda n=name:self.command({'action':'capture','label':n}));b.pack(side='left',padx=5);self.buttons.append(b)
        ttk.Button(row,text='RESET CALIBRATION',command=lambda:self.command({'action':'reset'})).pack(side='left',padx=5)
        self.captured=label('Captured: none',11)
        label('Each capture: 2 s preparation + 8 s hold. Keep your forearm still.\nAfter calibration, test new gestures in a different order.',11)
        label('Experimental gesture display · Calibration is not an accuracy test\nMissing telemetry → WAITING · Closing this window stops the Jetson acquisition.',10)
        self.protocol('WM_DELETE_WINDOW',self.close);self.after(100,self.connect);self.after(30,self.tick)
    def connect(self):
        try:self.sock=socket.create_connection(('127.0.0.1',self.port),timeout=2);self.sock.setblocking(False)
        except OSError as e:self.sock=None;self.status.configure(text='Connection failed: '+str(e))
    def command(self,d):
        if not self.sock:return
        try:self.sock.sendall((json.dumps(d)+'\n').encode())
        except OSError:self.status.configure(text='Connection lost')
    def tick(self):
        if self.sock:
            try:
                for _ in range(30):
                    try:data=self.sock.recv(65536)
                    except BlockingIOError:break
                    if not data:
                        self.sock.close();self.sock=None
                        if not self.failed:self.status.configure(text='Disconnected · restart Jetson service to reconnect')
                        break
                    self.buffer+=data
                    if len(self.buffer)>1000000:raise ValueError('Telemetry overflow')
                    while b'\n' in self.buffer:
                        line,self.buffer=self.buffer.split(b'\n',1);d=json.loads(line);self.last=time.monotonic();self.setup=d.get('state') in ('CONNECTING','CONFIGURING','CONFIGURED');self.failed=d.get('state')=='ERROR'
                        self.gesture.configure(text=d.get('gesture','WAITING'));self.message.configure(text=d.get('message',''))
                        self.status.configure(text=f'{"SYNTHETIC TEST · " if d.get("synthetic") else ""}{d.get("state")} · {d.get("sample_rate",0):.0f} Hz · samples {d.get("samples",0)} · counter gaps {d.get("gaps",0)}')
                        for b in self.buttons:b.configure(state='normal' if d.get('state')=='LIVE' else 'disabled')
                        self.captured.configure(text='Captured: '+(', '.join(d.get('captured',[])) or 'none'))
                        if 'rms' in d:
                            self.history.append(d['rms']);self.values.configure(text='     '.join(f'CH{i+1}: {v:.2f} RMS' for i,v in enumerate(d['rms'])));self.draw()
            except (OSError,ValueError,TypeError) as e:self.status.configure(text=str(e));self.gesture.configure(text='WAITING')
        if not self.failed and self.last and time.monotonic()-self.last>(40 if self.setup else 1):
            self.gesture.configure(text='WAITING');self.status.configure(text='STALE / disconnected · no recent Jetson telemetry')
            for b in self.buttons:b.configure(state='disabled')
        self.after(30,self.tick)
    def draw(self):
        c=self.chart;c.delete('all');w=max(c.winfo_width(),500);colors=['#48d8ce','#ffb45c','#88aaff','#ff88aa'];scale=max(1,max(max(v) for v in self.history))
        for ch,color in enumerate(colors):
            base=(ch+1)*55;c.create_text(26,base-20,text=f'CH{ch+1}',fill=color);c.create_line(55,base,w-10,base,fill='#334455')
            pts=[]
            for i,v in enumerate(self.history):pts.extend((55+(w-70)*i/149,base-45*v[ch]/scale))
            if len(pts)>3:c.create_line(*pts,fill=color,width=2)
    def close(self):
        self.command({'action':'stop'})
        if self.sock:self.sock.close()
        self.destroy()
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=18765);a=p.parse_args();UI(a.port).mainloop()
