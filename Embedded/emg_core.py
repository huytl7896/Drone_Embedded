"""Four-channel causal EMG processing, shared by Jetson tests and service."""
import numpy as np
from scipy import signal
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler
from sklearn.svm import SVC
LABELS=('RELAXED','EXTENDED','CLOSED')
FS=250;WINDOW=64

def features(x):
    dx=np.diff(x,axis=0)
    return np.stack([np.log1p(np.sqrt(np.mean(x*x,axis=0))),np.log1p(np.mean(abs(x),axis=0)),np.log1p(np.mean(abs(dx),axis=0)),np.mean((x[:-1]*x[1:]<0)&(abs(dx)>5),axis=0),np.mean((dx[:-1]*dx[1:]<0)&(np.maximum(abs(dx[:-1]),abs(dx[1:]))>5),axis=0)],axis=1).reshape(-1)

class Processor:
    def __init__(self):
        self.sos=[signal.butter(4,[20,110],btype='bandpass',fs=FS,output='sos'),*[signal.butter(4,b,btype='bandstop',fs=FS,output='sos') for b in ([45,55],[95,105])]]
        self.reset()
    def reset(self):self.states=None;self.pending=np.empty((0,4));self.seen=0;self.rms=np.zeros(4)
    def feed(self,x):
        x=np.asarray(x,float)
        if x.ndim!=2 or x.shape[1]!=4 or not np.isfinite(x).all():raise ValueError('Expected finite samples × CH1–CH4')
        if not len(x):return []
        if self.states is None:self.states=[signal.sosfilt_zi(self.sos[0])[:,:,None]*x[0],*[np.zeros((len(s),2,4)) for s in self.sos[1:]]]
        for i,s in enumerate(self.sos):x,self.states[i]=signal.sosfilt(s,x,axis=0,zi=self.states[i])
        self.pending=np.concatenate((self.pending,x));out=[]
        while len(self.pending)>=WINDOW:
            w=self.pending[:WINDOW];self.pending=self.pending[WINDOW:];self.seen+=WINDOW;self.rms=np.sqrt(np.mean(w*w,axis=0))
            if self.seen>=FS*2:out.append(features(w))
        return out

def fit(captures):
    if set(captures)!=set(LABELS) or min(map(len,captures.values()))<20:raise ValueError('Capture all three gestures first')
    X=np.concatenate([captures[n] for n in LABELS]);y=np.concatenate([np.full(len(captures[n]),i) for i,n in enumerate(LABELS)])
    return make_pipeline(StandardScaler(),SVC(C=1,gamma='scale',class_weight='balanced')).fit(X,y)
