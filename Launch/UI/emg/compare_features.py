#!/usr/bin/env python3
"""Exploratory RMS-ratio / abstention study; no flight output or model export."""
import os
os.environ.setdefault('MPLCONFIGDIR','/tmp/aeroloop-mpl')
import json
from pathlib import Path
import numpy as np
from scipy import signal
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler
from sklearn.svm import SVC
from sklearn.metrics import balanced_accuracy_score
from emg.analyze_recordings import load,filtered,features,FS,WINDOW


def factory():return make_pipeline(StandardScaler(),SVC(C=1,gamma='scale',class_weight='balanced',decision_function_shape='ovr'))

def output(model,x):
    scores=model.decision_function(x);rank=np.sort(scores,axis=1)
    return model.predict(x),rank[:,-1]-rank[:,-2]


def threshold(x,y,groups):
    pred=np.zeros(len(y),int);margin=np.zeros(len(y))
    for group in np.unique(groups):
        test=groups==group;m=factory().fit(x[~test],y[~test])
        pred[test],margin[test]=output(m,x[test])
    # A candidate is chosen only from inner held-out TRAIN cycles.
    # No outer test labels participate. High conditional accuracy may require
    # rejecting most motions; coverage is always reported separately.
    choices=[]
    for cutoff in np.r_[np.linspace(0,2.5,101),np.inf]:
        accept=(pred!=0)&(margin>=cutoff)
        if accept.sum()>=20 and np.mean(pred[accept]==y[accept])>=.95:
            choices.append((int(accept.sum()),float(cutoff)))
    return max(choices)[1] if choices else float('inf')


def gate_metrics(y,pred,accepted):
    active=y!=0
    return dict(accepted_commands=int(accepted.sum()),
        accepted_active_command_accuracy=float(np.mean(pred[accepted]==y[accepted])) if accepted.any() else None,
        true_active_acceptance_fraction=float(np.mean(accepted[active])),
        rest_false_command_fraction=float(np.mean(accepted[~active])),
        all_window_acceptance_fraction=float(np.mean(accepted)))


def main():
    import argparse
    ap=argparse.ArgumentParser();ap.add_argument('input',type=Path);ap.add_argument('--out',required=True,type=Path);args=ap.parse_args()
    d,x,active=load(args.input);x=x[:,active]
    if len(active)!=2:raise ValueError('This comparison expects two active channels')
    t=d.Timestamp.to_numpy()-d.Timestamp.iloc[0];events=d[d['Marker Channel']!=0]
    codes=events['Marker Channel'].to_numpy()
    if not np.array_equal(codes,np.resize([1,2,3],len(codes))):raise ValueError('Marker order is not repeating 1/2/3')
    times=events.Timestamp.to_numpy()-d.Timestamp.iloc[0];cycles=len(times)//3
    bounds=[(times[k],times[k+1] if k+1<len(times) else t[-1],k%3,k//3) for k in range(cycles*3)]
    clean=filtered(x,False)
    for band in ([45,55],[95,105]):clean=signal.sosfilt(signal.butter(4,band,btype='bandstop',fs=FS,output='sos'),clean,axis=0)
    rows=[];extra=[];labels=[];groups=[]
    for start in range(2*FS,len(x)-2*FS-WINDOW,WINDOW):
        stop=start+WINDOW;interval=next((b for b in bounds if t[start]>=b[0]+1 and t[stop-1]<b[1]-1),None)
        if interval is None:continue
        window=clean[start:stop];rms=np.sqrt(np.mean(window**2,axis=0))
        rows.append(features(window).ravel());extra.append([np.log((rms[0]+.1)/(rms[1]+.1)),(rms[0]-rms[1])/(rms.sum()+.2)])
        labels.append(interval[2]);groups.append(interval[3])
    y=np.array(labels);groups=np.array(groups);base=np.array(rows)
    result=dict(source=str(args.input),cycles=cycles,window_seconds=WINDOW/FS,
        note='Same-session nested group validation only; margins are not calibrated probabilities. No live classifier exported.',experiments={})
    for name,x in [('baseline',base),('add_RMS_ratio',np.column_stack([base,extra]))]:
        pred=np.full(len(y),-1);accepted=np.zeros(len(y),bool);thresholds=[]
        for group in np.unique(groups):
            test=groups==group;train=~test
            cutoff=threshold(x[train],y[train],groups[train]);thresholds.append(cutoff if np.isfinite(cutoff) else None)
            m=factory().fit(x[train],y[train]);pred[test],margin=output(m,x[test])
            accepted[test]=(pred[test]!=0)&(margin>=cutoff)
        train=groups<6;test=~train;cutoff=threshold(x[train],y[train],groups[train])
        m=factory().fit(x[train],y[train]);late,margin=output(m,x[test]);late_accept=(late!=0)&(margin>=cutoff)
        result['experiments'][name]=dict(
            cycle_held_out_balanced_accuracy=float(balanced_accuracy_score(y,pred)),
            chronological_balanced_accuracy=float(balanced_accuracy_score(y[test],late)),
            nested_rejection=gate_metrics(y,pred,accepted),
            chronological_rejection=gate_metrics(y[test],late,late_accept),
            thresholds=thresholds)
    args.out.mkdir(parents=True,exist_ok=True)
    (args.out/'rejection-experiment.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
if __name__=='__main__':main()
