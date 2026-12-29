#!/usr/bin/env python3
"""Analyze marker-labeled or explicitly timed three-mode recordings.
No label-offset fitting or gesture inference is performed.
"""
import os
os.environ.setdefault('MPLCONFIGDIR','/tmp/aeroloop-mpl')
import argparse,json
from pathlib import Path
import numpy as np
import pandas as pd
from scipy import signal
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler
from sklearn.discriminant_analysis import LinearDiscriminantAnalysis
from sklearn.svm import SVC
from sklearn.metrics import balanced_accuracy_score,f1_score,confusion_matrix,classification_report
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from emg.analyze_recordings import load,filtered,features,FS,WINDOW

NAMES=['REST','CLOSED','EXTENDED']

def score(y,p):
    cm=confusion_matrix(y,p,labels=[0,1,2])
    return dict(balanced_accuracy=float(balanced_accuracy_score(y,p)),macro_f1=float(f1_score(y,p,average='macro')),
        confusion_matrix=cm.tolist(),class_recall=(cm.diagonal()/np.maximum(1,cm.sum(axis=1))).tolist(),
        rest_false_active_fraction=float(np.mean(np.asarray(p)[np.asarray(y)==0]!=0)))

def main():
    parser=argparse.ArgumentParser();parser.add_argument('input',type=Path);parser.add_argument('--out',required=True,type=Path)
    parser.add_argument('--offset',type=float,default=0)
    parser.add_argument('--third-label',choices=['EXTENDED','WRIST_UP'],default='EXTENDED')
    parser.add_argument('--markers',action='store_true',help='Use recorded markers 1=REST, 2=CLOSED, 3=EXTENDED')
    args=parser.parse_args();NAMES[2]=args.third_label;args.out.mkdir(parents=True,exist_ok=True)
    frame,x,active=load(args.input);x=x[:,active];t=frame.Timestamp.to_numpy()-frame.Timestamp.iloc[0]
    traces={'narrow_notches':filtered(x)}
    broad=filtered(x,False)
    for band in ([45,55],[95,105]):broad=signal.sosfilt(signal.butter(4,band,btype='bandstop',fs=FS,output='sos'),broad,axis=0)
    traces['broad_line_exclusion']=broad
    duration=float(t[-1]);cycles=int((duration-args.offset)//30)
    if args.markers:
        events=frame.loc[frame['Marker Channel']!=0,['Timestamp','Marker Channel']]
        values=events['Marker Channel'].to_numpy()
        if len(values)<9 or not np.array_equal(values,np.resize([1,2,3],len(values))):
            raise ValueError('Need at least three marker cycles in exact repeating 1/2/3 order; inspect events before proceeding.')
        marker_times=events.Timestamp.to_numpy()-frame.Timestamp.iloc[0]
        cycles=len(events)//3
        bounds=[(float(marker_times[k]),float(marker_times[k+1]) if k+1<len(marker_times) else duration,k%3,k//3)
                for k in range(cycles*3)]
    else:
        bounds=[(args.offset+k*10,args.offset+(k+1)*10,k%3,k//3) for k in range(cycles*3)]
    pd.DataFrame(bounds,columns=['start_s','end_s','label_id','cycle']).assign(label=[NAMES[b[2]] for b in bounds]).to_csv(args.out/'intervals.csv',index=False)
    metadata=[];starts=[]
    # Assign labels from elapsed timestamp, not sample count: USB timestamps
    # have batching/jitter. A 1-second boundary exclusion accommodates it.
    for start in range(2*FS,len(x)-2*FS-WINDOW,WINDOW):
        stop=start+WINDOW;lo=t[start];hi=t[stop-1]
        interval=next(((i,b) for i,b in enumerate(bounds) if lo>=b[0]+1 and hi<b[1]-1),None)
        if interval is None:continue
        segment,(begin,end,label,cycle)=interval
        metadata.append((float(np.median(t[start:stop])),label,cycle,segment));starts.append(start)
    meta=np.array(metadata);Y=meta[:,1].astype(int);groups=meta[:,2].astype(int);bouts=meta[:,3].astype(int)
    if cycles<3:raise ValueError('Need at least 3 complete cycles for grouped evaluation')
    specs={'LDA':lambda:make_pipeline(StandardScaler(),LinearDiscriminantAnalysis(solver='lsqr',shrinkage='auto')),
           'SVM_RBF':lambda:make_pipeline(StandardScaler(),SVC(C=1,gamma='scale',class_weight='balanced'))}
    result=dict(input=str(args.input),fs=FS,source_labels=f'Recorded markers 1=REST / 2=CLOSED / 3={NAMES[2]}' if args.markers else 'User-confirmed schedule, no recorded markers',
        marker_count=len(events) if args.markers else 0,intervals=bounds,
        final_interval_closed_by_file_end=bool(args.markers and len(events)%3==0),
        sequence=NAMES,mode_seconds=None if args.markers else 10,start_offset_s=args.offset,boundary_exclusion_s=1,complete_cycles=cycles,
        recording_duration_s=duration,window_seconds=WINDOW/FS,active_channels=(active+1).tolist(),
        n_windows=len(Y),windows_per_class={NAMES[k]:int(sum(Y==k)) for k in range(3)},evaluations={})
    table=pd.DataFrame(dict(time_s=meta[:,0],label=[NAMES[k] for k in Y],cycle=groups,bout=bouts))
    for pipeline,trace in traces.items():
        X=np.array([features(trace[s:s+WINDOW]) for s in starts]).reshape(len(Y),-1)
        result['evaluations'][pipeline]={}
        for model_name,factory in specs.items():
            prediction=np.full(len(Y),-1);folds=[]
            for cycle in range(cycles):
                test=groups==cycle;train=~test
                model=factory().fit(X[train],Y[train]);prediction[test]=model.predict(X[test])
                folds.append(score(Y[test],prediction[test]))
            # Train earlier cycles, test later whole cycles: stronger temporal drift check.
            cut=max(1,int(np.ceil(cycles*.65))) if args.markers else max(1,int(cycles*.65));train=groups<cut;test=~train
            model=factory().fit(X[train],Y[train]);late=model.predict(X[test])
            test_bouts=[];true_bouts=[]
            for bout in np.unique(bouts):
                mask=bouts==bout;test_bouts.append(int(np.bincount(prediction[mask],minlength=3).argmax()));true_bouts.append(int(Y[mask][0]))
            trial_score=score(true_bouts,test_bouts)
            result['evaluations'][pipeline][model_name]=dict(leave_one_cycle_out=score(Y,prediction),folds=folds,
                chronological=dict(**score(Y[test],late),train_cycles=cut,test_cycles=cycles-cut),
                majority_per_8s_bout=trial_score)
            table[pipeline+'_'+model_name]=[NAMES[k] for k in prediction]
    table.to_csv(args.out/'predictions.csv',index=False)
    (args.out/'results.json').write_text(json.dumps(result,indent=2))
    fig,ax=plt.subplots(3,1,figsize=(15,9),sharex=True)
    colors=['#cccccc','#66aaff','#ffaa66']
    for j,ch in enumerate(active[:2]):
        rms=np.array([np.sqrt(np.mean(broad[s:s+WINDOW,j]**2)) for s in starts])
        ax[j].plot(meta[:,0],rms,lw=.65,color='#334455')
        for begin,end,label,cycle in bounds:ax[j].axvspan(begin+1,end-1,color=colors[label],alpha=.25)
        ax[j].set(ylabel='uV RMS',title=f'CH{ch+1}, excluding 45–55 and 95–105 Hz')
    ax[2].step(meta[:,0],Y,where='mid',label='Marker labels' if args.markers else 'Timed protocol',lw=2,alpha=.6)
    for model in specs:ax[2].scatter(meta[:,0],np.array([NAMES.index(k) for k in table['broad_line_exclusion_'+model]])+(0.06 if model=='LDA' else -.06),s=5,label=model)
    ax[2].set(yticks=[0,1,2],yticklabels=NAMES,xlabel='Seconds from file start',title='Held-out cycle predictions, no overlapping windows');ax[2].legend(loc='upper right')
    fig.suptitle('Recorded marker boundaries; leave-one-cycle-out predictions' if args.markers else 'Labels reconstructed from user-confirmed 10 s schedule; no marker-based timing',fontsize=12)
    fig.tight_layout();fig.savefig(args.out/'timeline.png',dpi=150);plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(10,8))
    for row,pipeline in enumerate(traces):
        for col,model in enumerate(specs):
            a=axes[row,col];v=result['evaluations'][pipeline][model]['leave_one_cycle_out'];cm=np.array(v['confusion_matrix'])
            a.imshow(cm,cmap='Blues');a.set(xticks=range(3),yticks=range(3),xticklabels=NAMES,yticklabels=NAMES,xlabel='Predicted',ylabel='Marker label' if args.markers else 'Timed label',title=f'{pipeline} / {model}: {100*v["balanced_accuracy"]:.1f}%')
            for i in range(3):
                for j in range(3):a.text(j,i,str(cm[i,j]),ha='center',va='center')
    fig.tight_layout();fig.savefig(args.out/'confusion.png',dpi=160);plt.close(fig)
    print(json.dumps(result,indent=2))
if __name__=='__main__':main()
