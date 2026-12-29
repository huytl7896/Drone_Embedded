#!/usr/bin/env python3
"""Two-recording separability audit. Files and labels remain confounded.
Evaluation blocks time within each recording; it is NOT leave-recording-out.
"""
import argparse
import json
from pathlib import Path
import numpy as np
import pandas as pd
from scipy import signal
from sklearn.discriminant_analysis import LinearDiscriminantAnalysis
from sklearn.svm import SVC
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler
from sklearn.metrics import balanced_accuracy_score, confusion_matrix, f1_score
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

FS=250
WINDOW=64


def load(path):
    header=path.read_text().splitlines()[:5]
    if '%Sample Rate = 250 Hz' not in header:raise ValueError('Expected 250 Hz Cyton data')
    frame=pd.read_csv(path,comment='%',skipinitialspace=True)
    channels=frame[[f'EXG Channel {i}' for i in range(8)]].to_numpy(float)
    if not np.isfinite(channels).all():raise ValueError('Nonfinite EXG data')
    active=np.flatnonzero(np.ptp(channels,axis=0)>1e-8)
    return frame,channels,active


def filtered(x,notch=True):
    sos=signal.butter(4,[20,110],btype='bandpass',fs=FS,output='sos')
    y=signal.sosfilt(sos,x,axis=0,zi=signal.sosfilt_zi(sos)[:,:,None]*x[0])[0]
    if notch:
        for frequency in (50,100):
            b,a=signal.iirnotch(frequency,30,FS)
            y=signal.lfilter(b,a,y,axis=0)
    return y


def features(x):
    rms=np.sqrt(np.mean(x*x,axis=0));mav=np.mean(abs(x),axis=0)
    wl=np.mean(abs(np.diff(x,axis=0)),axis=0)
    zc=np.mean((x[:-1]*x[1:]<0)&(abs(np.diff(x,axis=0))>5),axis=0)
    dx=np.diff(x,axis=0)
    ssc=np.mean((dx[:-1]*dx[1:]<0)&(np.maximum(abs(dx[:-1]),abs(dx[1:]))>5),axis=0)
    return np.stack([np.log1p(rms),np.log1p(mav),np.log1p(wl),zc,ssc],axis=1)


def metric(y,pred):
    return dict(balanced_accuracy=float(balanced_accuracy_score(y,pred)),
                macro_f1=float(f1_score(y,pred,average='macro')),
                confusion_matrix=confusion_matrix(y,pred,labels=[0,1]).tolist())


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--closed',type=Path,required=True)
    parser.add_argument('--extended',type=Path,required=True);parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    inputs=[args.closed,args.extended];names=['CLOSED','EXTENDED']
    loaded=[load(p) for p in inputs];active=np.flatnonzero(np.any([np.ptp(x,axis=0)>1e-8 for _,x,_ in loaded],axis=0))
    report=dict(fs=FS,window_samples=WINDOW,window_seconds=WINDOW/FS,
        active_channels=(active+1).tolist(),filter='Causal 20–110 Hz, notch 50 and 100 Hz Q=30',
        trim_seconds=2,split_guard_seconds=2,labels_assumed_whole_file=True,
        limitation='One recording per gesture: class and recording identity are confounded. No independent-session accuracy is estimable.',recordings=[],evaluations={})
    clean=[];plain=[];windows=[];rawfeat=[];guardfeat=[];labels=[];positions=[]
    for label,(frame,all_x,_) in enumerate(loaded):
        x=all_x[:,active];y=filtered(x);z=filtered(x,False)
        clean.append(y);plain.append(z)
        broad=z.copy()
        for stopband in ([45,55],[95,105]):
            broad=signal.sosfilt(signal.butter(4,stopband,btype='bandstop',fs=FS,output='sos'),broad,axis=0)
        idx=frame['Sample Index'].to_numpy();bad=np.flatnonzero(np.diff(idx)%256!=1)+1
        times=frame['Timestamp'].to_numpy()
        f,p=signal.welch(x[2*FS:-2*FS],fs=FS,nperseg=2048,axis=0)
        band=(f>=20)&(f<=110);line=((abs(f-50)<1.5)|(abs(f-100)<1.5))
        line_frac=np.sum(p[line],axis=0)/np.sum(p[band],axis=0)
        rms=np.sqrt(np.mean(y[2*FS:-2*FS]**2,axis=0))
        info=dict(label=names[label],path=str(inputs[label]),samples=len(x),duration_samples_s=len(x)/FS,
            duration_timestamps_s=float(times[-1]-times[0]),nonunit_counter_rows=bad.tolist(),
            all_zero_rows=np.flatnonzero(np.all(x==0,axis=1)).tolist(),
            dc_mean_uV=np.mean(x,axis=0).tolist(),raw_std_uV=np.std(x,axis=0).tolist(),
            filtered_rms_uV=rms.tolist(),broad_line_exclusion_rms_uV=np.sqrt(np.mean(broad[2*FS:-2*FS]**2,axis=0)).tolist(),line_power_fraction_20_110=line_frac.tolist(),
            clipping_187500uV_fraction=np.mean(abs(x)>187000,axis=0).tolist(),
            timestamps_monotonic=bool(np.all(np.diff(times)>=0)))
        report['recordings'].append(info)
        for start in range(2*FS,len(x)-2*FS-WINDOW+1,WINDOW):
            end=start+WINDOW
            if np.any((bad>=start-FS)&(bad<end+FS)):continue
            windows.append(features(y[start:end]));rawfeat.append(features(z[start:end]));guardfeat.append(features(broad[start:end]))
            labels.append(label);positions.append((start+end)/2/FS)
    X=np.array(windows);Xraw=np.array(rawfeat);Y=np.array(labels);T=np.array(positions)
    relative=np.zeros(len(Y));block=np.zeros(len(Y),int)
    for label in (0,1):
        mask=Y==label;relative[mask]=(T[mask]-T[mask].min())/(T[mask].max()-T[mask].min())
        block[mask]=np.minimum(4,(relative[mask]*5).astype(int))
    feature_sets={'all_active_channels':X.reshape(len(Y),-1),
                  'RMS_only':X[:,:,0],
                  'without_notch':Xraw.reshape(len(Y),-1),
                  'broad_line_exclusion_45_55_and_95_105':np.array(guardfeat).reshape(len(Y),-1),
                  'relative_RMS_pattern':X[:,:,0]-np.mean(X[:,:,0],axis=1,keepdims=True)}
    for j,ch in enumerate(active):feature_sets[f'CH{ch+1}_only']=X[:,j,:]
    specs={'LDA':lambda:make_pipeline(StandardScaler(),LinearDiscriminantAnalysis(solver='lsqr',shrinkage='auto')),
           'SVM_RBF':lambda:make_pipeline(StandardScaler(),SVC(C=1,gamma='scale',class_weight='balanced'))}
    predictions={}
    for feature_name,values in feature_sets.items():
        out={}
        for model_name,make_model in specs.items():
            results={}
            for split,early in [('train_early_test_late',True),('train_late_test_early',False)]:
                train=relative<.65 if early else relative>.35
                test=relative>=.75 if early else relative<=.25
                model=make_model().fit(values[train],Y[train]);pred=model.predict(values[test])
                results[split]=dict(**metric(Y[test],pred),n_train=int(train.sum()),n_test=int(test.sum()))
                if model_name=='LDA' and early:
                    predictions[feature_name]=(Y[test],pred)
            folded=[];all_true=[];all_pred=[]
            for fold in range(5):
                test=block==fold;train=~test
                for label in (0,1):
                    interval=T[test&(Y==label)]
                    train &= ~((Y==label)&(T>=interval.min()-2)&(T<=interval.max()+2))
                model=make_model().fit(values[train],Y[train]);pred=model.predict(values[test])
                folded.append(metric(Y[test],pred));all_true.extend(Y[test]);all_pred.extend(pred)
            results['five_purged_time_blocks']=dict(**metric(all_true,all_pred),folds=folded)
            out[model_name]=results
        report['evaluations'][feature_name]=out
    # Non-overlapping windows and block IDs make the split auditable.
    table=pd.DataFrame(dict(label=[names[v] for v in Y],time_s=T,time_block=block))
    for j,ch in enumerate(active):
        for k,name in enumerate(['log_rms','log_mav','log_wl','zc','ssc']):table[f'CH{ch+1}_{name}']=X[:,j,k]
    table.to_csv(args.out/'window_features.csv',index=False)
    (args.out/'results.json').write_text(json.dumps(report,indent=2))
    # Plot original amplitudes plus PSD. Original files are read-only.
    fig,axes=plt.subplots(len(active),2,figsize=(13,3.2*len(active)),squeeze=False)
    for j,ch in enumerate(active):
        for label,(_,x,_) in enumerate(loaded):
            n=len(x)//25;bins=x[:n*25,ch].reshape(n,25);bt=(np.arange(n)+.5)*.1
            axes[j,0].fill_between(bt,bins.min(axis=1),bins.max(axis=1),alpha=.25,label=names[label])
            f,p=signal.welch(x[2*FS:-2*FS,ch],fs=FS,nperseg=2048)
            axes[j,1].semilogy(f,p,label=names[label])
        axes[j,0].set(title=f'CH{ch+1}: raw EXG (100 ms min/max)',xlabel='Seconds',ylabel='uV')
        axes[j,1].set(title=f'CH{ch+1}: power spectrum (DC excluded)',xlabel='Hz',ylabel='uV²/Hz',xlim=(1,125))
        axes[j,0].legend();axes[j,1].legend();axes[j,1].axvline(50,color='gray',ls=':');axes[j,1].axvline(100,color='gray',ls=':')
    fig.tight_layout();fig.savefig(args.out/'raw_and_spectrum.png',dpi=160);plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(13,8))
    for j,ch in enumerate(active[:2]):
        for label in (0,1):
            mask=Y==label
            axes[0,j].plot(T[mask],np.expm1(X[mask,j,0]),label=names[label],lw=1)
        axes[0,j].set(title=f'CH{ch+1}: RMS after narrow 50/100 Hz notches',xlabel='Seconds',ylabel='uV');axes[0,j].legend()
    for label in (0,1):
        mask=Y==label
        if len(active)>1:axes[1,0].scatter(X[mask,0,0],X[mask,1,0],s=12,alpha=.7,label=names[label])
    axes[1,0].set(title='Two-channel amplitude features',xlabel='CH1 log(1+RMS)',ylabel='CH2 log(1+RMS)');axes[1,0].legend()
    true,pred=predictions['all_active_channels'];cm=confusion_matrix(true,pred,labels=[0,1])
    axes[1,1].imshow(cm,cmap='Blues');axes[1,1].set(xticks=[0,1],yticks=[0,1],xticklabels=names,yticklabels=names,xlabel='Predicted',ylabel='File label',title='LDA: early train / late test (same recordings)')
    for i in range(2):
        for j in range(2):axes[1,1].text(j,i,str(cm[i,j]),ha='center',va='center')
    fig.tight_layout();fig.savefig(args.out/'features_and_validation.png',dpi=160);plt.close(fig)
    broad_key='broad_line_exclusion_45_55_and_95_105'
    G=np.array(guardfeat)
    fig,axes=plt.subplots(2,2,figsize=(13,8))
    for j,ch in enumerate(active[:2]):
        for label in (0,1):
            mask=Y==label
            axes[0,j].plot(T[mask],np.expm1(G[mask,j,0]),label=names[label],lw=1)
        axes[0,j].set(title=f'CH{ch+1}: RMS excluding 45–55 / 95–105 Hz',xlabel='Seconds',ylabel='uV');axes[0,j].legend()
    keys=['all_active_channels',broad_key]
    labels_plot=['Narrow notches','Broad line exclusion']
    for i,model in enumerate(specs):
        scores=[report['evaluations'][k][model]['five_purged_time_blocks']['balanced_accuracy']*100 for k in keys]
        axes[1,0].bar(np.arange(2)+(i-.5)*.32,scores,width=.32,label=model)
    axes[1,0].set(xticks=[0,1],xticklabels=labels_plot,ylim=(0,100),ylabel='Balanced accuracy (%)',title='5 purged time blocks within the same two files');axes[1,0].legend()
    true,pred=predictions[broad_key];cm=confusion_matrix(true,pred,labels=[0,1])
    axes[1,1].imshow(cm,cmap='Blues');axes[1,1].set(xticks=[0,1],yticks=[0,1],xticklabels=names,yticklabels=names,xlabel='Predicted',ylabel='File label',title='Broad exclusion + LDA: early train / late test')
    for i in range(2):
        for j in range(2):axes[1,1].text(j,i,str(cm[i,j]),ha='center',va='center')
    fig.suptitle('Exploratory separability only — no independent recordings and no REST class',fontsize=12)
    fig.tight_layout();fig.savefig(args.out/'line_exclusion_validation.png',dpi=160);plt.close(fig)
    print(json.dumps(dict(recordings=report['recordings'],evaluations=report['evaluations']),indent=2))

if __name__=='__main__':main()
