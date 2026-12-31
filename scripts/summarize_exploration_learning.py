"""Recompute offline evidence from the saved model and actual demonstrations."""
import argparse
import json
from pathlib import Path
import numpy as np
from warehouse_exploration.learning import read_dataset,NumpyPolicy

def main():
    p=argparse.ArgumentParser()
    p.add_argument('study',type=Path);p.add_argument('--output',required=True,type=Path)
    args=p.parse_args();out=args.output;out.mkdir(parents=True,exist_ok=True)
    train,_,train_exclusions,_=read_dataset(args.study/'train','train')
    validation,_,val_exclusions,_=read_dataset(args.study/'validation','validation')
    policy=NumpyPolicy(args.study/'model/policy.json')
    features=np.concatenate([r['x'][r['mask']] for r in train])
    if not np.allclose(features.mean(axis=0),policy.mean,rtol=1e-6,atol=1e-6):
        raise ValueError('Training-only normalizer mismatch')
    rng=np.random.default_rng(17);correct=[];multi=[]
    raw_validation=[]
    for path in sorted((args.study/'validation').glob('*/decisions.jsonl')):
        status=json.loads((path.parent/'exploration.json').read_text())
        if status.get('valid'):
            raw_validation.extend(r for r in map(json.loads,path.read_text().splitlines()) if r['selected_index'] is not None)
    if len(raw_validation)!=len(validation):raise ValueError('Validation record mismatch')
    for row,raw in zip(validation,raw_validation):
        items=raw['candidates']
        if not np.allclose([i['features'] for i in items],row['x']):raise ValueError('Feature order mismatch')
        selected=policy.choose(items,row['mask'])
        correct.append(selected==row['label'])
        if row['mask'].sum()>1:multi.append(selected==row['label'])
        selected_id=items[selected]['id']
        for _ in range(10):
            permutation=rng.permutation(len(items))
            shuffled=[items[i] for i in permutation]
            if shuffled[policy.choose(shuffled,row['mask'][permutation])]['id']!=selected_id:
                raise ValueError('Inference changed under candidate permutation')
    params=sum(np.asarray(layer['weight']).size+np.asarray(layer['bias']).size
               for layer in policy.data['layers'])
    report=dict(parameter_count=params,training_decisions=len(train),validation_decisions=len(validation),
        training_multicandidate_decisions=sum(int(r['mask'].sum()>1) for r in train),
        validation_correct=int(sum(correct)),validation_accuracy=float(np.mean(correct)),
        validation_multicandidate_correct=int(sum(multi)),validation_multicandidate_count=len(multi),
        validation_multicandidate_accuracy=float(np.mean(multi)),
        training_no_label_records=len(train_exclusions),validation_no_label_records=len(val_exclusions),
        normalizer_check='Training feasible candidates only; verified against raw records',
        permutation_checks=len(validation)*10,permutation_checks_passed=True,
        warning='This is a small pilot dataset; offline accuracy is not exploration success.')
    (out/'offline_audit.json').write_text(json.dumps(report,indent=2))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    trace=np.genfromtxt(args.study/'model/training.csv',delimiter=',',names=True)
    fig,axes=plt.subplots(1,2,figsize=(8,3))
    axes[0].plot(trace['epoch'],trace['train_loss'],label='Training')
    axes[0].plot(trace['epoch'],trace['validation_loss'],label='Validation')
    best=int(np.argmin(trace['validation_loss']))
    axes[0].axvline(trace['epoch'][best],color='.5',ls='--',label='Selected checkpoint')
    axes[0].set(xlabel='Epoch',ylabel='Masked cross entropy')
    axes[0].legend(fontsize=7)
    axes[1].plot(trace['epoch'],trace['validation_accuracy']*100,label='All decisions')
    axes[1].plot(trace['epoch'],trace['validation_multicandidate_accuracy']*100,label='Multiple feasible candidates')
    axes[1].set(xlabel='Epoch',ylabel='Validation teacher agreement (%)',ylim=(0,105))
    axes[1].legend(fontsize=7)
    fig.tight_layout();fig.savefig(out/'learning.png',dpi=170);plt.close(fig)
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
