"""CPU PyTorch behavior cloning; exported shared-candidate MLP runs with NumPy in ROS."""
import argparse
import copy
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
from warehouse_exploration.frontiers import FEATURES

def masked_choice(scores,mask,ids):
    scores=np.asarray(scores); mask=np.asarray(mask,dtype=bool)
    if scores.shape!=mask.shape or len(ids)!=len(mask): raise ValueError('Mask shape mismatch')
    valid=np.flatnonzero(mask)
    if not len(valid): return None
    if not np.isfinite(scores[valid]).all(): raise ValueError('Nonfinite valid candidate scores')
    return int(max(valid,key=lambda i:(float(scores[i]),ids[i])))

class NumpyPolicy:
    def __init__(self,path):
        self.data=json.loads(Path(path).read_text())
        if self.data['feature_names']!=list(FEATURES): raise ValueError('Feature schema mismatch')
        self.mean=np.asarray(self.data['mean'],dtype=np.float32)
        self.scale=np.asarray(self.data['scale'],dtype=np.float32)
        self.layers=[(np.asarray(x['weight'],dtype=np.float32),np.asarray(x['bias'],dtype=np.float32))
                     for x in self.data['layers']]
        if not (np.isfinite(self.mean).all() and np.isfinite(self.scale).all() and (self.scale>0).all()):
            raise ValueError('Invalid training normalizer')

    def scores(self,features):
        x=(np.asarray(features,dtype=np.float32)-self.mean)/self.scale
        for i,(w,b) in enumerate(self.layers):
            x=x@w.T+b
            if i<len(self.layers)-1: x=np.tanh(x)
        return x[...,0]

    def choose(self,items,mask):
        if not items: return None
        return masked_choice(self.scores([i['features'] for i in items]),mask,[i['id'] for i in items])

def build_model():
    import torch
    class Scorer(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.net=torch.nn.Sequential(torch.nn.Linear(len(FEATURES),32),torch.nn.Tanh(),
                torch.nn.Linear(32,16),torch.nn.Tanh(),torch.nn.Linear(16,1))
        def forward(self,x,mask):
            if not bool(mask.any(dim=1).all()): raise ValueError('Every training row needs a valid candidate')
            return self.net(x).squeeze(-1).masked_fill(~mask,float('-inf'))
    return Scorer()

def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def read_dataset(directory,split):
    records=[]; episodes=[]; exclusions=[]; hashes={}
    for path in sorted(Path(directory).glob('*/episode.json')):
        episode=json.loads(path.read_text())
        if episode['split']!=split or episode['policy']!='teacher':
            raise ValueError('Teacher-only split mismatch: '+str(path))
        episodes.append(episode)
        hashes[str(path)]=sha(path)
        decision_path=path.parent/'decisions.jsonl'
        status_path=path.parent/'exploration.json'
        if not decision_path.exists() or not status_path.exists():
            exclusions.append(dict(episode=episode['id'],reason='missing observation record')); continue
        status=json.loads(status_path.read_text())
        if not status.get('valid'):
            exclusions.append(dict(episode=episode['id'],reason='infrastructure-invalid observations')); continue
        hashes[str(decision_path)]=sha(decision_path)
        hashes[str(status_path)]=sha(status_path)
        for line in decision_path.read_text().splitlines():
            row=json.loads(line)
            if row['feature_names']!=list(FEATURES): raise ValueError('Feature order changed')
            chosen=row['selected_index']
            if chosen is None:
                exclusions.append(dict(episode=episode['id'],decision=row['decision_id'],reason='no feasible candidate label'))
                continue
            x=np.asarray([c['features'] for c in row['candidates']],dtype=np.float32)
            mask=np.asarray(row['mask'],dtype=bool)
            if not mask[chosen] or not np.isfinite(x).all(): raise ValueError('Invalid demonstration')
            records.append(dict(x=x,mask=mask,label=chosen,episode=episode['id']))
    if not records: raise ValueError('No actual usable demonstrations in '+str(directory))
    return records,episodes,exclusions,hashes

def collate(records,mean,scale):
    import torch
    n=max(len(r['mask']) for r in records)
    x=np.zeros((len(records),n,len(FEATURES)),dtype=np.float32)
    mask=np.zeros((len(records),n),dtype=bool)
    for i,row in enumerate(records):
        size=len(row['mask']); x[i,:size]=(row['x']-mean)/scale; mask[i,:size]=row['mask']
    return torch.from_numpy(x),torch.from_numpy(mask),torch.tensor([r['label'] for r in records])

def main():
    import torch
    parser=argparse.ArgumentParser()
    parser.add_argument('--train',required=True,type=Path)
    parser.add_argument('--validation',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--epochs',type=int,default=120)
    parser.add_argument('--seed',type=int,default=7)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    train,train_episodes,excluded_train,hashes_train=read_dataset(args.train,'train')
    validation,val_episodes,excluded_val,hashes_val=read_dataset(args.validation,'validation')
    for field in ('family','layout_seed'):
        if {e[field] for e in train_episodes}&{e[field] for e in val_episodes}:
            raise ValueError('Layout split leakage: '+field)
    valid_features=np.concatenate([r['x'][r['mask']] for r in train])
    mean=valid_features.mean(axis=0).astype(np.float32)
    scale=np.maximum(valid_features.std(axis=0),1e-5).astype(np.float32)
    np.random.seed(args.seed); torch.manual_seed(args.seed)
    torch.set_num_threads(2); torch.use_deterministic_algorithms(True)
    model=build_model()
    optimizer=torch.optim.Adam(model.parameters(),lr=.003,weight_decay=1e-4)
    loss_function=torch.nn.CrossEntropyLoss()
    rng=np.random.default_rng(args.seed)
    xv,mv,yv=collate(validation,mean,scale)
    best=None; best_loss=float('inf'); trace=[]
    for epoch in range(args.epochs):
        model.train(); losses=[]
        order=rng.permutation(len(train))
        for start in range(0,len(order),16):
            batch=[train[i] for i in order[start:start+16]]
            x,mask,y=collate(batch,mean,scale)
            optimizer.zero_grad()
            loss=loss_function(model(x,mask),y)
            loss.backward(); optimizer.step(); losses.append(float(loss.detach()))
        model.eval()
        with torch.no_grad():
            scores=model(xv,mv); vl=float(loss_function(scores,yv))
            correct=scores.argmax(dim=1)==yv
            accuracy=float(correct.float().mean())
            multi=mv.sum(dim=1)>1
            multi_accuracy=float(correct[multi].float().mean()) if bool(multi.any()) else None
        trace.append(dict(epoch=epoch+1,train_loss=float(np.mean(losses)),
                          validation_loss=vl,validation_accuracy=accuracy,
                          validation_multicandidate_accuracy=multi_accuracy))
        if vl<best_loss: best_loss=vl; best=copy.deepcopy(model.state_dict())
    model.load_state_dict(best); model.eval()
    layers=[dict(weight=layer.weight.detach().numpy().tolist(),bias=layer.bias.detach().numpy().tolist())
            for layer in model.net if isinstance(layer,torch.nn.Linear)]
    exported=dict(schema_version=1,architecture='shared_candidate_mlp_tanh_10_32_16_1',
        feature_names=list(FEATURES),mean=mean.tolist(),scale=scale.tolist(),layers=layers,
        train_episode_ids=[e['id'] for e in train_episodes],
        validation_episode_ids=[e['id'] for e in val_episodes])
    checkpoint=args.output/'policy.json'
    checkpoint.write_text(json.dumps(exported,indent=2,allow_nan=False))
    deployed=NumpyPolicy(checkpoint)
    with torch.no_grad():
        raw=np.concatenate([r['x'] for r in validation])
        expected=model.net(torch.from_numpy((raw-mean)/scale)).numpy()[:,0]
    parity=float(np.max(np.abs(expected-deployed.scores(raw))))
    if parity>1e-4: raise RuntimeError('Exported inference disagrees with PyTorch')
    with (args.output/'training.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(trace[0])); writer.writeheader(); writer.writerows(trace)
    with torch.no_grad():
        final_scores=model(xv,mv)
        accuracy=float((final_scores.argmax(dim=1)==yv).float().mean())
    report=dict(torch_version=torch.__version__,device='cpu',seed=args.seed,epochs=args.epochs,
        training_decisions=len(train),validation_decisions=len(validation),
        training_multicandidate_decisions=sum(r['mask'].sum()>1 for r in train),
        validation_multicandidate_decisions=sum(r['mask'].sum()>1 for r in validation),
        validation_accuracy=accuracy,best_validation_loss=best_loss,
        export_max_absolute_error=parity,normalizer_fitted_on='training feasible candidates only',
        training_exclusions=excluded_train,validation_exclusions=excluded_val,
        source_sha256=sha(__file__),inputs_sha256={**hashes_train,**hashes_val},policy_sha256=sha(checkpoint),
        note='Offline agreement is not closed-loop performance; no test episode is used for training or selection.')
    (args.output/'training_manifest.json').write_text(json.dumps(report,indent=2,default=int))
    print(json.dumps(report,default=int),flush=True)

if __name__=='__main__': main()
