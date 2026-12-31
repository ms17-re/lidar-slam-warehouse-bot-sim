"""Post-hoc teacher comparisons on learned rollouts; never used to train/select a model."""
import argparse
import json
from pathlib import Path
import numpy as np
from warehouse_exploration.frontiers import choose,FEATURES
from warehouse_exploration.learning import read_dataset,NumpyPolicy

def main():
    p=argparse.ArgumentParser()
    p.add_argument('study',type=Path);p.add_argument('--output',required=True,type=Path)
    args=p.parse_args()
    training,*_=read_dataset(args.study/'train','train')
    values=np.concatenate([r['x'][r['mask']] for r in training])
    low,high=values.min(axis=0),values.max(axis=0)
    model=NumpyPolicy(args.study/'model/policy.json')
    cases=[];total=0;agreements=0;multi=0;multi_agreements=0
    for folder in sorted((args.study/'test').glob('*_learned')):
        outcomes={r['decision_id']:r for r in map(json.loads,(folder/'outcomes.jsonl').read_text().splitlines())}
        evaluation=json.loads((folder/'evaluation.json').read_text())
        for row in map(json.loads,(folder/'decisions.jsonl').read_text().splitlines()):
            selected=row['selected_index']
            if selected is None:continue
            items,mask=row['candidates'],row['mask']
            teacher=choose(items,mask,'teacher')
            agree=selected==teacher
            total+=1;agreements+=int(agree)
            if sum(mask)>1:multi+=1;multi_agreements+=int(agree)
            outcome=outcomes[row['decision_id']]
            if outcome['outcome']!='succeeded':
                x=np.asarray(items[selected]['features'])
                outside=[FEATURES[i] for i in np.flatnonzero((x<low)|(x>high))]
                cases.append(dict(episode=folder.name,decision_id=row['decision_id'],
                    decision_elapsed_s=row['elapsed_s'],outcome=outcome,
                    teacher_agreed=agree,selected_candidate=items[selected],
                    teacher_candidate=items[teacher],selected_numpy_scores=model.scores([i['features'] for i in items]).tolist(),
                    selected_features_outside_training_range=outside,
                    cancellation_before_90pct=outcome['elapsed_s']<evaluation['time_to_threshold_s']
                        if evaluation['time_to_threshold_s'] is not None else None))
    report=dict(note='Retrospective analysis only; test observations do not update the model.',
        learned_choices=total,teacher_agreements=agreements,
        learned_multicandidate_choices=multi,multicandidate_teacher_agreements=multi_agreements,
        unsuccessful_choices=cases,
        causal_limit='Different teacher preference or feature extrapolation does not prove why Nav2 was slow; no counterfactual rollout is claimed.')
    args.output.write_text(json.dumps(report,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='unsuccessful_choices'},indent=2))

if __name__=='__main__':main()
