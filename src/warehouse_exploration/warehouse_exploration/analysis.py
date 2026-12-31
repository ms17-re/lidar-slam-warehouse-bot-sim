"""Measured closed-loop summaries and clearly labeled telemetry replay videos."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import numpy as np

POLICIES=('nearest','teacher','learned')
COLORS={'nearest':'#2979b5','teacher':'#d17814','learned':'#239161'}

def read_curve(folder):
    with (folder/'coverage.csv').open() as f:
        rows=list(csv.DictReader(f))
    return {k:np.asarray([float(r[k]) for r in rows]) for k in rows[0]} if rows else {}


def score_budget_window(row,curve):
    """Use only recorded samples at/before budget; retain the untrimmed endpoint."""
    row=dict(row)
    budget=float(row['fixed_budget_s'])
    eligible=np.flatnonzero(curve['elapsed_s']<=budget+1e-9)
    if not len(eligible):
        row.update(valid=False,error='No coverage sample inside evaluation budget')
        return row
    last=int(eligible[-1])
    row['untrimmed_final_coverage']=row['final_coverage']
    row['untrimmed_actual_path_m']=row['actual_path_m']
    row['scored_duration_s']=float(curve['elapsed_s'][last])
    row['final_coverage']=float(curve['coverage'][last])
    row['actual_path_m']=float(curve['path_m'][last])
    reached=eligible[curve['coverage'][eligible]>=row['coverage_threshold']]
    row['threshold_reached']=bool(len(reached))
    row['threshold_timeout']=not bool(len(reached))
    row['time_to_threshold_s']=float(curve['elapsed_s'][reached[0]]) if len(reached) else None
    row['distance_to_threshold_m']=float(curve['path_m'][reached[0]]) if len(reached) else None
    return row

def forward(curve,times):
    # No linear interpolation that would imply coverage before its observation.
    i=np.searchsorted(curve['elapsed_s'],times,side='right')-1
    return np.where(i>=0,curve['coverage'][np.maximum(i,0)],np.nan)

def write_csv(path,rows):
    if not rows: return
    keys=list(dict.fromkeys(k for row in rows for k in row))
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)

def replay(group,out,name):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation,FFMpegWriter
    curves={p:read_curve(folder) for p,folder,row in group}
    budget=max(row['fixed_budget_s'] for _,_,row in group)
    fig,axes=plt.subplots(1,len(group),figsize=(10,3.8),squeeze=False)
    from warehouse_exploration.replay_assets import image_for
    artists=[]
    for ax,(policy,folder,result) in zip(axes[0],group):
        grid=np.load(folder/'evaluation_grid.npz')
        bounds=grid['bounds']; extent=[bounds[0],bounds[2],bounds[1],bounds[3]]
        # Truth geometry is for visualization only, never a policy input.
        history_path=folder/'observed_history.npz'
        history=None
        if history_path.exists():
            with np.load(history_path) as stored:
                history=dict(times=stored['times'],observed=stored['observed'])
        decisions=[json.loads(line) for line in (folder/'decisions.jsonl').read_text().splitlines()]
        outcomes={r['decision_id']:r for r in map(json.loads,(folder/'outcomes.jsonl').read_text().splitlines())}
        targets=[(r['elapsed_s'],outcomes.get(r['decision_id'],{}).get('elapsed_s',budget),
                  r['candidates'][r['selected_index']]['pose']) for r in decisions if r['selected_index'] is not None]
        target,=ax.plot([],[],marker='*',color='black',ms=9,linestyle='none')
        empty=np.zeros_like(grid['reachable'])
        background=ax.imshow(image_for(grid,empty,COLORS[policy]),origin='lower',extent=extent)
        ax.set(xlim=extent[:2],ylim=extent[2:],xlabel='world x (m)',ylabel='world y (m)')
        ax.set_title(policy)
        line,=ax.plot([],[],color=COLORS[policy],lw=1.6)
        dot,=ax.plot([],[],'o',color=COLORS[policy],ms=5)
        label=ax.text(.02,.02,'',transform=ax.transAxes,fontsize=8,
                      bbox=dict(facecolor='white',alpha=.85,edgecolor='none'))
        artists.append((line,dot,label,curves[policy],result,background,grid,history,policy,target,targets))
    fig.suptitle('Recorded map/trajectory replay at 4x • star: active target • not a Gazebo screen capture',fontsize=10)
    fig.tight_layout(rect=(0,0,1,.92))
    def update(t):
        for line,dot,label,curve,result,background,grid,history,policy,target,targets in artists:
            if history is not None:
                index=np.searchsorted(history['times'],t,side='right')-1
                observed=history['observed'][index] if index>=0 else np.zeros_like(grid['reachable'])
                background.set_data(image_for(grid,observed,COLORS[policy]))
            keep=curve['elapsed_s']<=t
            x=curve['truth_x'][keep]-4; y=curve['truth_y'][keep]-3
            line.set_data(x,y)
            dot.set_data(x[-1:],y[-1:])
            active=[pose for begin,end,pose in targets if begin<=t<end]
            target.set_data([active[-1][0]-4] if active else [],[active[-1][1]-3] if active else [])
            cov=forward(curve,np.array([t]))[0]
            label.set_text(f't={t:5.1f}s  coverage={cov:.1%}\n'+
                ('stopped: '+result['stop_reason'] if t>result['observed_duration_s'] else 'exploring'))
        return []
    animation=FuncAnimation(fig,update,frames=np.linspace(0,budget,181),blit=False)
    animation.save(out/(name+'.mp4'),writer=FFMpegWriter(fps=6,codec='libx264',
        extra_args=['-pix_fmt','yuv420p','-crf','24']),dpi=90)
    plt.close(fig)

def main():
    p=argparse.ArgumentParser()
    p.add_argument('campaign',type=Path)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--videos',type=int,default=2)
    args=p.parse_args()
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    root=args.campaign.resolve();out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    rows=json.loads((root/'campaign_results.json').read_text())
    expected=json.loads((root/'expected_episodes.json').read_text())
    rows=[score_budget_window(r,read_curve(root/r['episode_id'])) if r.get('valid') else r for r in rows]
    write_csv(out/'episodes.csv',rows)
    budgets=[r['fixed_budget_s'] for r in rows if r.get('valid')]
    if not budgets: raise ValueError('No valid evaluation telemetry; no plot can be produced')
    budget=max(budgets); times=np.arange(0,budget+1)
    summaries=[]; paired={}
    fig,ax=plt.subplots(figsize=(7,4))
    for policy in POLICIES:
        attempts=[r for r in rows if r['policy']==policy]
        if not attempts: continue
        valid=[r for r in attempts if r.get('valid')]
        reached=[r for r in valid if r['threshold_reached']]
        summary=dict(policy=policy,attempts=len(attempts),valid=len(valid),invalid=len(attempts)-len(valid),
            threshold_reached=len(reached),threshold_timeouts=sum(r['threshold_timeout'] for r in valid),
            collisions=sum(r['collision_episodes'] for r in valid),
            failed_goals=sum(r['failed_goals'] for r in valid),
            mean_final_coverage=float(np.mean([r['final_coverage'] for r in valid])) if valid else None,
            mean_time_to_threshold_reached_only_s=float(np.mean([r['time_to_threshold_s'] for r in reached])) if reached else None,
            mean_distance_to_threshold_reached_only_m=float(np.mean([r['distance_to_threshold_m'] for r in reached])) if reached else None,
            mean_actual_path_all_valid_m=float(np.mean([r['actual_path_m'] for r in valid])) if valid else None,
            mean_repeated_target_visits=float(np.mean([r['repeated_target_visits'] for r in valid])) if valid else None,
            mean_repeated_truth_grid_visits=float(np.mean([r['repeated_truth_grid_visits'] for r in valid])) if valid else None,
            mean_episode_decision_latency_ms=float(np.mean([r['decision_latency_ms_mean'] for r in valid if r['decision_latency_ms_mean'] is not None])) if valid else None)
        outcomes=[];selected_latencies=[]
        for result in valid:
            folder=root/result['episode_id']
            outcomes.extend(map(json.loads,(folder/'outcomes.jsonl').read_text().splitlines()))
            selected_latencies.extend(r['decision_latency_ms'] for r in map(json.loads,(folder/'decisions.jsonl').read_text().splitlines()) if r['selected_index'] is not None)
        for status in ('succeeded','aborted','rejected','timeout','canceled','collision'):
            summary['goals_'+status]=sum(r['outcome']==status for r in outcomes)
        for reason in ('replan','budget','target_invalidated'):
            summary['canceled_'+reason]=sum(r.get('cancel_reason')==reason for r in outcomes)
        summary['selected_decisions']=len(selected_latencies)
        summary['selected_decision_latency_ms_mean']=float(np.mean(selected_latencies)) if selected_latencies else None
        summary['selected_decision_latency_ms_p95']=float(np.percentile(selected_latencies,95)) if selected_latencies else None
        summaries.append(summary)
        curves=[]
        for row in valid:
            folder=root/row['episode_id']; curve=read_curve(folder)
            curves.append(forward(curve,times))
            ax.step(curve['elapsed_s'],curve['coverage']*100,where='post',color=COLORS[policy],alpha=.15)
            key=(row['family'],row['layout_seed'],row['simulation_seed'])
            paired.setdefault(key,[]).append((policy,folder,row))
        if curves:
            array=np.asarray(curves)
            ax.plot(times,np.nanmean(array,axis=0)*100,label=f'{policy} (valid {len(valid)}/{len(attempts)})',color=COLORS[policy],lw=2)
    ax.axhline(90,color='.4',ls='--',lw=1)
    ax.set(xlabel='Simulation time since episode start (s)',ylabel='Reachable-area coverage (%)',ylim=(0,100),xlim=(0,budget))
    ax.legend();ax.grid(alpha=.2);fig.tight_layout();fig.savefig(out/'coverage.png',dpi=170);plt.close(fig)
    write_csv(out/'summary.csv',summaries)
    (out/'summary.json').write_text(json.dumps(summaries,indent=2,allow_nan=False))
    complete=[(key,g) for key,g in sorted(paired.items()) if {x[0] for x in g}==set(POLICIES)]
    pair_rows=[]
    for key,g in complete:
        by={p:r for p,_,r in g}
        pair_rows.append(dict(family=key[0],layout_seed=key[1],simulation_seed=key[2],
            learned_minus_teacher_coverage=by['learned']['final_coverage']-by['teacher']['final_coverage'],
            teacher_minus_nearest_coverage=by['teacher']['final_coverage']-by['nearest']['final_coverage']))
    write_csv(out/'paired_comparisons.csv',pair_rows)
    manifest=dict(analysis_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),numpy_version=np.__version__,matplotlib_version=matplotlib.__version__,source_campaign=str(root),source_results_sha256=hashlib.sha256((root/'campaign_results.json').read_bytes()).hexdigest(),
        expected_episodes=len(expected),recorded_episodes=len(rows),complete_three_policy_pairs=len(complete),
        curve_rule='Score samples at or before the fixed budget; forward fill observations and carry early terminal coverage to budget. Invalid episodes are counted separately.',
        video_rule='First complete held-out triples in lexicographic layout/seed order. Recorded 1 Hz truth telemetry; no synthetic rollouts.')
    (out/'analysis_manifest.json').write_text(json.dumps(manifest,indent=2))
    lines=['# Measured exploration results','',
        f'{len(rows)} recorded attempts / {len(expected)} expected; {len(complete)} complete matched comparisons.','',
        '| Policy | Valid / attempts | 90% reached | Timeouts | Final coverage | Collisions | Failed goals |',
        '|---|---:|---:|---:|---:|---:|---:|']
    for r in summaries:
        coverage='—' if r['mean_final_coverage'] is None else f"{r['mean_final_coverage']:.1%}"
        lines.append(f"| {r['policy']} | {r['valid']}/{r['attempts']} | {r['threshold_reached']} | {r['threshold_timeouts']} | {coverage} | {r['collisions']} | {r['failed_goals']} |")
    lines+=['','Unreached thresholds have null time and distance in episodes.csv. Reached-only averages in summary.csv are conditional and must be read with timeout counts. Failures remain in coverage statistics; invalid infrastructure episodes are counted separately. Failed-goal totals include cancellations; summary.csv separates their reasons. Decision latency includes frontier generation and Nav2 path checks; selected-decision latency excludes no-target polling.','',
        'Scores use only samples at or before the budget (1 Hz sampling); untrimmed endpoints remain in episodes.csv. Curves carry early terminal coverage to the common budget. Thin traces show individual valid episodes. Videos are recorded-telemetry replays on truth geometry, not simulator screen recordings.','']
    (out/'results.md').write_text('\n'.join(lines))
    from warehouse_exploration.replay_assets import extract_history,plot_final_maps
    for _,group in complete:
        for _,folder,_ in group:extract_history(folder)
    plot_final_maps(complete,out)
    for key,group in complete[:args.videos]:
        ordered=sorted(group,key=lambda x:POLICIES.index(x[0]))
        replay(ordered,out,f'comparison_layout{key[1]}_sim{key[2]}')
    print('\n'.join(lines),flush=True)

if __name__=='__main__':main()
