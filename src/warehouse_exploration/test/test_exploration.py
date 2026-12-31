"""Small, deterministic tests of decisions and protocol invariants."""
import json
import math
from pathlib import Path
import numpy as np
import pytest
from warehouse_exploration.frontiers import Grid,frontier_mask,travel_distances,candidates,choose,FEATURES
from warehouse_exploration.goal_state import GoalState
from warehouse_exploration.learning import masked_choice
from warehouse_exploration.layouts import generate,verify_splits
from warehouse_exploration.coverage import Coverage

ROOT=Path(__file__).resolve().parents[3]
CONFIG=json.loads((ROOT/'src/warehouse_exploration/config/exploration.json').read_text())

def test_frontier_is_free_and_four_adjacent():
    a=np.full((5,5),100); a[2,2]=0; a[1,1]=-1
    assert not frontier_mask(a)[2,2]
    a[2,1]=-1
    assert frontier_mask(a)[2,2]
    assert not frontier_mask(a)[2,1]

def test_no_diagonal_corner_cutting():
    safe=np.eye(3,dtype=bool)
    d=travel_distances(safe,(0,0),1)
    assert np.isinf(d[1,1])
    safe[:]=True
    assert travel_distances(safe,(0,0),1)[2,2]==pytest.approx(2*math.sqrt(2))

def test_rotated_grid_centers_round_trip():
    g=Grid(np.zeros((8,9)),.1,(2,-3,.7))
    for r,c in [(0,0),(5,7),(7,8)]:
        assert g.index(*g.world(r,c))==(r,c)

def test_candidates_have_clearance_and_observed_features():
    a=np.full((80,80),-1); a[10:65,10:65]=0
    a[25:40,35:40]=100
    g=Grid(a,.1,(0,0,0))
    items,reason=candidates(g,(2,2,0),0,0,[],CONFIG)
    assert items and reason=='candidates'
    for item in items:
        r,c=g.index(*item['pose'][:2])
        assert a[r,c]==0
        assert item['features'][3]>=CONFIG['approach_clearance_m']
        assert len(item['features'])==len(FEATURES)
        assert np.isfinite(item['features']).all()

def test_failed_target_cooldown():
    g=Grid(np.pad(np.zeros((50,50)),10,constant_values=-1),.1,(0,0,0))
    items,_=candidates(g,(2,2,0),0,0,[],CONFIG)
    history=[dict(pose=i['pose'],elapsed_s=0,outcome='aborted') for i in items]
    current,_=candidates(g,(2,2,0),1,0,history,CONFIG)
    assert not current

def test_masking_and_order_invariance():
    assert masked_choice([1,100,2],[True,False,True],['a','b','c'])==2
    assert masked_choice([1,2],[False,False],['a','b']) is None
    scores=np.array([2.,2.,1.]); ids=['a','z','b']; mask=np.ones(3,bool)
    best=ids[masked_choice(scores,mask,ids)]
    for permutation in ([2,0,1],[1,2,0]):
        p=np.array(permutation)
        assert np.array(ids)[p][masked_choice(scores[p],mask[p],np.array(ids)[p])]==best

def test_cancel_must_resolve_before_new_goal():
    state=GoalState(); state.request(); state.accepted(True); state.cancel('timeout')
    with pytest.raises(RuntimeError): state.request()
    assert state.terminal(5)=='timeout'
    state.request(); state.accepted(False)
    assert state.state=='rejected'
    state.request(); state.accepted(True)
    assert state.terminal(4)=='succeeded'

def test_layout_and_seed_splits_are_disjoint():
    splits=json.loads((ROOT/'src/warehouse_exploration/config/splits.json').read_text())
    verify_splits(splits)
    for family in ('aisles','staggered','alcoves','rooms'):
        assert generate(family,33)==generate(family,33)
        coverage=Coverage(generate(family,33))
        assert coverage.reachable.any()
        if family=='rooms': assert coverage.unreachable.any()

def test_unknown_and_unreachable_space_do_not_inflate_coverage():
    layout=generate('rooms',301); coverage=Coverage(layout)
    unknown=Grid(np.full((100,120),-1),.1,(-2,-2,0))
    assert coverage.update(unknown,(-4,-3,0))==0
    free=Grid(np.zeros((100,120)),.1,(-2,-2,0))
    assert coverage.update(free,(-4,-3,0))==1
    assert not (coverage.observed&coverage.unreachable).any()


def test_evaluation_does_not_credit_late_coverage():
    from warehouse_exploration.analysis import score_budget_window
    row=dict(fixed_budget_s=120,coverage_threshold=.9,final_coverage=1.,
             actual_path_m=4.,valid=True)
    curve=dict(elapsed_s=np.array([0.,119.,121.]),coverage=np.array([.2,.8,1.]),
               path_m=np.array([0.,3.,4.]))
    scored=score_budget_window(row,curve)
    assert scored['final_coverage']==.8
    assert scored['untrimmed_final_coverage']==1
    assert scored['time_to_threshold_s'] is None and scored['threshold_timeout']
    assert scored['actual_path_m']==3.
