"""Run with the isolated training Python; no ROS process or GPU required."""
import numpy as np
import pytest
torch=pytest.importorskip('torch')
from warehouse_exploration.learning import build_model,collate
from warehouse_exploration.frontiers import FEATURES

def test_shared_scorer_is_permutation_equivariant_and_masks_padding():
    torch.manual_seed(7)
    model=build_model().eval()
    x=torch.randn(2,4,len(FEATURES))
    mask=torch.tensor([[True,True,False,False],[True,True,True,False]])
    scores=model(x,mask)
    changed=x.clone();changed[~mask]=10000
    assert torch.allclose(scores[mask],model(changed,mask)[mask])
    assert bool(torch.isneginf(scores[~mask]).all())
    p=torch.tensor([2,0,3,1])
    assert torch.allclose(model(x[:,p],mask[:,p]),scores[:,p])
    with pytest.raises(ValueError):model(x,torch.zeros_like(mask))

def test_variable_candidate_collation_and_loss():
    records=[dict(x=np.ones((2,len(FEATURES)),np.float32),mask=np.array([True,False]),label=0),
             dict(x=np.zeros((3,len(FEATURES)),np.float32),mask=np.array([True,True,True]),label=2)]
    x,mask,y=collate(records,np.zeros(len(FEATURES)),np.ones(len(FEATURES)))
    assert x.shape==(2,3,len(FEATURES))
    assert mask.tolist()==[[True,False,False],[True,True,True]]
    model=build_model()
    loss=torch.nn.functional.cross_entropy(model(x,mask),y)
    assert torch.isfinite(loss)
    loss.backward()
    assert all(torch.isfinite(p.grad).all() for p in model.parameters() if p.grad is not None)
