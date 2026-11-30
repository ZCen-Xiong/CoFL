"""Local companion ranking cannot silently become a global or zero-field metric."""
from copy import deepcopy
import pytest
from cofl.experiments.cofm_local_selection import local_score,rank_candidates


def candidate(local,global_mean,field=.04):
    return dict(heldout_field_rmse=field,aligned_pair_rmse=.01,by_house={
        'one':dict(aligned_pair_angle_mean_deg=global_mean,aligned_pair_angle_p95_deg=global_mean*2,
                   near_gap=dict(world_pair_count=10,radius_from_measured_gap_m=.75,
                                 aligned_pair_angle_mean_deg=local,aligned_pair_angle_p95_deg=local*2)),
        'two':dict(aligned_pair_angle_mean_deg=global_mean,aligned_pair_angle_p95_deg=global_mean*2,
                   near_gap=dict(world_pair_count=1000,radius_from_measured_gap_m=.75,
                                 aligned_pair_angle_mean_deg=local*2,aligned_pair_angle_p95_deg=local*4))})


def test_local_choice_is_house_balanced_and_can_differ_from_global_choice():
    a=candidate(3.,1.);b=candidate(1.,2.)
    assert local_score(a)==13.5
    assert local_score(b)==4.5
    ranked=rank_candidates({'global':a,'local':b},dict(heldout_field_rmse=.05,aligned_pair_rmse=.02))
    assert ranked[0][0]=='local'


def test_local_score_cannot_select_bad_fidelity_or_drop_unobserved_houses():
    good=candidate(2.,1.);bad=candidate(.01,1.,field=.2)
    ranked=rank_candidates({'good':good,'collapsed':bad},dict(heldout_field_rmse=.05,aligned_pair_rmse=.02))
    assert [n for n,_ in ranked]==['good']
    missing=deepcopy(good);missing['by_house']['two']['near_gap']['world_pair_count']=0
    with pytest.raises(ValueError,match='every validation house'):local_score(missing)
