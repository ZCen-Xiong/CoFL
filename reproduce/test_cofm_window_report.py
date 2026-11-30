import pytest
from cofl.experiments.cofm_window_report import continuity_segments


def record(frame,status='ok',route='one',time=None,point=None):
    return dict(route=route,frame=frame,status=status,timestamp_s=frame*.2 if time is None else time,
                measured_cog_world=[frame*.05,0.] if point is None else point)


def test_continuous_feasibility_splits_at_failure_route_and_clock_gap():
    values=[record(0),record(1),record(2,'failed'),record(3),record(4,time=1.2),
            record(0,'failed',route='two')]
    result=continuity_segments(values)
    assert result['one']['segment_lengths_frames']==[2,1,1]
    assert result['one']['longest_successive_frames']==2
    assert result['one']['longest_observed_duration_s']==pytest.approx(.2)
    assert result['one']['recorded_cog_distance_in_longest_segment_m']==pytest.approx(.05)
    assert result['two']['longest_successive_frames']==0
    assert result['two']['longest_observed_duration_s'] is None
    assert result['two']['recorded_cog_distance_in_longest_segment_m'] is None


def test_missing_pose_is_unmeasured_and_one_observed_point_has_zero_travel():
    value=record(0);value.pop('measured_cog_world')
    assert continuity_segments([value])['one']['recorded_cog_distance_in_longest_segment_m'] is None
    assert continuity_segments([record(0)])['one']['recorded_cog_distance_in_longest_segment_m']==0.
