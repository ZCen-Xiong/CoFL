import pytest
from cofl.experiments.cofm_map_timing import fixed_cases, duration_summary, benchmark_call


def test_cases_frozen_per_split_order_not_method_performance():
    cases=[dict(id='t0',split='test',frames=[{}]),dict(id='a',split='train',frames=[{}]),
           dict(id='v',split='validation',frames=[{}]),dict(id='b',split='train',frames=[{}])]
    assert [c['id'] for c in fixed_cases(cases)]==['a','v','t0']
    with pytest.raises(ValueError):fixed_cases(cases[:2])


def test_warmup_excluded_and_unavailable_returns_separate():
    states=iter([True,True,True,False,True,False,True,True]); calls=[]; sync=[]
    def call():
        available=next(states); calls.append(available)
        return dict(available=available,status='available' if available else 'unknown_goal')
    result=benchmark_call(call,warmup=3,repeats=5,synchronize=lambda:sync.append(1))
    assert len(calls)==8 and len(sync)==16
    assert result['available_repeats']==3 and result['unavailable_repeats']==2
    assert result['available_latency']['count']==3
    assert result['unavailable_latency']['count']==2
    assert [r['available'] for r in result['measurements']]==[False,True,False,True,True]


def test_no_solution_has_no_success_latency():
    result=benchmark_call(lambda:dict(available=False,status='unknown_goal'),warmup=0,repeats=2)
    assert result['available_latency']['p95_ms'] is None
    assert result['unavailable_latency']['count']==2
    assert duration_summary([])['mean_ms'] is None
    with pytest.raises(ValueError):benchmark_call(lambda:None,repeats=0)
