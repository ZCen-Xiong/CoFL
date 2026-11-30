"""Validation-only selection must retain and label rejected trained candidates."""
from copy import deepcopy
from cofl.experiments.cofm_window_research import choose


def metrics(score=8.,ratio=1.):
    pair=dict(aligned_pair_rmse=.01,aligned_pair_angle_mean_deg=score/4,
              aligned_pair_angle_p95_deg=score*3/4,pair_direction_coverage=1.)
    return dict(heldout_field_rmse=.04,heldout_direction_error_deg=10.,
        amplitude=dict(amplitude_rms_ratio=ratio,near_zero_prediction_fraction=0.,near_teacher_field_rmse=.06),
        lag_metrics={str(lag):dict(pair,by_house={'house':deepcopy(pair)}) for lag in (1,2,4)})


def test_collapse_cannot_win_because_it_is_temporally_constant():
    baseline=metrics()
    good=dict(checkpoint='trained-real.pt',metrics=metrics(7.))
    zero=dict(checkpoint='collapsed.pt',metrics=metrics(0.,ratio=0.))
    value=choose([good,zero],baseline)
    assert value['checkpoint']=='trained-real.pt'
    assert value['qualified'] and value['improves_initial_validation']


def test_no_success_claim_when_only_rejected_trained_candidates_exist():
    baseline=metrics();candidate=dict(checkpoint='rejected-trained.pt',metrics=metrics(0.,ratio=.1))
    value=choose([candidate],baseline)
    assert value['checkpoint']=='rejected-trained.pt'
    assert not value['qualified'] and not value['improves_initial_validation']
    assert 'diagnostic' in value['role']


def test_coordinator_freezes_validation_selection_before_any_test_and_does_not_retrain_on_resume(tmp_path,monkeypatch):
    import argparse,hashlib,json
    from datetime import datetime,timedelta,timezone
    from pathlib import Path
    import torch
    from cofl.experiments import cofm_window_research as study
    dataset=tmp_path/'dataset';dataset.mkdir();(dataset/'dataset.json').write_text('{}')
    initial=tmp_path/'initial.pt';torch.save(dict(config={'image_size':224},state_dict={}),initial)
    output=tmp_path/'study';events=[]
    class Child:
        pid=12345
        def __init__(self,command,env=None):
            assert env is not None and 'WANDB_SERVICE' not in env
            module=command[3];args=command[4:]
            def arg(name):return args[args.index(name)+1]
            folder=Path(arg('--output'));folder.mkdir(parents=True,exist_ok=True)
            if module.endswith('cofm_window_train'):
                step=int(arg('--steps'));length=int(arg('--window-length'));events.append(('train',length,step))
                torch.save(dict(step=step,frames_seen=step*10,windows_seen=step*10//length,elapsed_s=1.,
                    state_dict={'weight':torch.tensor(float(length))}),folder/'resume.pt')
                (folder/'policy-last.pt').write_bytes(b'stale policy: coordinator must not use this')
                (folder/'wandb-run.json').write_text(json.dumps(dict(mode='online')))
                # Simulate a crash after resume.pt but before publishing status and policy-last.
                (folder/'status.json').write_text(json.dumps(dict(step=0,frame_encodes=0)))
            else:
                split=arg('--split');events.append(('evaluate',split))
                if split=='test':assert (output/'final-selection.json').exists()
                checkpoint=Path(arg('--checkpoint'));snapshot=folder/'evaluated-policy.pt';snapshot.write_bytes(checkpoint.read_bytes())
                value=metrics(8. if checkpoint==initial else 7.)
                value['checkpoint_sha256']=hashlib.sha256(checkpoint.read_bytes()).hexdigest()
                (folder/'evaluation.json').write_text(json.dumps(value));(folder/'complete.json').write_text('{}')
        def wait(self):return 0
    monkeypatch.setattr(study.subprocess,'Popen',Child)
    monkeypatch.setattr(study,'capacity',lambda root:dict(bytes=1,limit_bytes=50_000_000_000))
    monkeypatch.setattr(study,'log_validation',lambda *args:None)
    args=argparse.Namespace(dataset=dataset,initial=initial,output=output,
        deadline=(datetime.now(timezone.utc)+timedelta(hours=1)).isoformat(),rounds=1,round_steps=3,
        patience=2,reserve_seconds=0,baseline_reuse=None,test_reference_reuse=None)
    study.run(args)
    assert [e for e in events if e[0]=='train']==[('train',2,3),('train',5,3)]
    assert json.loads((output/'comparison.json').read_text())['completed']
    study.run(args)
    assert len([e for e in events if e[0]=='train'])==2


def test_live_child_detection_uses_actual_module_and_output_not_stale_state(tmp_path):
    from cofl.experiments.cofm_window_research import live_experiment_children
    output=tmp_path/'run';proc=tmp_path/'proc';proc.mkdir()
    for pid,module,destination in [('201','cofl.experiments.cofm_window_train',output/'train-5'),
                                   ('202','cofl.experiments.cofm_window_evaluate',tmp_path/'other'),
                                   ('203','unrelated',output/'train-2')]:
        entry=proc/pid;entry.mkdir()
        (entry/'cmdline').write_bytes('\0'.join(['python','-m',module,'--output',str(destination),'']).encode())
    assert live_experiment_children(output,proc_root=proc)==[
        dict(pid=201,module='cofl.experiments.cofm_window_train',output=str(output/'train-5'))]


def test_preformal_candidate_pool_keeps_both_arms_and_rejects_changed_or_late_pilots(tmp_path):
    import hashlib,json,os
    import pytest
    from cofl.experiments.cofm_window_research import preformal_candidates
    pilot=tmp_path/'pilot-step600';pilot.mkdir();arms={}
    for arm in ('2','5'):
        directory=pilot/f'train-{arm}';directory.mkdir();(directory/'config.json').write_text('{"seed":17}')
        formal=tmp_path/f'train-{arm}';formal.mkdir();(formal/'config.json').write_text('{"seed":17}')
        checkpoint=directory/'policy.pt';checkpoint.write_bytes(b'preserved original candidate')
        value=metrics();value.update(checkpoint_artifact=str(checkpoint),checkpoint_sha256=hashlib.sha256(checkpoint.read_bytes()).hexdigest())
        arms[arm]=dict(status=dict(step=600,frame_encodes=6000,wandb={}),metrics=value)
    value=dict(plan=dict(manifest_sha256='data',initial_sha256='init'),test_accessed=False,arms=arms)
    path=pilot/'comparison.json';path.write_text(json.dumps(value));request=tmp_path/'coordinator-request.json';request.write_text('{}')
    os.utime(path,(100,100));os.utime(request,(200,200))
    request_value=dict(dataset_sha256='data',initial_sha256='init')
    candidates=preformal_candidates(tmp_path,request_value)
    assert {arm:items[0]['step'] for arm,items in candidates.items()}=={'2':600,'5':600}
    (tmp_path/'train-5/config.json').write_text('{"seed":18}')
    with pytest.raises(ValueError,match='configurations differ'):preformal_candidates(tmp_path,request_value)
    (tmp_path/'train-5/config.json').write_text('{"seed":17}')
    os.utime(path,(300,300))
    with pytest.raises(ValueError,match='completed before'):preformal_candidates(tmp_path,request_value)
    os.utime(path,(100,100));(pilot/'train-2/policy.pt').write_bytes(b'changed')
    with pytest.raises(ValueError,match='checksum'):preformal_candidates(tmp_path,request_value)


def test_child_logging_service_is_independent_without_removing_login_settings(monkeypatch):
    from cofl.experiments.cofm_window_research import independent_child_environment
    monkeypatch.setenv('WANDB_SERVICE','stale-parent-socket')
    monkeypatch.setenv('WANDB_PROJECT','expected-project')
    value=independent_child_environment()
    assert 'WANDB_SERVICE' not in value and value['WANDB_PROJECT']=='expected-project'
