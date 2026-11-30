"""W&B is enabled by default and never silently downgraded to local-only."""
import json,sys,types
from cofl.training.cofm_tracking import CofMTracker


def test_default_online_logging_and_resume_identity(tmp_path,monkeypatch):
 calls=[]
 class Run:
  id='test-id';url='https://wandb.ai/test/CoF-M/runs/test-id'
  def define_metric(self,*a,**k):pass
  def log(self,x):calls.append(('log',x))
  def finish(self,**k):calls.append(('finish',k))
 def init(**kwargs):calls.append(('init',kwargs));return Run()
 monkeypatch.setitem(sys.modules,'wandb',types.SimpleNamespace(init=init,Settings=lambda **kw:kw))
 t=CofMTracker(tmp_path,{'loss':'temporal'});t.log({'val/objective':.2},3);t.finish()
 assert calls[0][1]['mode']=='online' and calls[1][1]['optimizer_step']==3
 assert json.loads((tmp_path/'wandb-run.json').read_text())['url']==Run.url
 CofMTracker(tmp_path,{},resume=True)
 assert calls[-1][1]['id']=='test-id' and calls[-1][1]['resume']=='allow'


def test_disabled_is_explicit(tmp_path):
 t=CofMTracker(tmp_path,{},mode='disabled');t.log({},0);t.finish()
 assert not (tmp_path/'wandb-run.json').exists()
