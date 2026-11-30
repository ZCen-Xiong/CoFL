"""Explicit W&B tracking for every future CoF-M training entry point."""
import json
from pathlib import Path


class CofMTracker:
    def __init__(self,output,config,*,mode='online',project='CoF-M',entity=None,resume=False):
        self.run=None;self.output=Path(output)
        if mode=='disabled':return  # Only explicit local debugging; never a silent fallback.
        import wandb
        previous=self.output/'wandb-run.json'
        identity=json.loads(previous.read_text()) if resume and previous.exists() else {}
        self.run=wandb.init(project=project,entity=entity,mode=mode,dir=str(self.output),
            id=identity.get('id'),resume='allow' if identity else None,
            name=self.output.parent.name+'-'+self.output.name,config=config,
            settings=wandb.Settings(init_timeout=60))
        if self.run is None:raise RuntimeError('W&B did not create a run; training was not started')
        previous.write_text(json.dumps(dict(id=self.run.id,url=self.run.url,project=project,mode=mode),indent=2))
        self.run.define_metric('optimizer_step')
        self.run.define_metric('*',step_metric='optimizer_step')

    def log(self,values,step):
        if self.run is not None:self.run.log(dict(optimizer_step=step,**values))

    def finish(self,failed=False):
        if self.run is not None:self.run.finish(exit_code=1 if failed else 0)
