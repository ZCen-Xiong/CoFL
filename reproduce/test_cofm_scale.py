"""Route-held-out splits and bounded loading for expanded RGB-D data."""
import json
import numpy as np
from PIL import Image
from cofl.training.cofm_temporal import SequenceData,evaluation_view
from cofl.experiments.cofm_scale import size


def test_routes_not_frames_are_held_out_and_evaluation_is_bounded(tmp_path):
 routes=[]
 for r in range(4):
  p=tmp_path/f'r{r}';p.mkdir();poses=[]
  for i in range(3):
   poses.append(dict(state_xy=[i*.05,0],heading_rad=0,goal_ego=[2,0]))
   stem=p/f'{i:06d}';Image.fromarray(np.zeros((8,8,3),np.uint8)).save(str(stem)+'-rgb.png')
   np.save(str(stem)+'-depth.npy',np.ones((8,8),np.float32))
   np.savez(str(stem)+'-field.npz',world_index=np.arange(40),query=np.zeros((40,2),np.float32),
            field=np.ones((40,2),np.float32),world_xy=np.zeros((40,2),np.float32))
  (p/'poses.json').write_text(json.dumps(poses));routes.append(dict(directory=p.name,frames=3,split='validation' if r%2 else 'train'))
 (tmp_path/'dataset.json').write_text(json.dumps(dict(format='cofm_temporal_rgbd_v1',routes=routes)))
 data=SequenceData(tmp_path,'cpu',image_size=32)
 assert data.train_ids==[0,1,2,6,7,8] and data.validation_ids==[3,4,5,9,10,11]
 assert all(a in data.train_ids and b in data.train_ids for a,b,*_ in data.train_pairs)
 assert data.inputs([0,1])['rgb'].shape==(2,3,32,32)
 view=evaluation_view(data,max_routes=2)
 assert len(view.frames)==6 and len(view.validation_ids)==3
 assert size(tmp_path)>0
