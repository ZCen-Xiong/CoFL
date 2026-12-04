"""Independent near-query sampling; hidden targets never become visible tracks."""
import numpy as np
import json
import hashlib
from pathlib import Path
from collections import OrderedDict
from cofl.training.cofm_window import sample_window


class NearQueryOverlay:
    """Read-only verified supplemental targets; does not change SequenceData."""
    def __init__(self,root,data):
        self.root=Path(root).resolve();raw=(self.root/'manifest.json').read_bytes();manifest=json.loads(raw)
        if manifest.get('format')!='cofm_near_query_overlay_v1' or manifest.get('complete') is not True:
            raise ValueError('A complete explicitly versioned near-label overlay is required')
        original=(Path(data.root)/'dataset.json').read_bytes()
        if hashlib.sha256(original).hexdigest()!=manifest['source_dataset_sha256']:
            raise ValueError('Overlay source dataset does not match unchanged original data')
        self.records={}
        for row in manifest['records']:
            key=str(Path(row['source_directory'])/f"{row['frame']:06d}")
            if key in self.records:raise ValueError('Duplicate overlay frame identity')
            self.records[key]=row
        if any(str(frame.stem) not in self.records for frame in data.frames):
            raise ValueError('Missing overlay frames; no silent original-data fallback')
        self.data=data;self.manifest=manifest;self.manifest_sha256=hashlib.sha256(raw).hexdigest();self.cache=OrderedDict()

    def __call__(self,frame_id):
        if not 0<=frame_id<len(self.data.frames):raise ValueError('Invalid frame ID')
        key=str(self.data.frames[frame_id].stem)
        if key in self.cache:self.cache.move_to_end(key);return self.cache[key]
        row=self.records[key];path=(self.root/row['file']).resolve()
        if not path.is_relative_to(self.root) or hashlib.sha256(path.read_bytes()).hexdigest()!=row['sha256']:
            raise ValueError('Supplemental payload path/hash mismatch')
        with np.load(path,allow_pickle=False) as z:labels={k:z[k] for k in z.files}
        count=len(labels['query'])
        if labels['query'].shape!=(count,2) or labels['field'].shape!=(count,2) or labels['source_visible'].dtype!=bool:
            raise ValueError('Invalid supplemental query/field/visibility shapes')
        if not labels['reference_valid'].all():raise ValueError('Invalid targets cannot become zero/STOP supervision')
        self.cache[key]=labels
        while len(self.cache)>128:self.cache.popitem(last=False)
        return labels


def sample_near_window(data,window,query_rng,near_rng,near_lookup,queries=512,near_fraction=.25):
    """Replace untracked uniform slots; preserve original visible temporal anchors.

    near_lookup(frame_id) returns canonical supplemental labels, not NN inputs.
    A distinct RNG preserves the original window/query sampling stream exactly.
    """
    if not np.isfinite(near_fraction) or not 0<=near_fraction<=.5:
        raise ValueError('Near fraction must preserve at least the original half-query anchor budget')
    sample=sample_window(data,window,query_rng,queries)
    if near_fraction==0:return sample
    count=int(round(queries*near_fraction))
    if count==0:return sample
    if np.any(sample['positions']>=queries-count):
        raise ValueError('Near replacement would overwrite a visible temporal anchor')
    replaced=hidden=visible=0;per_frame=[]
    for t,frame_id in enumerate(sample['frame_ids']):
        labels=near_lookup(frame_id)
        if labels is None:raise ValueError('Missing explicit near-label overlay for frame '+str(frame_id))
        size=len(labels['query'])
        if len(labels['field'])!=size or len(labels['source_visible'])!=size:
            raise ValueError('Mismatched near-label arrays')
        if size and (not np.isfinite(labels['query']).all() or not np.isfinite(labels['field']).all()):
            raise ValueError('Nonfinite near labels')
        if size:
            take=near_rng.choice(size,count,replace=size<count)
            sample['query'][t,-count:]=labels['query'][take]
            sample['target'][t,-count:]=labels['field'][take]
            seen=int(np.asarray(labels['source_visible'],bool)[take].sum())
            replaced+=count;visible+=seen;hidden+=count-seen
        per_frame.append(dict(frame_id=frame_id,available_near_points=size,replaced_queries=count if size else 0))
    # positions intentionally unchanged: even a supplemental point visible under
    # the projection convention is not added to the old temporal anchor set.
    sample['coverage']=dict(sample['coverage'],near_queries=replaced,near_hidden_queries=hidden,
        near_visible_queries=visible,near_temporal_observations_added=0,near_frame_coverage=per_frame)
    return sample
