"""Read official Habitat ZIP by HTTP ranges; extract selected houses under quota."""
import argparse
from collections import OrderedDict
from datetime import datetime,timezone
import io,json,os,time,urllib.request,zipfile
from pathlib import Path

URL='https://kaldir.vc.in.tum.de/matterport/v1/tasks/mp3d_habitat.zip'


class RemoteZip(io.RawIOBase):
 def __init__(self,url,block=4*1024*1024):
  self.url=url;self.position=0;self.block=block;self.cache=OrderedDict();self.transferred=0
  with urllib.request.urlopen(urllib.request.Request(url,method='HEAD'),timeout=30) as r:self.length=int(r.headers['Content-Length'])
 def seekable(self):return True
 def readable(self):return True
 def tell(self):return self.position
 def seek(self,offset,whence=0):
  self.position=offset if whence==0 else self.position+offset if whence==1 else self.length+offset
  if self.position<0:raise ValueError('Negative seek')
  return self.position
 def read(self,n=-1):
  n=self.length-self.position if n<0 else min(n,self.length-self.position)
  if n>128*1024*1024:raise ValueError('Refusing unbounded whole-archive request')
  result=[]
  while n>0:
   key=self.position//self.block
   if key not in self.cache:
    start=key*self.block;end=min(start+self.block,self.length)-1
    request=urllib.request.Request(self.url,headers={'Range':f'bytes={start}-{end}'})
    for attempt in range(4):
     try:
      with urllib.request.urlopen(request,timeout=90) as r:
       if r.status!=206:raise RuntimeError('Server ignored Range; refusing full archive transfer')
       value=r.read(end-start+2)
       if len(value)!=end-start+1:raise RuntimeError('Incomplete HTTP range')
      break
     except Exception:
      if attempt==3:raise
      time.sleep(2**attempt)
    self.cache[key]=value;self.transferred+=len(value)
    while len(self.cache)>8:self.cache.popitem(last=False)
   self.cache.move_to_end(key);data=self.cache[key];offset=self.position-key*self.block
   chunk=data[offset:offset+n];result.append(chunk);self.position+=len(chunk);n-=len(chunk)
  return b''.join(result)


def extract(url,output,count=28,inventory_only=False,max_bytes=10000000000):
 output=Path(output);output.mkdir(parents=True,exist_ok=True)
 remote=RemoteZip(url)
 with zipfile.ZipFile(remote) as archive:
  groups={}
  for item in archive.infolist():
   if item.filename.endswith('.glb') and not item.filename.endswith('_semantic.glb'):
    scene=Path(item.filename).stem
    if len(scene)==11:groups.setdefault(scene,[]).append(item)
  for item in archive.infolist():
   scene=Path(item.filename).stem
   if scene in groups and item.filename.endswith(('.house','.navmesh')):groups[scene].append(item)
  inventory=dict(url=url,archive_bytes=remote.length,houses=len(groups),
    scenes=[dict(id=s,uncompressed_bytes=sum(i.file_size for i in items),files=[i.filename for i in items]) for s,items in sorted(groups.items())])
  (output/'inventory.json').write_text(json.dumps(inventory,indent=2));print(json.dumps(inventory),flush=True)
  if inventory_only:return
  # Begin with benchmark house coverage, then vary geometry sizes; not presumed narrow-gap labels.
  preferred=[]
  for name in ['r2r_1200','rxr_1600']:
   p=Path('benchmarks')/name/'dataset.json'
   if p.exists():preferred.extend(Path(x['scene_id']).stem for x in json.load(open(p))['scene_assets'])
  remaining=sorted(groups,key=lambda s:sum(i.file_size for i in groups[s]))
  order=list(dict.fromkeys(preferred+remaining));order=[s for s in order if s in groups][:count]
  for scene in order:
   for item in groups[scene]:
    target=output/scene/Path(item.filename).name;target.parent.mkdir(exist_ok=True)
    if target.exists() and target.stat().st_size==item.file_size:continue
    used=sum(p.stat().st_size for p in output.rglob('*') if p.is_file())
    if used+item.file_size>max_bytes:raise RuntimeError('Asset extraction quota reached')
    print('Extracting',scene,item.filename,item.file_size,flush=True)
    tmp=target.with_suffix(target.suffix+'.part')
    with archive.open(item) as source,tmp.open('wb') as dest:
     while True:
      chunk=source.read(1024*1024)
      if not chunk:break
      dest.write(chunk)
    tmp.replace(target)
   status=dict(stage='extracting',scene=scene,completed_houses=sum((output/s/(s+'.glb')).exists() for s in order),
      requested_houses=count,transferred_bytes=remote.transferred,updated_at_utc=datetime.now(timezone.utc).isoformat())
   (output/'status.json').write_text(json.dumps(status,indent=2));print(json.dumps(status),flush=True)
  status['stage']='completed';(output/'status.json').write_text(json.dumps(status,indent=2))


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
 p.add_argument('--count',type=int,default=28);p.add_argument('--inventory-only',action='store_true')
 a=p.parse_args();extract(URL,a.output,a.count,a.inventory_only)


if __name__=='__main__':main()
