"""Remote ZIP range handling, CRC extraction, and refusal of whole-body responses."""
import io,zipfile
import pytest
from cofl.experiments.cofm_assets import RemoteZip


class Reply(io.BytesIO):
 def __init__(self,data,status=206):super().__init__(data);self.status=status;self.headers={'Content-Length':str(len(data))}


def test_range_file_supports_real_zip_seeks(monkeypatch):
 data=io.BytesIO()
 with zipfile.ZipFile(data,'w',zipfile.ZIP_DEFLATED) as z:z.writestr('house.glb',b'geometry'*100)
 blob=data.getvalue();calls=[]
 def open_(request,timeout):
  if request.get_method()=='HEAD':return Reply(blob,200)
  header=request.get_header('Range');a,b=map(int,header.removeprefix('bytes=').split('-'));calls.append((a,b))
  return Reply(blob[a:b+1])
 monkeypatch.setattr('urllib.request.urlopen',open_)
 file=RemoteZip('https://example.test/archive.zip',block=32)
 with zipfile.ZipFile(file) as archive:assert archive.read('house.glb')==b'geometry'*100
 assert calls and all(b-a<32 for a,b in calls)


def test_ignored_range_is_rejected_without_full_download(monkeypatch):
 def open_(request,timeout):return Reply(b'x'*32,200)
 monkeypatch.setattr('urllib.request.urlopen',open_);monkeypatch.setattr('time.sleep',lambda _:None)
 file=RemoteZip('https://example.test/archive.zip',block=8)
 with pytest.raises(RuntimeError,match='ignored Range'):file.read(1)
