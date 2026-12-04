from pathlib import Path
import os
from cofl.experiments.cofm_storage import measure_storage,require_headroom,LIMIT_BYTES

def test_union_counts_hardlinks_once_across_roots_and_charges_allocated(tmp_path):
    a=tmp_path/'a';b=tmp_path/'b';a.mkdir();b.mkdir();p=a/'blob';p.write_bytes(b'x'*9);os.link(p,b/'same')
    d=measure_storage(tmp_path,roots=[a,b],refresh=True)
    expected_apparent=a.stat().st_size+b.stat().st_size+p.stat().st_size
    expected_allocated=(a.stat().st_blocks+b.stat().st_blocks+p.stat().st_blocks)*512
    assert d['apparent_bytes']==expected_apparent
    assert d['allocated_bytes']==expected_allocated
    assert d['bytes']==max(expected_allocated,expected_apparent)
    assert d['limit_bytes']==100_000_000_000 and d['under_limit']

def test_nested_root_and_symlink_do_not_double_count(tmp_path):
    sub=tmp_path/'sub';sub.mkdir();(sub/'blob').write_bytes(b'z');link=tmp_path/'link';link.symlink_to(sub,target_is_directory=True)
    d=measure_storage(tmp_path,roots=[tmp_path,sub],refresh=True)
    expected=sum(x.lstat().st_size for x in [tmp_path,sub,sub/'blob',link])
    assert d['apparent_bytes']==expected

def test_sparse_file_reserves_apparent_capacity_too(tmp_path):
    p=tmp_path/'sparse'
    with p.open('wb') as f:f.truncate(10_000_000)
    d=measure_storage(tmp_path,roots=[p],refresh=True)
    assert d['apparent_bytes']==10_000_000 and d['bytes']>=10_000_000

def test_fresh_scan_observes_growth_instead_of_cached_value(tmp_path):
    p=tmp_path/'x';p.write_bytes(b'a');a=measure_storage(tmp_path,roots=[p],refresh=True)
    p.write_bytes(b'b'*100000);b=measure_storage(tmp_path,roots=[p],refresh=True)
    assert b['bytes']>a['bytes']

def test_unreadable_subdirectory_fails_closed(tmp_path,monkeypatch):
    bad=tmp_path/'denied';bad.mkdir();original=Path.iterdir
    def denied(path):
        if path==bad:raise PermissionError('denied')
        return original(path)
    monkeypatch.setattr(Path,'iterdir',denied)
    d=measure_storage(tmp_path,roots=[tmp_path],refresh=True)
    assert d['issues'] and not d['under_limit'] and d['bytes']>LIMIT_BYTES
